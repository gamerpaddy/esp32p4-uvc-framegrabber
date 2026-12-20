/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 *
 * UART command/response channel to the thermal camera. See camera_uart.h.
 */

#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <stdlib.h>
#include <inttypes.h>
#include "camera_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/pulse_cnt.h"
#include "esp_rom_sys.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "tusb.h"   /* CDC-ACM: the command console rides the composite USB device */
#include "uvc_streaming.h"
#include "uvc_frame_config.h"    /* THERMAL_MAX_WIDTH/HEIGHT/PIXELS */
#include "settings.h"

static const char *TAG = "cam_uart";

#define UART_PORT     UART_NUM_1
#define UART_TX_IO    29
#define UART_RX_IO    28
#define UART_BAUD     38400

#define PKT_STX       0x02
#define PKT_ETX       0x03
#define MAX_PAYLOAD   64

static camera_ctx_t *s_cam;   /* for the local BIT (8/14-bit phase) command */

/*
 * Log ring: recent lines the web /log endpoint pulls to show TX confirmations
 * and RX replies in the browser console. Small on purpose — a monotonic seq
 * lets clients poll ?since=<seq> and get only new lines. Size (32 x 128) fits
 * easily in internal RAM and is enough to survive a slow poller (~15 s worth
 * at the highest realistic reply rate).
 */
#define LOG_MAX_LINES  32
#define LOG_MAX_CHARS  128

static struct {
    SemaphoreHandle_t mtx;
    uint32_t seq_next;               /* seq assigned to the most recent line */
    char     text[LOG_MAX_LINES][LOG_MAX_CHARS];
    uint32_t seq[LOG_MAX_LINES];     /* 0 = slot empty */
} s_log;

/* Write a line to the CDC COM port (if a host terminal is attached). Lines
 * are prefixed "cam_uart:" so the viewer's reply filter matches both the CDC
 * port and the log console. */
static void cdc_line(const char *text)
{
    if (!tud_cdc_connected()) {
        return;
    }
    tud_cdc_write_str("cam_uart: ");
    tud_cdc_write_str(text);
    tud_cdc_write_str("\r\n");
    tud_cdc_write_flush();
}

/* Append a line to the log ring. Sinks (RX, TX confirm, local replies) all
 * funnel through here so the browser sees exactly the same stream as the CDC
 * console and the ESP-IDF log. */
static void log_append(const char *text)
{
    if (!s_log.mtx || !text) {
        return;
    }
    xSemaphoreTake(s_log.mtx, portMAX_DELAY);
    uint32_t seq = ++s_log.seq_next;
    if (seq == 0) seq = ++s_log.seq_next;   /* skip 0 — reserved for "empty" */
    int slot = (int)(seq % LOG_MAX_LINES);
    s_log.seq[slot] = seq;
    /* Strip trailing CR/LF; the ring stores one plain line per slot. */
    size_t n = strlen(text);
    while (n && (text[n - 1] == '\r' || text[n - 1] == '\n')) n--;
    if (n >= LOG_MAX_CHARS) n = LOG_MAX_CHARS - 1;
    memcpy(s_log.text[slot], text, n);
    s_log.text[slot][n] = '\0';
    xSemaphoreGive(s_log.mtx);
}

/* Escape one string for JSON output. Enough for the ASCII/printable-with-dots
 * lines this module actually produces — quote and backslash are the only
 * characters that can occur in practice that need escaping. */
static size_t json_escape(const char *src, char *dst, size_t cap)
{
    size_t o = 0;
    for (const char *p = src; *p && o + 2 < cap; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') {
            if (o + 2 >= cap) break;
            dst[o++] = '\\';
            dst[o++] = (char)c;
        } else if (c < 0x20) {
            if (o + 6 >= cap) break;
            o += (size_t)snprintf(dst + o, cap - o, "\\u%04x", c);
        } else {
            dst[o++] = (char)c;
        }
    }
    dst[o] = '\0';
    return o;
}

size_t camera_uart_log_snapshot(uint32_t since, char *dst, size_t cap)
{
    if (!dst || cap < 32) {
        return 0;
    }
    if (!s_log.mtx) {
        int n = snprintf(dst, cap, "{\"seq\":0,\"lines\":[]}");
        return (n > 0) ? (size_t)n : 0;
    }

    xSemaphoreTake(s_log.mtx, portMAX_DELAY);
    uint32_t seq_now = s_log.seq_next;

    /* Nothing new — cheap early-out matches the common polling case. */
    if (since >= seq_now) {
        xSemaphoreGive(s_log.mtx);
        int n = snprintf(dst, cap, "{\"seq\":%" PRIu32 ",\"lines\":[]}", seq_now);
        return (n > 0) ? (size_t)n : 0;
    }

    /* Walk oldest -> newest by seq so the client can just append. Older entries
     * outside the ring are silently skipped (they've fallen off). */
    uint32_t start = (seq_now > LOG_MAX_LINES) ? (seq_now - LOG_MAX_LINES + 1) : 1;
    if (start <= since) start = since + 1;

    size_t o = 0;
    int n = snprintf(dst + o, cap - o, "{\"seq\":%" PRIu32 ",\"lines\":[", seq_now);
    if (n < 0 || (size_t)n >= cap - o) { xSemaphoreGive(s_log.mtx); dst[0] = '\0'; return 0; }
    o += (size_t)n;

    bool first = true;
    for (uint32_t s = start; s <= seq_now; s++) {
        int slot = (int)(s % LOG_MAX_LINES);
        if (s_log.seq[slot] != s) continue;   /* stale/empty slot */

        char esc[LOG_MAX_CHARS * 2];
        json_escape(s_log.text[slot], esc, sizeof(esc));
        n = snprintf(dst + o, cap - o, "%s\"%s\"", first ? "" : ",", esc);
        if (n < 0 || (size_t)n >= cap - o) break;
        o += (size_t)n;
        first = false;
    }
    xSemaphoreGive(s_log.mtx);

    n = snprintf(dst + o, cap - o, "]}");
    if (n > 0 && (size_t)n < cap - o) o += (size_t)n;
    return o;
}


/*
 * FLIR Tau 2 serial protocol (Tau2/Quark Software IDD, Rev 120, sec 3.2).
 * Binary, big-endian: 6E | status | reserved | function | bytecount(2) |
 * CRC1(2) | data[N] | CRC2(2). CRC = CCITT-16 (poly 0x1021) init 0; CRC1 covers
 * the first 6 bytes, CRC2 covers everything before it (bytes 0..N incl. CRC1).
 * Default baud 57600 (Dali is 38400), so BAUD,57600 / TDO switch the port.
 */
static uint16_t tau_crc(const uint8_t *d, size_t n, uint16_t c)
{
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
        }
    }
    return c;
}

static esp_err_t tau_send(uint8_t fn, const uint8_t *data, size_t n)
{
    uint8_t f[8 + 32 + 2];
    if (n > 32 || (n & 1)) return ESP_ERR_INVALID_SIZE;   /* byte count must be even */
    f[0] = 0x6E; f[1] = 0; f[2] = 0; f[3] = fn;
    f[4] = (uint8_t)(n >> 8); f[5] = (uint8_t)n;
    uint16_t c1 = tau_crc(f, 6, 0);
    f[6] = (uint8_t)(c1 >> 8); f[7] = (uint8_t)c1;
    size_t p = 8;
    if (n) {
        memcpy(&f[p], data, n); p += n;
        uint16_t c2 = tau_crc(f, p, 0);
        f[p++] = (uint8_t)(c2 >> 8); f[p++] = (uint8_t)c2;
    }
    if (uart_write_bytes(UART_PORT, f, p) != (int)p) return ESP_FAIL;
    char echo[96]; int o = snprintf(echo, sizeof(echo), "TAU TX ->");
    for (size_t i = 0; i < p && o < (int)sizeof(echo) - 4; i++) o += snprintf(echo + o, sizeof(echo) - o, " %02X", f[i]);
    ESP_LOGI(TAG, "%s", echo);
    log_append(echo);
    return ESP_OK;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* "FN" or "FN,DATAHEX" (value string is already upper-cased, spaces stripped) */
static esp_err_t tau_submit(const char *val)
{
    uint8_t data[32]; size_t n = 0;
    int fn_hi = hexval(val[0]), fn_lo = val[0] ? hexval(val[1]) : -1;
    if (fn_hi < 0 || fn_lo < 0) { log_append("TAU: expected TAU,FN[,DATAHEX]"); return ESP_ERR_INVALID_ARG; }
    const char *d = (val[2] == ',') ? val + 3 : val + 2;
    for (; d[0] && d[1] && n < sizeof(data); d += 2) {
        int h = hexval(d[0]), l = hexval(d[1]);
        if (h < 0 || l < 0) { log_append("TAU: bad hex data"); return ESP_ERR_INVALID_ARG; }
        data[n++] = (uint8_t)(h << 4 | l);
    }
    return tau_send((uint8_t)(fn_hi << 4 | fn_lo), data, n);
}

/* Edge counter on a DVP pin for `us` microseconds (PCNT is on the GPIO matrix,
 * so it can watch a pin the camera controller is already using). */
static int sig_count(int gpio, int gate_gpio, uint32_t us, bool sleep_ms)
{
    pcnt_unit_config_t uc = { .low_limit = -1, .high_limit = 32767 };
    pcnt_unit_handle_t u = NULL;
    if (pcnt_new_unit(&uc, &u) != ESP_OK) return -1;
    pcnt_chan_config_t cc = { .edge_gpio_num = gpio, .level_gpio_num = gate_gpio };
    pcnt_channel_handle_t ch = NULL;
    if (pcnt_new_channel(u, &cc, &ch) != ESP_OK) { pcnt_del_unit(u); return -1; }
    pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
    if (gate_gpio >= 0) {   /* count only while the gate pin is high */
        pcnt_channel_set_level_action(ch, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_HOLD);
    }
    pcnt_unit_enable(u); pcnt_unit_clear_count(u); pcnt_unit_start(u);
    int n = 0;
    if (sleep_ms) {
        /* poll every tick and accumulate, so counts beyond the 15-bit limit work */
        int last = 0, cur = 0;
        TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(us / 1000);
        while ((int32_t)(end - xTaskGetTickCount()) > 0) {
            vTaskDelay(1);
            pcnt_unit_get_count(u, &cur);
            n += (cur >= last) ? (cur - last) : (cur + 32768 - last);
            last = cur;
        }
    } else {
        esp_rom_delay_us(us);
        pcnt_unit_get_count(u, &n);
    }
    pcnt_unit_stop(u);
    pcnt_unit_disable(u); pcnt_del_channel(ch); pcnt_del_unit(u);
    return n;
}

static void set_baud(uint32_t baud)
{
    uart_set_baudrate(UART_PORT, baud);
    char msg[32]; snprintf(msg, sizeof(msg), "BAUD,%u", (unsigned)baud);
    cdc_line(msg); log_append(msg);
}

esp_err_t camera_uart_send(const char *cmd, const char *values)
{
    if (!cmd || strlen(cmd) != 3) {
        ESP_LOGE(TAG, "cmd must be exactly 3 chars (got '%s')", cmd ? cmd : "");
        return ESP_ERR_INVALID_ARG;
    }

    /* Payload = "CMD," [+ "value,"]; the trailing comma is always present. */
    char payload[MAX_PAYLOAD];
    int n = (values && values[0])
            ? snprintf(payload, sizeof(payload), "%s,%s,", cmd, values)
            : snprintf(payload, sizeof(payload), "%s,", cmd);
    if (n < 0 || n >= (int)sizeof(payload)) {
        ESP_LOGE(TAG, "payload too long");
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t sum = 0;
    for (int i = 0; i < n; i++) {
        sum += (uint8_t)payload[i];
    }

    uint8_t frame[3 + MAX_PAYLOAD + 2];
    int p = 0;
    frame[p++] = PKT_STX;
    frame[p++] = (uint8_t)(n & 0xFF);
    frame[p++] = (uint8_t)((n >> 8) & 0xFF);
    memcpy(&frame[p], payload, n);
    p += n;
    frame[p++] = (uint8_t)(sum & 0xFF);
    frame[p++] = PKT_ETX;

    int written = uart_write_bytes(UART_PORT, frame, p);
    if (written != p) {
        ESP_LOGE(TAG, "uart_write_bytes: wrote %d/%d", written, p);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "TX -> %s", payload);

    /* Also log the TX so the web console can echo what was sent. */
    char echo[MAX_PAYLOAD + 8];
    snprintf(echo, sizeof(echo), "TX -> %s", payload);
    log_append(echo);
    return ESP_OK;
}

/* Continuously read the camera's replies and print them (hex + ASCII). */
static void rx_task(void *arg)
{
    uint8_t buf[128];
    char hex[3 * sizeof(buf) + 1];
    char asc[sizeof(buf) + 1];
    for (;;) {
        int len = uart_read_bytes(UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(200));
        if (len <= 0) {
            continue;
        }
        int ho = 0, ao = 0;
        for (int i = 0; i < len; i++) {
            ho += snprintf(hex + ho, sizeof(hex) - ho, "%02X ", buf[i]);
            asc[ao++] = (buf[i] >= 0x20 && buf[i] < 0x7F) ? (char)buf[i] : '.';
        }
        asc[ao] = '\0';
        /* A valid Tau 2 reply (6E st 00 fn bc crc1 ...): decode it readably. */
        if (len >= 8 && buf[0] == 0x6E &&
            tau_crc(buf, 6, 0) == (uint16_t)((buf[6] << 8) | buf[7])) {
            char t[96];
            int o = snprintf(t, sizeof(t), "TAU RX: fn=%02X status=%02X(%s) data=", buf[3], buf[1],
                             buf[1] == 0 ? "OK" : "ERR");
            for (int i = 8; i < len - 2 && i < 8 + 16 && o < (int)sizeof(t) - 4; i++)
                o += snprintf(t + o, sizeof(t) - o, "%02X", buf[i]);
            ESP_LOGI(TAG, "%s", t);
            log_append(t);
            cdc_line(t);
            continue;
        }
        ESP_LOGI(TAG, "RX <- %d bytes | \"%s\" | %s", len, asc, hex);
        cdc_line(asc);   /* forward the reply to the CDC COM port */
        log_append(asc); /* and to the web log ring */
    }
}

esp_err_t camera_uart_submit_line(const char *line)
{
    if (!line) return ESP_ERR_INVALID_ARG;

    /* Split into "CMD" and "value" at the first comma; strip spaces. */
    char cmd[8] = {0}, val[40] = {0};
    const char *comma = strchr(line, ',');
    const char *cs = line;
    int ci = 0;
    while (*cs && cs != comma && ci < (int)sizeof(cmd) - 1) {
        if (!isspace((unsigned char)*cs)) cmd[ci++] = (char)toupper((unsigned char)*cs);
        cs++;
    }
    if (comma) {
        const char *vs = comma + 1;
        int vi = 0;
        while (*vs && vi < (int)sizeof(val) - 1) {
            if (!isspace((unsigned char)*vs)) val[vi++] = (char)toupper((unsigned char)*vs);
            vs++;
        }
    }
    if (!cmd[0]) {
        return ESP_ERR_INVALID_ARG;
    }

    /* ---- FLIR Tau 2 local commands (binary protocol, not the Dali ASCII one) ----
     * BAUD,n    : change camera UART baud (Tau default 57600, Dali 38400)
     * TAU,FN[,hex data] : raw Tau packet, e.g. TAU,12,0302
     * TDO       : enable digital output: 57600 baud, XP bus = CMOS, 14-bit CMOS
     *             (DIGITAL_OUTPUT_MODE 0x12: {03 02} then {06 00}) */
    if (strcmp(cmd, "BAUD") == 0) {
        int b = atoi(val);
        if (b < 1200 || b > 921600) { log_append("BAUD: expected BAUD,<rate>"); return ESP_ERR_INVALID_ARG; }
        set_baud((uint32_t)b);
        return ESP_OK;
    }
    if (strcmp(cmd, "TAU") == 0) {
        return tau_submit(val);
    }
    if (strcmp(cmd, "TDO") == 0) {
        static const uint8_t xp_cmos[2] = {0x03, 0x02}, cmos_14[2] = {0x06, 0x00};
        set_baud(57600);
        if (s_cam) s_cam->parity_filter = false;   /* a Tau has one phase, not 8-bit/14-bit interleave */
        esp_err_t r = tau_send(0x12, xp_cmos, 2);
        vTaskDelay(pdMS_TO_TICKS(300));
        if (r == ESP_OK) r = tau_send(0x12, cmos_14, 2);
        return r;
    }
    /* "BIT" is a LOCAL command (not sent to the camera): switch which
     * interleaved phase is delivered. BIT,8 = 8-bit video (menu),
     * BIT,14 = 14-bit thermal, BIT alone = toggle. */
    if (strcmp(cmd, "BIT") == 0) {
        if (!s_cam) {
            ESP_LOGW(TAG, "BIT: no camera context");
            cdc_line("BIT: no camera context");
            log_append("BIT: no camera context");
            return ESP_ERR_INVALID_STATE;
        }
        uint32_t keep;
        if (strcmp(val, "8") == 0)        keep = 0;
        else if (strcmp(val, "14") == 0)  keep = 1;
        else                              keep = s_cam->keep_parity ? 0u : 1u;
        camera_set_keep_parity(s_cam, keep);
        const char *msg = keep ? "BIT,14 (thermal phase)" : "BIT,8 (video phase)";
        cdc_line(msg);
        log_append(msg);
        return ESP_OK;
    }
    if (strcmp(cmd, "PCK") == 0) {
        /* LOCAL command: flip the PCLK sampling edge live (GPIO-matrix
         * inversion) to hunt a clean data-valid window without a reflash.
         * PCK,0 = rising edge, PCK,1 = falling edge, PCK alone = toggle. */
        if (!s_cam) {
            ESP_LOGW(TAG, "PCK: no camera context");
            cdc_line("PCK: no camera context");
            log_append("PCK: no camera context");
            return ESP_ERR_INVALID_STATE;
        }
        bool inv;
        if (val[0] == '0')      inv = false;
        else if (val[0] == '1') inv = true;
        else                    inv = !s_cam->pclk_invert;
        camera_set_pclk_invert(s_cam, inv);
        const char *msg = inv ? "PCK,1 (falling edge)" : "PCK,0 (rising edge)";
        cdc_line(msg);
        log_append(msg);
        return ESP_OK;
    }
    /* SIG: measure the camera's timing on the DVP pins (rising edges). */
    if (strcmp(cmd, "SIG") == 0) {
        int pclk_max = 0;
        for (int i = 0; i < 20; i++) {          /* 1 ms windows; max = fully inside a line */
            int n = sig_count(CONFIG_DVP_PCLK_GPIO, -1, 1000, false);
            if (n > pclk_max) pclk_max = n;
            vTaskDelay(1);
        }
        int pc = sig_count(CONFIG_DVP_PCLK_GPIO, -1, 1000000, true);
        int pc_h = sig_count(CONFIG_DVP_PCLK_GPIO, CONFIG_DVP_HSYNC_GPIO, 1000000, true);
        int pc_v = sig_count(CONFIG_DVP_PCLK_GPIO, CONFIG_DVP_VSYNC_GPIO, 1000000, true);
        int hs = sig_count(CONFIG_DVP_HSYNC_GPIO, -1, 100000, true);
        int vs = sig_count(CONFIG_DVP_VSYNC_GPIO, -1, 1000000, true);
        char msg[140];
        snprintf(msg, sizeof(msg), "SIG pclk/s=%d [hs-high]=%d [vs-high]=%d max/ms=%d hs/100ms=%d vs/s=%d", pc, pc_h, pc_v, pclk_max, hs, vs);
        cdc_line(msg); log_append(msg);
        return ESP_OK;
    }
    /* PHF,0|1: interleaved-phase classifier off/on (a Tau 2 has no 8-bit/14-bit
     * phases, so its frames must not be judged by the >0xFF vote).
     * DBG: print the DVP ISR counters. */
    if (strcmp(cmd, "PHF") == 0 || strcmp(cmd, "DBG") == 0) {
        if (!s_cam) return ESP_ERR_INVALID_STATE;
        char msg[120];
        if (cmd[0] == 'P') {
            s_cam->parity_filter = val[0] ? (val[0] == '1') : !s_cam->parity_filter;
            snprintf(msg, sizeof(msg), "PHF,%d", (int)s_cam->parity_filter);
        } else {
            snprintf(msg, sizeof(msg), "DBG get_new=%u fin=%u nofree=%u torn=%u vs=%d hs=%d de=%d pck=%d pf=%d",
                     (unsigned)s_cam->dbg_get_new_calls, (unsigned)s_cam->dbg_finished,
                     (unsigned)s_cam->dbg_no_free, (unsigned)s_cam->dbg_torn,
                     (int)s_cam->vsync_invert, (int)s_cam->hsync_invert, s_cam->de_mode,
                     (int)s_cam->pclk_invert, (int)s_cam->parity_filter);
        }
        cdc_line(msg); log_append(msg);
        return ESP_OK;
    }
    /* LOCAL live framing sweeps (no reflash), for bringing up a new camera:
     * VSY,0|1 = VSYNC/FRAME_VALID invert, HSY,0|1 = HSYNC invert,
     * DEM,0|1|2 = data-enable mode (0 = HSYNC/LINE_VALID as DE, 2 = free-run). */
    if (strcmp(cmd, "VSY") == 0 || strcmp(cmd, "HSY") == 0 || strcmp(cmd, "DEM") == 0) {
        if (!s_cam) return ESP_ERR_INVALID_STATE;
        char msg[40];
        if (cmd[0] == 'V') {
            bool inv = val[0] ? (val[0] == '1') : !s_cam->vsync_invert;
            camera_set_vsync_invert(s_cam, inv);
            snprintf(msg, sizeof(msg), "VSY,%d", inv);
        } else if (cmd[0] == 'H') {
            bool inv = val[0] ? (val[0] == '1') : !s_cam->hsync_invert;
            camera_set_hsync_invert(s_cam, inv);
            snprintf(msg, sizeof(msg), "HSY,%d", inv);
        } else {
            int m = val[0] ? (val[0] - '0') : (s_cam->de_mode + 1) % 3;
            camera_set_de_mode(s_cam, m);
            snprintf(msg, sizeof(msg), "DEM,%d", s_cam->de_mode);
        }
        cdc_line(msg); log_append(msg);
        return ESP_OK;
    }
    /*
     * "RES,W,H" is a LOCAL command: notify the host viewer to renegotiate
     * UVC at the new frame size, and — when the USB host is NOT already
     * pulling frames — apply the change directly so the web MJPEG stream
     * follows immediately. When UVC is committed the resolution is host-owned
     * (frame_size drives the in-flight fb.len); we must not race it, so we
     * only emit the signal and let the py viewer drive on_stream_start.
     * Supported pairs mirror what the UVC descriptor advertises.
     */
    if (strcmp(cmd, "RES") == 0) {
        /* Bare "RES" (no value) is a QUERY — return the user's PERSISTED
         * preference from NVS, not whatever the camera happens to be on right
         * now. The py viewer opens UVC at its saved combo default before the
         * serial query fires, so a "current-resolution" reply would just echo
         * what the viewer already committed and leave a mismatched combo. The
         * persisted preference is the authoritative "what the user wants" so
         * the viewer can snap to it and re-commit UVC accordingly. */
        if (val[0] == 0) {
            uint32_t pw = 0, ph = 0;
            if (settings_get_resolution(&pw, &ph) != ESP_OK) {
                if (s_cam) { pw = s_cam->width; ph = s_cam->height; }
            }
            if (pw && ph) {
                char msg[32];
                snprintf(msg, sizeof(msg), "RES,%u,%u", (unsigned)pw, (unsigned)ph);
                cdc_line(msg); log_append(msg);
            }
            return ESP_OK;
        }
        int w = 0, h = 0;
        if (sscanf(val, "%d,%d", &w, &h) != 2) {
            const char *msg = "RES: expected RES,W,H";
            cdc_line(msg); log_append(msg);
            return ESP_ERR_INVALID_ARG;
        }
        /* Bound each dimension to what the DVP h_res/v_res was configured for
         * at open time (larger values would truncate lines silently), and cap
         * the product to a pixel budget so unusual aspect ratios don't blow
         * past the buffer footprint we sized for. */
        if (w <= 0 || h <= 0 ||
            w > THERMAL_MAX_WIDTH || h > THERMAL_MAX_HEIGHT ||
            (unsigned)(w * h) > THERMAL_MAX_PIXELS) {
            char msg[80];
            snprintf(msg, sizeof(msg),
                     "RES: %dx%d rejected (max %dx%d, %d pixels)",
                     w, h, THERMAL_MAX_WIDTH, THERMAL_MAX_HEIGHT,
                     THERMAL_MAX_PIXELS);
            cdc_line(msg); log_append(msg);
            return ESP_ERR_INVALID_ARG;
        }
        /* Emit the signal FIRST so the py viewer, which is watching the CDC
         * port, starts renegotiating in parallel with any local apply. */
        char msg[32];
        snprintf(msg, sizeof(msg), "RES,%d,%d", w, h);
        cdc_line(msg); log_append(msg);

        if (!uvc_stream_is_active() && s_cam) {
            camera_stop(s_cam);
            esp_err_t r = camera_set_resolution(s_cam, (uint32_t)w, (uint32_t)h);
            camera_start(s_cam);
            if (r != ESP_OK) {
                const char *e = "RES: apply failed";
                cdc_line(e); log_append(e);
                return r;
            }
        }
        /* Persist so the next boot comes up on the resolution the user picked,
         * for both web-only and UVC paths (on_stream_start also saves what the
         * host committed, so whichever channel touched it last wins). */
        settings_set_resolution((uint32_t)w, (uint32_t)h);
        return ESP_OK;
    }
    /* Anything else is forwarded to the camera. camera_uart_send() logs the
     * TX confirmation itself. */
    return camera_uart_send(cmd, val[0] ? val : NULL);
}

/*
 * Read typed commands from the CDC-ACM COM port (part of the composite USB
 * device, alongside UVC), one per line, and send them to the camera. Format:
 * "CMD" or "CMD,value" (e.g. GCO, KBD,C, SSM,1). Spaces are ignored; the
 * 3-letter command is upper-cased.
 */
static void console_task(void *arg)
{
    ESP_LOGI(TAG, "CDC console ready — send a command + Enter, e.g.  KBD,C   SSM,1   GCO");
    char line[64];
    int len = 0;
    uint8_t c;
    for (;;) {
        if (!tud_cdc_connected() || tud_cdc_read(&c, 1) != 1) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (len == 0) {
                continue;
            }
            line[len] = '\0';
            len = 0;
            camera_uart_submit_line(line);
        } else if (len < (int)sizeof(line) - 1) {
            line[len++] = (char)c;
        }
    }
}

esp_err_t camera_uart_start(camera_ctx_t *cam)
{
    s_cam = cam;

    s_log.mtx = xSemaphoreCreateMutex();
    if (!s_log.mtx) {
        ESP_LOGE(TAG, "log mutex alloc failed");
        return ESP_ERR_NO_MEM;
    }

    const uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t ret = uart_driver_install(UART_PORT, 512, 512, 0, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_IO, UART_RX_IO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART1 up: TX=IO%d RX=IO%d @ %d 8N1", UART_TX_IO, UART_RX_IO, UART_BAUD);

    /* Typed commands arrive over the CDC-ACM COM port of the composite USB
     * device (same HS port as UVC) — see console_task. ESP_LOG output stays
     * on the USB-Serial-JTAG console as before. */
    xTaskCreate(rx_task, "cam_uart_rx", 4096, NULL, 5, NULL);
    xTaskCreate(console_task, "cam_uart_con", 4096, NULL, 4, NULL);
    return ESP_OK;
}
