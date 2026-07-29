cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp_video_uvc)

# Flash the prebuilt ESP32-C6 coprocessor container along with the app, so a
# plain `idf.py flash` (or the VS Code flash button) fills the c6_fw partition
# too. Without this it needs a separate esptool write and the P4's `c6flash`
# finds an empty partition.
#
# prebuilt/c6_fw.bin is checked in and is NOT rebuilt here — building it needs a
# second IDF project targeting the C6. Refresh it with:
#     python tools/flash_c6.py -p COMx        (writes prebuilt/ then flashes)
#     python tools/pack_c6_fw.py -o prebuilt/c6_fw.bin
#
# The offset comes from partitions.csv rather than being repeated here.
set(C6_FW_IMAGE "${CMAKE_CURRENT_LIST_DIR}/prebuilt/c6_fw.bin")
if(EXISTS "${C6_FW_IMAGE}")
    partition_table_get_partition_info(c6_fw_offset "--partition-name c6_fw" "offset")
    esptool_py_flash_target_image(flash "c6_fw" "${c6_fw_offset}" "${C6_FW_IMAGE}")
else()
    message(WARNING "prebuilt/c6_fw.bin missing — the c6_fw partition will not be "
                    "flashed and the P4's `c6flash` will have nothing to program. "
                    "Generate it with: python tools/pack_c6_fw.py -o prebuilt/c6_fw.bin")
endif()
