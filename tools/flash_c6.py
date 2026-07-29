#!/usr/bin/env python3
"""
Update ONLY the ESP32-C6 coprocessor firmware. The P4 app is left alone.

    python tools/flash_c6.py -p COM37              # build C6, pack, write partition
    python tools/flash_c6.py -p COM37 --no-build   # reuse the existing C6 build
    python tools/flash_c6.py -p COM37 --write-only # reuse the existing container too

Writes the packed container into the P4's `c6_fw` partition. It does not
program the C6 itself — that happens from the P4 console with `c6flash`,
because the C6 has no USB of its own.

You do NOT need to run export.ps1/export.bat first: this finds the ESP-IDF
install and loads its environment itself. Override the search with IDF_PATH.
"""

import argparse
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# c6_fw partition offset — keep in sync with partitions.csv
C6_FW_OFFSET = "0x310000"

# Checked in, and flashed automatically by `idf.py flash` (see CMakeLists.txt).
CONTAINER = os.path.join(ROOT, "prebuilt", "c6_fw.bin")
C6_DIR = os.path.join(ROOT, "c6_firmware")

# Where ESP-IDF usually lands on Windows. Newest match wins; IDF_PATH beats all.
IDF_SEARCH = [
    r"C:\esp",
    os.path.expanduser(r"~\esp"),
    r"C:\Espressif\frameworks",
]


def step(n, total, msg):
    print(f"\n=== {n}/{total}  {msg} ===", flush=True)


def run(cmd, cwd=None, env=None):
    print("+ " + " ".join(str(c) for c in cmd), flush=True)
    rc = subprocess.call(cmd, cwd=cwd, env=env)
    if rc != 0:
        sys.exit(f"\nfailed ({rc}): {' '.join(str(c) for c in cmd)}")


def find_idf():
    """Locate an esp-idf checkout, preferring IDF_PATH, then the newest found."""
    env_path = os.environ.get("IDF_PATH")
    if env_path and os.path.isfile(os.path.join(env_path, "tools", "idf.py")):
        return env_path

    found = []
    for base in IDF_SEARCH:
        if not os.path.isdir(base):
            continue
        for name in os.listdir(base):
            # Both layouts exist in the wild: <base>/<ver>/esp-idf and <base>/esp-idf.
            for cand in (os.path.join(base, name, "esp-idf"),
                         os.path.join(base, name)):
                if os.path.isfile(os.path.join(cand, "tools", "idf.py")):
                    found.append((name, cand))
                    break
    if not found:
        sys.exit("No ESP-IDF install found in " + ", ".join(IDF_SEARCH) +
                 "\nSet IDF_PATH to your esp-idf directory and retry.")
    found.sort(key=lambda p: p[0])
    return found[-1][1]


def idf_env(idf_path):
    """Run export.bat in a throwaway cmd and harvest the environment it sets.

    Sourcing the script is the only supported way to get a working IDF
    environment (PATH to the toolchains, the venv, IDF_PATH, ...), and its cmd
    variant defines idf.py as a doskey macro that cannot survive the subprocess.
    So capture the variables and call tools/idf.py with the venv python instead.
    """
    export = os.path.join(idf_path, "export.bat")
    if not os.path.isfile(export):
        sys.exit(f"missing {export}")

    print(f"loading ESP-IDF environment from {idf_path}", flush=True)
    out = subprocess.run(f'call "{export}" >nul 2>&1 && set',
                         shell=True, capture_output=True)
    if out.returncode != 0:
        sys.exit("export.bat failed:\n" +
                 out.stderr.decode("utf-8", "replace"))

    env = dict(os.environ)
    for line in out.stdout.decode("utf-8", "replace").splitlines():
        key, sep, val = line.partition("=")
        if sep and key:
            env[key] = val
    if "IDF_PATH" not in env:
        sys.exit("export.bat did not set IDF_PATH — is the install complete?")
    return env


def idf_cmd(env):
    """The argv prefix that runs idf.py, using the IDF venv python."""
    venv = env.get("IDF_PYTHON_ENV_PATH")
    py = os.path.join(venv, "Scripts", "python.exe") if venv else sys.executable
    if not os.path.isfile(py):
        py = sys.executable
    return [py, os.path.join(env["IDF_PATH"], "tools", "idf.py")]


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", required=True, help="P4 serial port, e.g. COM37")
    ap.add_argument("--no-build", action="store_true",
                    help="skip the C6 build, reuse c6_firmware/build")
    ap.add_argument("--write-only", action="store_true",
                    help="skip build and packing, flash the existing build/c6_fw.bin")
    args = ap.parse_args()

    total = 3
    if not args.write_only:
        step(1, total, "Build the C6 firmware")
        if args.no_build:
            print("skipped (--no-build), reusing c6_firmware/build")
        else:
            env = idf_env(find_idf())
            idf = idf_cmd(env)
            run(idf + ["set-target", "esp32c6"], cwd=C6_DIR, env=env)
            run(idf + ["build"], cwd=C6_DIR, env=env)

        step(2, total, "Pack C6 images")
        run([sys.executable, os.path.join(ROOT, "tools", "pack_c6_fw.py"),
             "-o", CONTAINER])
    else:
        print("skipping build and packing (--write-only)")

    if not os.path.isfile(CONTAINER):
        sys.exit(f"missing container: {CONTAINER}\nRun without --write-only to build it.")

    step(3, total, "Write the container to the c6_fw partition")
    run([sys.executable, "-m", "esptool", "--chip", "esp32p4", "-p", args.port,
         "write-flash", C6_FW_OFFSET, CONTAINER])

    print(f"""
Done — the container is on the P4. Now program the C6 from the P4 console:

    idf.py -p {args.port} monitor

    p4> c6boot -d      # confirm the C6 enters ROM download mode
    p4> c6flash        # write the coprocessor firmware (~15 s)

Then reset the P4 so ESP-Hosted re-handshakes against the new firmware.
""")


if __name__ == "__main__":
    main()
