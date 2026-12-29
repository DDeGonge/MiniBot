#!/usr/bin/env python3
"""Build once, then flash every connected ESP32.

Run from the project folder (next to platformio.ini), in a PlatformIO terminal:
    python flash_all.py                 # auto-detect boards
    python flash_all.py COM5 COM7       # flash only these ports
    python flash_all.py --jobs 1        # one board at a time
"""
import argparse
import json
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ENV = "esp32-c3-devkitm-1"

# USB vendor IDs: CP210x, CH340, FTDI, Espressif native USB
ESP_VIDS = ("10C4", "1A86", "0403", "303A")


def find_pio():
    """Use pio from PATH, else the copy installed by the VS Code extension."""
    exe = shutil.which("pio")
    if exe:
        return exe
    scripts = Path.home() / ".platformio" / "penv"
    for candidate in (scripts / "Scripts" / "pio.exe", scripts / "bin" / "pio"):
        if candidate.exists():
            return str(candidate)
    sys.exit("Couldn't find pio. Is PlatformIO installed?")


PIO = find_pio()


def find_ports():
    out = subprocess.check_output([PIO, "device", "list", "--json-output"], text=True)
    return [
        d["port"]
        for d in json.loads(out)
        if any(f"VID:PID={vid}" in d.get("hwid", "").upper() for vid in ESP_VIDS)
    ]


def flash(port):
    result = subprocess.run(
        [PIO, "run", "-e", ENV, "-t", "nobuild", "-t", "upload",
         "--upload-port", port],
        capture_output=True, text=True, errors="replace",
    )
    ok = result.returncode == 0
    print(f"{port}: {'OK' if ok else 'FAILED'}", flush=True)
    if not ok:
        print(result.stdout[-1500:] + result.stderr[-1500:])
    return ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("ports", nargs="*", help="ports to flash (default: auto-detect)")
    parser.add_argument("--jobs", type=int, default=4, help="parallel uploads")
    args = parser.parse_args()

    ports = args.ports or find_ports()
    if not ports:
        sys.exit("No boards found. Check cables and drivers.")
    print("Flashing:", ", ".join(ports))

    # Build once; stop here if it fails
    if subprocess.run([PIO, "run", "-e", ENV]).returncode != 0:
        sys.exit("Build failed.")

    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        results = list(pool.map(flash, ports))

    failed = [p for p, ok in zip(ports, results) if not ok]
    print(f"\n{len(ports) - len(failed)}/{len(ports)} succeeded")
    if failed:
        sys.exit("Retry with: python flash_all.py " + " ".join(failed))


if __name__ == "__main__":
    main()