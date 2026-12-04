"""Saves everything the board prints on its serial / USB port to a file (boot log, BLE start, errors).

    py tools/serial_log.py COM3                 # resets the board, records 30 s to recordings/serial_<time>.txt
    py tools/serial_log.py COM3 --seconds 60 --no-reset

Close daq_term / idf.py monitor first: only one program can open the port. Binary DAQT packets (USB stream) are
dropped from the text file; the raw bytes go to a .bin file next to it. Needs pyserial (as daq_term).
"""
import argparse
import time
from pathlib import Path

import serial


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", help="serial port, e.g. COM3")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--no-reset", action="store_true", help="do not reset the board first")
    args = ap.parse_args()

    out = Path(__file__).resolve().parent.parent / "recordings" / time.strftime("serial_%Y%m%d_%H%M%S")
    out.parent.mkdir(exist_ok=True)
    s = serial.Serial(args.port, 115200, timeout=0.2)
    if not args.no_reset:
        # reset into the application, as esptool does on the USB-Serial-JTAG port (EN via RTS, BOOT via DTR high)
        s.dtr = False
        s.rts = True
        time.sleep(0.1)
        s.rts = False
        print("board reset")
    raw = bytearray()
    t0 = time.time()
    print(f"recording {args.seconds:.0f} s from {args.port} ... (scan with nRF Connect now)")
    while time.time() - t0 < args.seconds:
        chunk = s.read(4096)
        if chunk:
            raw += chunk
    s.close()
    out.with_suffix(".bin").write_bytes(raw)
    text = "".join(ch for ch in raw.decode("utf-8", "replace") if ch in "\r\n\t" or (" " <= ch <= "~") or ord(ch) > 127)
    lines = [l for l in text.replace("\r", "").split("\n") if sum(c.isalnum() or c in " :=()[]/.,-_%" for c in l) > 0.8 * max(len(l), 1)]
    out.with_suffix(".txt").write_text("\n".join(lines), encoding="utf-8")
    print(f"saved {out.with_suffix('.txt')} ({len(lines)} lines, {len(raw)} bytes)")


if __name__ == "__main__":
    main()
