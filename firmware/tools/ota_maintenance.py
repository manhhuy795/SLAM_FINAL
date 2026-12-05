#!/usr/bin/env python3
"""Read or request ESP32 OTA maintenance over the exclusive Pi GPIO UART."""
import argparse
import sys
import time

from motor_uart import UART, is_usb_port, serial, validate_port


def request(link, action):
    seq = link.send("OTA", action)
    frame = link.wait_reply("OTA", seq, timeout=1.0)
    if len(frame) != 3:
        raise RuntimeError("Malformed OTA status")
    return frame[2]


def run(link, enter):
    state = request(link, "ENTER" if enter else "STATUS")
    if not enter:
        print(state)
        return 0
    deadline = time.monotonic()+30
    while state in ("CHECKING_STOP", "CONNECTING_PRIMARY", "CONNECTING_FALLBACK"):
        if time.monotonic()>=deadline:
            raise TimeoutError("OTA setup timed out. Read STATUS to check the ESP32.")
        time.sleep(.25)
        state = request(link, "STATUS")
    print(state)
    return 0 if state=="READY" else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyAMA0")
    parser.add_argument("action", choices=("status", "enter"), nargs="?", default="status")
    args = parser.parse_args()
    if is_usb_port(args.port):
        parser.error("Use Pi GPIO UART for this CLI.")
    validate_port(parser, args.port)
    if serial is None:
        parser.error("Install pyserial.")
    try:
        with serial.Serial(args.port,115200,timeout=.02,write_timeout=.05,exclusive=True) as port:
            return run(UART(port),args.action=="enter")
    except (RuntimeError, OSError) as exc:
        print(str(exc),file=sys.stderr)
        return 1


if __name__=="__main__":
    sys.exit(main())
