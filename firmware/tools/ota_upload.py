"""Use ESP32 SDK authentication with strict TCP upload confirmation."""
import hashlib
import logging
import os
from pathlib import Path
import re
import sys
import time

SDK_SHA256 = "a6dbb16fc20266aa3bcf3f5842e435b62c8a4c97a8e33fd24324dfa2a07ae1eb"


def transfer(connection, filename, update_progress):
    with open(filename, "rb") as image:
        size = os.fstat(image.fileno()).st_size
        if not size:
            raise OSError("Empty firmware image")
        remaining = size
        while remaining:
            chunk = image.read(min(1024, remaining))
            if not chunk:
                raise OSError("Firmware image was truncated during upload")
            connection.settimeout(10)
            connection.sendall(chunk)
            remaining -= len(chunk)
            update_progress((size-remaining) / size)
            if remaining and not connection.recv(4096).isdigit():
                raise OSError("Invalid OTA progress response")

    # ArduinoOTA writes unframed decimal progress followed by OK and then closes.
    # Read through EOF to distinguish the complete ACK from a prefix or substring.
    deadline = time.monotonic()+30
    response = bytearray()
    while True:
        timeout = deadline-time.monotonic()
        if timeout <= 0:
            raise TimeoutError("Timed out waiting for final OTA acknowledgement")
        connection.settimeout(timeout)
        data = connection.recv(4096)
        if not data:
            break
        response.extend(data)
        if len(response) > 4096 or not re.fullmatch(rb"[0-9]*(?:OK?)?", response):
            raise OSError("Invalid final OTA acknowledgement")
    if not re.fullmatch(rb"[0-9]*OK", response):
        raise OSError("ESP did not confirm the update with OK")


def patched_sdk(script):
    # Pin the installed Arduino-ESP32 3.3.12 uploader, allowing line-ending conversion only.
    source = Path(script).read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(source).hexdigest() != SDK_SHA256:
        raise SystemExit("Unsupported espota.py. Expected the Arduino-ESP32 3.3.12 uploader.")
    source = source.decode("utf-8")
    start = source.index('    try:\n        with open(filename, "rb") as f:\n            if PROGRESS:')
    end = source.index("def parse_args(", start)
    return source[:start]+(
        "    with sock, connection:\n"
        "        strict_transfer(connection, filename, update_progress)\n"
        "    return 0\n\n\n"
    )+source[end:]


def main():
    password = os.environ.get("ESP32_OTA_PASSWORD")
    if not password:
        raise SystemExit("Set ESP32_OTA_PASSWORD before uploading.")
    script, *options = sys.argv[1:]
    source = patched_sdk(script)
    logging.basicConfig(level=logging.INFO)
    logging.disable(logging.DEBUG)
    sys.argv = [script, *options, "--auth", password]
    confirmed = False

    def strict_transfer(connection, filename, update_progress):
        nonlocal confirmed
        transfer(connection, filename, update_progress)
        confirmed = True

    try:
        exec(compile(source, script, "exec"), {
            "__name__": "__main__", "__file__": script, "strict_transfer": strict_transfer,
        })
    except SystemExit as exc:
        if exc.code not in (0, None):
            raise
    except OSError as exc:
        raise SystemExit(f"OTA failed: {exc}") from None
    if not confirmed:
        raise SystemExit("OTA failed: ESP did not confirm the update with OK.")
    logging.info("OTA update confirmed by ESP")


if __name__ == "__main__":
    main()
