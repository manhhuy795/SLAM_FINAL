"""Run the repository uploader with the installed ESP32 SDK, on loopback only."""
import hashlib
import hmac
import os
from pathlib import Path
import secrets
import socket
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

UPLOADER = Path(__file__).resolve().parents[1] / "tools" / "ota_upload.py"
ADDRESS = "127.0.0.1"
FINAL_REPLIES = {"ok": b"OK", "nok": b"NOK", "not_ok": b"NOT OK", "device_error": b"ERROR", "empty": b""}


def receive_image(transfer, content, case):
    for offset in range(0, len(content), 1024):
        expected = content[offset:offset+1024]
        payload = bytearray()
        while len(payload) < len(expected):
            chunk = transfer.recv(len(expected) - len(payload))
            assert chunk, "Upload closed before sending the current chunk"
            payload.extend(chunk)
        assert payload == expected
        if case == "disconnect":
            # Request an abortive TCP close rather than a graceful empty response.
            fmt = "HH" if os.name == "nt" else "ii"
            transfer.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack(fmt, 1, 0))
            return
        if case == "early_error":
            transfer.sendall(b"ERROR")
            return
        progress = str(len(expected)).encode()
        if offset+len(expected) < len(content):
            transfer.sendall(progress)
        elif case == "count_and_ok":
            transfer.sendall(progress+b"OK")
        elif FINAL_REPLIES[case]:
            transfer.sendall(FINAL_REPLIES[case])


def exercise(sdk, image, expected_password, case):
    nonce = secrets.token_hex(32)
    password = secrets.token_urlsafe(32) if case == "wrong_password" else expected_password
    password_hash = hashlib.sha256(expected_password.encode()).hexdigest().encode()
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as port_reservation:
        port_reservation.bind((ADDRESS, 0))
        host_port = port_reservation.getsockname()[1]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as esp:
        esp.bind((ADDRESS, 0))
        esp.settimeout(10)
        args = [sys.executable, str(UPLOADER), str(sdk), "-i", ADDRESS, "-I", ADDRESS,
                "-p", str(esp.getsockname()[1]), "-P", str(host_port), "-t", "1", "-f", str(image)]
        env = dict(os.environ, ESP32_OTA_PASSWORD=password)
        with subprocess.Popen(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as host:
            try:
                raw, source = esp.recvfrom(256)
                cmd, advertised_port, size, digest = raw.decode().split()
                content = image.read_bytes()
                assert cmd == "0" and int(size) == len(content) and digest == hashlib.md5(content).hexdigest()
                assert int(advertised_port) == host_port
                esp.sendto(f"AUTH {nonce}".encode(), source)
                raw, source = esp.recvfrom(256)
                cmd, cnonce, response = raw.decode().split()
                assert cmd == "200" and len(cnonce) == len(response) == 64
                salt = f"{nonce}:{cnonce}"
                key = hashlib.pbkdf2_hmac("sha256", password_hash, salt.encode(), 10000).hex()
                valid = hmac.compare_digest(response, hashlib.sha256(f"{key}:{salt}".encode()).hexdigest())
                assert valid == (case != "wrong_password")
                esp.sendto(b"OK" if valid else b"Authentication Failed", source)
                if valid:
                    with socket.create_connection((ADDRESS, host_port), timeout=5) as transfer:
                        receive_image(transfer, content, case)
                out, err = host.communicate(timeout=20)
            except BaseException:
                host.kill()
                host.communicate()
                raise
        assert password not in out + err and "PBKDF2-HMAC-SHA256" in err
        if case == "wrong_password":
            assert "FAIL" in err
        return host.returncode


def main():
    sdk = Path(sys.argv[1]).resolve(strict=True)
    failures = []
    with TemporaryDirectory() as tmp:
        image = Path(tmp) / "synthetic.bin"
        password = secrets.token_urlsafe(32)
        for size, cases in (
            (23, (*FINAL_REPLIES, "disconnect", "wrong_password")),
            (3073, (*FINAL_REPLIES, "disconnect", "count_and_ok", "early_error")),
        ):
            image.write_bytes(bytes(i % 251 for i in range(size)))
            for case in cases:
                result = exercise(sdk, image, password, case)
                print(f"{size} bytes / {case}: uploader exited {result}", flush=True)
                if (result == 0) != (case in ("ok", "count_and_ok")):
                    failures.append(f"{size}/{case}")
    if failures:
        raise SystemExit("Unexpected exit result: " + ", ".join(failures))


if __name__ == "__main__":
    main()
