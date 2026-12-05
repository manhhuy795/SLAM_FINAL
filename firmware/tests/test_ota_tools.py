import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock, call, patch

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
import ota_maintenance
import ota_upload


def run_fake_sdk(tmp_path, body, *options):
    script = tmp_path / "fake_espota.py"
    script.write_text(
        'def serve(sock, connection, filename):\n'
        '    try:\n'
        '        with open(filename, "rb") as f:\n'
        '            if PROGRESS:\n'
        '                pass\n'
        '    finally:\n'
        '        pass\n'
        'def parse_args(args):\n'
        '    pass\n'+body,
        encoding="utf-8",
    )
    # Use the ordinary wrapper entry point while pinning this isolated SDK fixture.
    launcher = (
        "import hashlib, pathlib, sys;"
        "sys.path.insert(0, sys.argv.pop(1));import ota_upload;"
        "ota_upload.SDK_SHA256=hashlib.sha256(pathlib.Path(sys.argv[1]).read_bytes().replace(b'\\r\\n', b'\\n')).hexdigest();"
        "ota_upload.main()"
    )
    return subprocess.run(
        [sys.executable, "-c", launcher, str(TOOLS), str(script), *options],
        env=dict(os.environ, ESP32_OTA_PASSWORD="test-only-secret"),
        capture_output=True, text=True,
    )


def test_ota_cli_enters_once_and_polls_only_status():
    link = Mock()
    link.wait_reply.side_effect = [
        ["OTA", "1", "CHECKING_STOP"],
        ["OTA", "2", "CONNECTING_FALLBACK"],
        ["OTA", "3", "READY"],
    ]
    with patch.object(ota_maintenance.time, "sleep"):
        assert ota_maintenance.run(link, True) == 0
    assert link.send.call_args_list == [call("OTA", "ENTER"), call("OTA", "STATUS"), call("OTA", "STATUS")]

    link.reset_mock()
    link.wait_reply.side_effect = TimeoutError("Lost ENTER reply")
    with pytest.raises(TimeoutError):
        ota_maintenance.run(link, True)
    link.send.assert_called_once_with("OTA", "ENTER")


def test_ota_upload_hides_sdk_debug_auth_options(tmp_path):
    result = run_fake_sdk(tmp_path,
        "import logging, sys\n"
        "logging.basicConfig(level=logging.DEBUG)\n"
        "assert sys.argv[1:] == ['-i', '192.0.2.1', '--auth', 'test-only-secret']\n"
        "logging.debug('Options %s', sys.argv[1:])\n"
        "logging.info('Success')\n"
        "print('SDK invoked')\n",
        "-i", "192.0.2.1",
    )
    assert result.stdout.strip() == "SDK invoked"
    assert "test-only-secret" not in result.stdout + result.stderr
    assert result.returncode == 1 and "did not confirm" in result.stderr


@pytest.mark.parametrize(("sdk_exit", "expected"), [(0, 1), (7, 7)])
def test_ota_upload_requires_confirmation_and_preserves_sdk_failure(tmp_path, sdk_exit, expected):
    result = run_fake_sdk(tmp_path, f"raise SystemExit({sdk_exit})\n")
    assert result.returncode == expected
    if sdk_exit == 0:
        assert "did not confirm" in result.stderr


def test_ota_upload_rejects_unpinned_sdk(tmp_path):
    script = tmp_path / "unknown_espota.py"
    script.write_text("raise AssertionError('must not be run')", encoding="utf-8")
    with pytest.raises(SystemExit, match="Unsupported espota.py"):
        ota_upload.patched_sdk(script)


@pytest.mark.parametrize(("replies", "valid"), [
    ([b"1", b"O", b"K", b""], True),
    ([b"OK", b"ERROR"], False),
    ([b"O", b""], False),
])
def test_ota_ack_uses_complete_tcp_response(tmp_path, replies, valid):
    image = tmp_path / "image.bin"
    image.write_bytes(b"x")
    connection = Mock()
    connection.recv.side_effect = replies
    if valid:
        ota_upload.transfer(connection, image, Mock())
    else:
        with pytest.raises(OSError, match="acknowledgement|did not confirm"):
            ota_upload.transfer(connection, image, Mock())
