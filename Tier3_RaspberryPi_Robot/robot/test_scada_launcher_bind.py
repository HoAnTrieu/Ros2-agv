"""Contract test for the SCADA launcher's bind policy.

The SCADA gateway ships without an authentication layer, so its launcher must
default to a loopback bind. Exposing it on a LAN interface is an explicit
opt-in through ``AGV_SCADA_HOST``, never an implicit default.
"""

from pathlib import Path
import re

SCRIPT = Path(__file__).resolve().parent / "start_scada_server.sh"


def test_launcher_exists():
    assert SCRIPT.is_file(), "Missing start_scada_server.sh launcher"


def test_default_bind_is_loopback():
    text = SCRIPT.read_text(encoding="utf-8")
    # Explicit loopback default in the shell parameter expansion.
    assert re.search(r"AGV_SCADA_HOST:-127\.0\.0\.1", text), (
        "SCADA launcher must default AGV_SCADA_HOST to 127.0.0.1"
    )
    assert "--host 0.0.0.0" not in text.replace(" ", ""), (
        "SCADA launcher must not hardcode an all-interface bind"
    )


def test_override_is_passed_through():
    text = SCRIPT.read_text(encoding="utf-8")
    assert re.search(r"--host\s+\"?\$\{?HOST\}?\"?", text), (
        "SCADA launcher must pass the resolved host to uvicorn"
    )
