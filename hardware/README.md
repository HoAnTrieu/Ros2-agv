# Hardware support

## `ups-monitor/` — Raspberry Pi INA219 + 1.3" OLED UPS monitor

Canonical, deduplicated source for the local UPS voltage/current monitor. This
is the only copy kept in this release.

| Item | Value |
| --- | --- |
| Branch | `release/agv-source` (import commit `e8d6995`) |
| Private source tree | the private `4Banh-MECANUM` working tree (absolute path redacted) |
| Canonical source | `raspberry_ups_monitor/` (byte-identical to `1dot3inchOled-bzzzer-ups/raspberry_ups_monitor/` except the README) |
| Extra copy dropped | `1dot3inchOled-bzzzer-ups/` — same `app.py`, `core.py`, `ui.py`, tests, unit and helper (verified by hash) but its README carried a machine-specific "deployed machine state" section with a host name and one-off readings |
| README kept | the machine-neutral `raspberry_ups_monitor/README.md` |

Layout matches the systemd unit: the package directory is
`ups-monitor/raspberry_ups_monitor/`, installed to
`/opt/ups-monitor/raspberry_ups_monitor/`, with `WorkingDirectory=/opt/ups-monitor`
and `ExecStart=... -m raspberry_ups_monitor.app`. The README install commands
were updated to this tree (`hardware/ups-monitor`); no other content changed.

### Excluded

- `1dot3inchOled-bzzzer-ups/xample-code/**` — the third-party U8glib library
  plus vendor demo sketches and the `[Hshopvn]U8glib.zip` archive. Not authored
  here, with its own `license.txt`; fetch it from upstream instead.
- `__pycache__/`, `*.pyc`, and the local virtualenv from the private tree.

### Safety and behavior (from the source README, unchanged)

- Hardware-untested: tests use fake bus/display objects. The installer must
  verify bus voltage against a multimeter, the 0.1 Ω shunt, polarity, and the
  buzzer driver before enabling the service.
- Buzzer defaults **off**; GPIO18 is only driven when `--buzzer active|passive`
  is passed. Do not connect a buzzer without a transistor/driver stage.
- No network access, no telemetry upload, no remote power control.

### Unit tests

The suite is hardware-free and runs from this directory:

```sh
cd hardware/ups-monitor
python3 -m unittest discover -s raspberry_ups_monitor -p 'test_*.py'
```

`test_core.py` needs only the standard library; `test_app.py` and `test_ui.py`
also need Pillow. The OLED app additionally needs its runtime device libraries.
On 2026-12-06 this suite was run hardware-free in WSL2 (Ubuntu 24.04,
Python 3.12) inside a throwaway venv with Pillow 13.0.0: **36 tests, all
passed**. Without Pillow, `test_app` and `test_ui` fail at import, so the two
device-facing modules need the extra dependency to be exercised. The service
itself was not started and no hardware was touched.

### Licensing

No `LICENSE` file or license header was present in the UPS source. It is
redistributed without a new license; the repository-root MIT `LICENSE` is not
asserted for `hardware/ups-monitor/`.
