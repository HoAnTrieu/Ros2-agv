# ROS 2 UART transport test GUI

This is a conservative manual transport tester for the four-wheel firmware. It
uses Python 3, Tkinter, and `pyserial` at **115200 baud**. It does not flash
hardware and it has **no odometry** implementation; `VEL` is explicitly a
transport-only ACK test and never implies motor control or odometry.

## Raspberry Pi setup

```sh
python3 -m pip install pyserial
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
python3 uart_transport_gui.py
```

Select the discovered `/dev/ttyUSB0` or `/dev/ttyACM0`, then Connect. USB
disconnects are handled as a link loss; reconnect manually after checking the
cable.

## Protocol

Every ASCII frame is `@TYPE,key=value*HH\n`. `HH` is uppercase hexadecimal
CRC-8/MAXIM over every byte from `@` through the byte immediately before `*`.
Malformed frames and CRC failures are discarded before telemetry/state changes.
The GUI exposes TX, RX, CRC, and parse counters and retains only the latest
`TEL` values for `FL`, `FR`, `RR`, and `RL`. Firmware uses compact lowercase
keys `fl`, `fr`, `rr`, and `rl`; the GUI normalizes them to uppercase labels.
Direct encoder GPIO telemetry uses all eight keys: `fla`, `flb`, `fra`, `frb`,
`rra`, `rrb`, `rla`, and `rlb`.

## Safe operating sequence

1. Keep the robot lifted, with wheels clear, and verify the emergency stop.
2. Connect and observe telemetry/status; do not auto-arm.
3. Press **ARM** only when ready. While armed the GUI sends a valid `PING`
   heartbeat every 100 ms (the firmware watchdog is 300 ms).
4. For a wheel test, choose a wheel, enter -100..100 power, and check the safe
   confirmation box. `WHEEL` is rejected by the GUI unless armed and confirmed.
5. Use **STOP (immediate)**, then **DISARM**, before lowering the robot or
   disconnecting. Heartbeats stop on disarm and disconnect.

`STATUS`, `RAW`, `SELFTEST`, and `ZERO` are available for diagnostics. Every
GUI command includes a monotonically increasing `seq=` field, echoed by
ACK/PONG. WHEEL uses `WHEEL,seq=N,name=FL|FR|RR|RL,dir=FWD|BACK|STOP`; signed
power selects direction while the firmware speed setting controls magnitude.
The
`VEL` panel is labeled transport-only and sends only after a connected link is
present; it must not be used as a motor or odometry interface.

## Ten-minute link test

With the robot lifted and motors disarmed, connect the GUI and leave it open
for ten minutes. Record TX/RX/CRC/parse counters at start and end, and watch
that telemetry continues updating. CRC should remain zero; investigate cable,
power, baud, or interference if RX stops or CRC rises. This is a manual test,
not an automated hardware test.

The future ROS 2 driver should reuse the framing/CRC contract and validated
transport boundary. Odometry is deliberately not included in this phase.
