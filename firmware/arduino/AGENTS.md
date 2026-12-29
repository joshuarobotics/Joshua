# Arduino Uno R3 — JoshuaWire revision 4 STEP/DIR firmware

Follow the repository [instructions](../../AGENTS.md) and applicable ancestor
`AGENTS.md` files before changing or running this subsystem.

This image and the host board binding use JoshuaWire 0.2.0 / wire revision 4.
Update the host and firmware from the same checkout.

## Status

The host binding (`ArduinoBoard` / `ARDUINO_UNO`), factory registration, config
preset, and firmware source (`uno-serial`) mirror the ESP32/Teensy serial
STEP/DIR path. Native Bazel tests exercise the actual dispatch, serial framing,
and STEP/DIR backend with simulated GPIO, clock, and EEPROM. AVR cross-build
SRAM/flash sizing, flashing, and physical motion remain unverified until built
with PlatformIO and run in an explicitly authorized hardware session.

## Layout

- `src/main.cpp`: EEPROM boot-counter ID, Uno pin validation, and shared loop.
- `src/channel_table.c`: single STEP/DIR channel slot (`g_channels[1]`), with no default pins.
- `src/transport_serial.cpp`: incremental bounded Arduino `Serial` I/O.
- `firmware/common/joshua_stepdir_device.cpp`: discovery, profile callbacks,
  cached feedback, resource ownership, and safety using the shared endpoint.
- `firmware/common/backend_stepdir.cpp`: nonblocking STEP edges and GPIO enable.

## Firmware selection

| Environment | Artifact | Role |
| --- | --- | --- |
| `uno-serial` | `.pio/build/uno-serial/firmware.hex` | JoshuaWire UART, STEP/DIR (1 channel) |

Artifact paths are relative to `firmware/arduino`. Use host and firmware from
the same checkout; wire revision 4 and codec 0.2.0 are required.

## Prerequisites and install

Follow the [shared toolchain environment](../AGENTS.md#toolchain-environment).
Use a data-capable USB cable and an Arduino Uno R3 (`atmelavr` / `uno`). Record
resolved packages from [platformio.ini](platformio.ini); building needs no board.

## Build

From the repository root inside the container:

```bash
JOSHUA_ENV=uno-serial
pio run -d firmware/arduino -e "$JOSHUA_ENV"
pio pkg list -d firmware/arduino -e "$JOSHUA_ENV"
sha256sum firmware/arduino/.pio/build/"$JOSHUA_ENV"/firmware.hex
```

Check the PlatformIO RAM and flash summary after building: ATmega328P provides
2048 bytes of SRAM and 32256 bytes of flash, so keep `g_channels[1]` and leave
adequate stack headroom before flashing.

## Preparation

Identify the Uno R3 USB CDC ACM adapter by its serial identity and board
labeling inside the authorized container. Set the actual stable path, verify
its target, and close other owners:

```bash
JOSHUA_PORT=/dev/serial/by-id/REPLACE_WITH_VERIFIED_ARDUINO_UNO
readlink -f "$JOSHUA_PORT"
```

## Flash

Only for the currently authorized, identified board, in the same shell:

```bash
pio run -d firmware/arduino -e "$JOSHUA_ENV" --target upload --upload-port "$JOSHUA_PORT"
```

Require exit success and retain the avrdude write/verification log.

## Return to normal boot

Optiboot boots the uploaded application automatically after reset. Re-identify
the `/dev/ttyACM*` / `/dev/serial/by-id/` path before a protocol check. Do not
start motor commands merely because the upload succeeded.

## Verify

First confirm enumeration and the selected artifact/host revision. Use the
[serial preflight and handshake](../../docs/JOSHUA_WIRE_VALIDATION.md#build-and-preflight-no-hardware-access):
validate [arduino_uno_stepper_demo.pbtxt](../../config/config_preset/example/arduino_uno_stepper_demo.pbtxt)
with `--dry_run`, then perform an explicitly authorized handshake with
`--confirm_hardware`.

## Recovery and troubleshooting

Check cable/data access, permissions (`dialout`), exclusive port access, and
board identity before retrying. Record the commit, artifact SHA256, resolved
tool/package versions, RAM/flash usage, board identity, upload result, handshake
result, power state, and unresolved gaps.

## Wiring / Pinout

Pin numbers are host-configured (`StepDirConfig.step_pin`/`dir_pin`/`enable_pin`
in the `.pbtxt`), not hardcoded in `channel_table.c`. Valid Uno outputs are
pins 2–19 (`2`–`13` digital, `14`–`19` analog `A0`–`A5`). Pins `0` and `1` are
reserved for hardware UART0 carrying JoshuaWire.

`config/config_preset/example/arduino_uno_stepper_demo.pbtxt` defaults to
`STEP` = pin `2`, `DIR` = pin `3`, `ENABLE` = pin `4`, `enable_active_low: true`,
and `step_pulse_width_us: 20`. Reference TB6600 wiring matches
[Teensy](../teensy/41/AGENTS.md#wiring--pinout).

## Known gaps / Evidence and limitations

- EEPROM bytes `0..7` are reserved for the persistent non-zero `boot_id` counter
  because ATmega328P has no hardware TRNG peripheral.
- Feedback is an open-loop pulse count and commanded rate, not encoder data.
- Position moves use the configured maximum pulse rate; no acceleration ramp.
- Physical stop verification is not supported or advertised.
- Arduino Uno R3 auto-resets via DTR on serial open; the preset sets
  `post_open_settle_ms: 2000`.
- AVR `atmelavr` cross-build, SRAM headroom, flashing, and physical motion are
  not yet qualified on real hardware.
- The 20 ms serial TX-fault budget (`JW_SERIAL_TX_STOP_TIMEOUT_MS`) and
  single-slot response retention mirror Teensy/ESP32; see
  [serial fault budget](../common/AGENTS.md#serial-transmit-fault-budget).
