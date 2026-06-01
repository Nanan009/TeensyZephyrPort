# TeensyZephyrPort

This repository contains a Zephyr/Teensy migration of the UCR FSAE vehicle
control unit firmware originally developed in the `vcu26E` STM32 HAL project.

The original STM32 firmware is used as reference material. The active Zephyr
work is located under `zephyrproject/apps/`.

## Current Status

The Zephyr environment has been set up for the Teensy 4.0 target.

A lightweight heartbeat/demo application has been built, flashed, and verified
working on real Teensy 4.0 hardware. This confirms that the basic Zephyr
toolchain, build process, flashing flow, application startup, and GPIO/LED
output path are functional.

The VCU port is still incomplete and should be treated as a work-in-progress
migration.

## Repository Layout

```text
TeensyZephyrPort/
+-- zephyrproject/
    +-- apps/
        +-- teensy40_demo/
        |   +-- src/main.c
        |   +-- CMakeLists.txt
        |   +-- prj.conf
        |
        +-- vcu26E/
            +-- src/main_teensy.c
            +-- src/main.c
            +-- src/inverter.c
            +-- include/main.h
            +-- include/inverter.h
            +-- CMakeLists.txt
            +-- prj.conf
```

## Important Distinction

`teensy40_demo/` is the known-good Zephyr hardware demo. It should be used
first to confirm that the environment, flashing process, and Teensy board are
working.

`vcu26E/` contains the active VCU migration. The current Zephyr app entrypoint
is:

```text
zephyrproject/apps/vcu26E/src/main_teensy.c
```

The copied STM32 files, such as `main.c`, `inverter.c`, `main.h`, and
`inverter.h`, are reference files from the original firmware. They are not fully
Zephyr-native yet.

`CMakeLists.txt` is currently configured to build `main_teensy.c`.

## Verified Hardware Status

The `teensy40_demo` heartbeat program has been built, flashed, and verified
working on real Teensy 4.0 hardware.

This confirms that:

- The Zephyr environment can build for the `teensy40` target.
- The Teensy 4.0 can be flashed successfully.
- The Zephyr application starts and runs on the board.
- Basic GPIO/LED output works through Zephyr.
- The heartbeat demo can be used as the known-good baseline before testing the
  VCU port.

## Demo App

A lightweight Teensy 4.0 multi-thread demo is located at:

```text
zephyrproject/apps/teensy40_demo/
```

It includes:

- Blink thread
- CAN simulation thread
- Heartbeat/status thread

This demo is the current known-good baseline for future firmware members.

## VCU Port

The partial VCU migration is located at:

```text
zephyrproject/apps/vcu26E/
```

The current active source file is:

```text
zephyrproject/apps/vcu26E/src/main_teensy.c
```

This file is intended to rewrite the original STM32 VCU loop using Zephyr APIs
for:

- ADC
- CAN
- GPIO
- Timing
- Logging

The copied STM32 files are included so future developers can compare the
original behavior against the Zephyr implementation.

## Not Yet Verified

The following items still need to be tested or completed:

- `vcu26E` Zephyr app running on real Teensy 4.0 hardware
- APPS1, APPS2, and BSE ADC readings on real hardware
- CAN transmit output on Teensy hardware
- Inverter CAN frame format and byte layout
- Inverter enable/control sequence
- Full RTD sequence
- Brake light behavior
- Safety behavior parity with the original STM32 firmware
- Board-specific overlays or device tree configuration for final hardware
  wiring

## Build Notes

The exact build command may depend on the current working directory.

From the Zephyr workspace, the demo app should be built with a command similar
to:

```sh
west build -p always -b teensy40 apps/teensy40_demo
```

The VCU port should be built with a command similar to:

```sh
west build -p always -b teensy40 apps/vcu26E
```

If building from inside the `zephyr` folder, the app path may need to be
adjusted, for example:

```sh
west build -p always -b teensy40 ../apps/teensy40_demo
```

or:

```sh
west build -p always -b teensy40 ../apps/vcu26E
```

The folder passed to `west build` should be the folder containing the Zephyr app
`CMakeLists.txt`.

## Recommended Next Steps

1. Build and flash `teensy40_demo` to confirm the known-good baseline still
   works.
2. Build the `vcu26E` Zephyr app for the `teensy40` board.
3. Verify that the `vcu26E` app starts and runs on real Teensy hardware.
4. Verify ADC pin mappings for APPS1, APPS2, and BSE.
5. Log raw ADC values over serial and confirm expected voltage ranges.
6. Verify CAN TX on Teensy hardware using a CAN analyzer or another CAN node.
7. Compare the Zephyr inverter CAN frame against the original STM32
   `inverter.c`.
8. Confirm CAN ID, byte order, torque scaling, enable bits, and command layout.
9. Add or complete the missing RTD state machine.
10. Split `main_teensy.c` into smaller Zephyr-native modules after behavior is
    verified.

## Notes for Future Developers

Do not try to directly compile the copied STM32 HAL code as-is in Zephyr. The
copied files are useful references, but STM32 HAL calls need to be replaced with
Zephyr device APIs.

Future work should continue from the known-good heartbeat demo first, then move
into ADC verification, CAN verification, RTD logic, and finally the full VCU
behavior.
