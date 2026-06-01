# Teensy 4.0 Multi-thread Demo

This app is a lightweight Teensy 4.0 demo showing Zephyr thread usage with:

- one LED blink thread
- one CAN simulation thread
- one heartbeat/status thread
- different priorities and sleep intervals

### Files

- `src/main.c` — multi-thread demo source
- `CMakeLists.txt` — Zephyr app build config
- `prj.conf` — minimal Zephyr runtime configuration

### Notes

- The app uses `led0` if available on the board, otherwise it falls back to `printk` logs.
- Thread priorities are intentionally different to demonstrate Zephyr preemptive scheduling.
- This demo is intended to sit alongside the `vcu26E` port in the same Zephyr workspace.
