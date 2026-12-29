# TP-100: transformer tap position indicator firmware

Firmware for a device that tells you which tap a power transformer's on-load tap changer is on. It reads the resistor chain in the tap changer (3-wire, 10 to 1000 Ω per step, up to 35 taps), shows the tap number, sends it as an isolated 4-20 mA signal and over Modbus RTU, and raises an alarm on broken wires, shorts or a changer stuck between taps.

<p dir="rtl">فرم‌ور دستگاه نشان‌دهندهٔ موقعیت تپ ترانسفورماتور: شمارهٔ تپ را می‌خواند، نمایش می‌دهد و به صورت ‎4-20mA و Modbus به اتاق کنترل می‌فرستد.</p>

- MCU: STM32G030C8T6, bare metal (CMSIS), built with PlatformIO: `pio run`
- `src/` firmware, `test/` PC tests and Renode emulator tests, `boards/` board definition
- Docs: [user and programming guide (Persian)](docs/FIRMWARE-fa.md), [Modbus map](docs/MODBUS.md)

PC test build:
```sh
gcc -std=c11 -O2 -Isrc test/test_logic.c src/tap.c src/logic.c src/store.c src/modbus.c src/ui.c -lm -o t && ./t
```

**Status:** verified in PC tests and in the Renode emulator, not yet on a built board. Do not use it on live equipment without your own validation. Hardware design files are not part of this repository.
