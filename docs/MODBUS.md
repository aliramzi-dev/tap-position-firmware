# TP-100 Modbus RTU map

Default: address 1, 19200 baud, 8E1. Functions 03, 04, 06, 16. Address 0 = broadcast (writes only). Registers are 0-based.

## Input registers (function 04)
| Reg | Meaning |
|---|---|
| 0 | Tap number as shown (signed); -32768 = never measured |
| 1 | Tap index 1..N, 0 = never measured |
| 2 | Status bits: 0 valid, 1 fault, 2 loop open, 3 clock valid, 4 EEPROM ok, 5 learning, 6 low range, 7 learned table in use, 8 tap change in progress, 9 maintenance (loop test or calibration), 10 commissioned, 11 tap found at power-up differs from the last one stored |
| 3 | Fault code: 1 HI open, 2 COM open, 3 LO open, 4 chain shorted, 5 stuck between taps, 6 loop open, 7 EEPROM, 8 no signal, 9 COM shorted, 10 not commissioned |
| 4 | Loop current commanded now, uA (also during tests) |
| 5, 6 | Operation counter, high / low word |
| 7 | Chain resistance, ohm |
| 8 | Wiper ratio x 10000 |
| 9 | 5 V supply, mV |
| 10, 11 | Unix time (uptime in seconds until the clock is set) |
| 12 | Stored events |
| 13 | Firmware version x 100 |
| 14 | Taps recorded while learning; number of taps + 1 = more contacts seen than configured |
| 20..28 | Event selected by holding register 14: sequence (2), time (2), type + 256 x clock valid, from, to, counter low, counter high. Read all 9 in one request |

Event types: 1 tap change, 2 fault, 3 fault cleared, 4 power-up (from = last tap stored, to = tap found), 5 settings (to: 1 saved, 0 failed, 4 counter cleared), 6 new reference after the tap settings were changed.

Always use register 0 together with status bit 0: when the bit is 0 the number is the last known tap, not the present one.

## Holding registers (functions 03, 06, 16)
| Reg | Meaning | Range |
|---|---|---|
| 0 | Address | 1..247 |
| 1 | Baud: 0 = 9600, 1 = 19200, 2 = 38400, 3 = 115200 | 0..3 |
| 2 | Parity: 0 none (2 stop), 1 even, 2 odd | 0..2 |
| 3 | Number of taps | 2..35 |
| 4 | Number of the first tap (signed) | -99..99 |
| 5 | Direction: 1 = HI end is the first tap | 0..1 |
| 6 | Settling time, ms | 100..5000 |
| 7 | Stuck alarm after, s | 2..600 |
| 8 | Loop during a fault: 0 = 2 mA, 1 = 22 mA, 2 = hold | 0..2 |
| 9 | Loop test current, uA; 0 = normal. Ends by itself after 5 minutes; relay drops and valid is 0 meanwhile. Not stored | 0, 2000..22000 |
| 10, 11 | PWM duty for exactly 4.000 / 20.000 mA | 9500..11700 / 49500..56500 |
| 12, 13 | Unix time; writing the low word sets the clock | |
| 14 | Event to read, 0 = newest | |
| 15 | Command: 0xA501 learn, 0xA502 stop learning, 0xA503 factory settings, 0xA504 clear counter, 0xA505 accept the learned taps (exception 3 unless the table is complete and the changer rests on its last tap) | |
| 32..66 | Learned ratios (read only) | |

Settings act at once and are stored shortly after the reply, at most every 5 s; unchanged values are not written again. A new address or speed is used from the next request. Exception 4 = clock crystal or EEPROM does not work.

A new unit shows E10 and keeps the relay released and the loop at the fault level until the number of taps has been confirmed once: save in the menu or write register 3. 0xA503 brings this state back.
Function 16 may cover registers 0..11, or 12..13 together; the clock and the commands cannot be mixed with settings in one request.
Changing the number of taps, the first number or the direction makes the unit confirm the tap again (about 1 s).
