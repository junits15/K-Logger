# K-Line logger: session notes (2026-11-01)

## 1. Why ~2 Hz instead of the 15 Hz seen on the Mega test
- The ESP32 firmware and the finalized Mega sketch (`K-Line_logger`) use byte-identical OBD9141 libraries and the same polling loop (`getCurrentPID` per PID, one CSV row per pass).
- Library timing per PID: 6 request bytes x 5 ms `OBD9141_INTERSYMBOL_WAIT` (30 ms), plus about 30 ms ECU response wait, plus echo read. That is about 65-80 ms per PID, so 6 PIDs take about 0.45 s, or roughly 2 Hz.
- 15 Hz x 6 PIDs needs about 11 ms per request. The one-time 15 Hz test must have used different timing (shorter or no inter-byte delay, tighter timeouts, or a different protocol path). It was never saved.
- ESP32 also adds `vTaskDelay(1)` per PID, which is minor.
- Possible experiment (dismissed for now): set `OBD9141_INTERSYMBOL_WAIT` to about 0-1, drop the `vTaskDelay(1)`, tighten timeouts, and watch `Passes/s` in the car.

## 2. 2006 Mini Cooper extra (non-standard) data
- Not Mode 01 PIDs. Manufacturer data is reached through BMW diagnostics on the K-line: KWP2000 (ISO 14230) on a 2006 car, DS2 on older cars (unverified for this ECU).
- Requests use ECU-specific addressing (not `0x6A 0xF1`) and manufacturer service IDs. INPA/EDIABAS define them in per-ECU SGBD (.prg) files.
- Web search was generic and unsourced. The ECU name "MS5150/MSM4.1" is NOT verified.
- Transceiver L9637D (UART1, RX pin 22, TX pin 21 in `include/board.h`) is electrically suitable. The baud rate may differ (10400 for KWP, 9600 even parity for DS2). Check which OBD-port pin carries the engine ECU's K-line, since BMW/Mini can use a pin other than 7.

## 3. Plan once INPA data is available
Get from INPA:
1. Exact ECU/DME name, part number and software version.
2. Baud rate and init type (fast or 5-baud).
3. A trace of live-data requests and responses (EDIABAS trace log or a K-line sniffer), plus the displayed values for checking scaling.

Firmware work to add:
- Raw-frame request function, using the OBD9141 library's KWP framing as a base.
- Correct init and target/tester addresses.
- A decode table (request bytes, scaling, units) alongside the PID catalog.
- Timing adjustments for this ECU.
