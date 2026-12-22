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

## 4. R53 findings (December 2026)

Goal: use these logs to help set up a standalone ECU.

### Standard PIDs this car supports
Read from the ECU by the logger (`PIDS.TXT`). Mask 0x00 = `BE3EB811`, mask 0x20 = `80000000`.
- Usable for logging: FuelSys 0x03, Load 0x04, Cool 0x05, STFT1 0x06, LTFT1 0x07, MAP 0x0B, RPM 0x0C, Speed 0x0D, Timing 0x0E, IAT 0x0F, Throttle 0x11.
- Also supported, not in the logger: 0x01, 0x13, 0x14 and 0x15 (O2 sensor volts), 0x1C, 0x21.
- **Not supported:** MAF 0x10, bank 2 trims 0x08 and 0x09, and everything above 0x21, including absolute load 0x43. There is no usable airflow figure in the standard PIDs.

### What the values mean
- MAP is measured after the supercharger, so it reads boost: up to 208 kPa in the logs. Use RPM and MAP as the table axes.
- Load is the ECU's calculated load. It stops at 100% (median MAP about 121 kPa on those rows), so it is no use in boost.
- The stock O2 sensor is narrowband. Trims only mean something in closed loop (FuelSys = 2). In enrichment, use the external wideband.
- Lambda in the logs cannot go below 0.741 (0.5 V, the first calibration point). Treat 0.741 as "0.741 or richer". Log LAMBDA_V too, so it can be recalculated.
- Logged timing is the final value and may include knock or temperature corrections.

### Sampling
- Section 1 predates the faster polling. Logs now run at about 4 Hz, roughly 50 ms per K-line read.
- The values in a row are read one after another, so they do not line up during fast changes. Build tables from steady sections and use the median of each cell.
- Slow parameters (including FuelSys and trims) are read every 10th pass, about every 2 s.

### Next step for airflow (not started)
Read BMW's own diagnostic data over K-line (sections 2 and 3), which may include air mass or injection time. This is unconfirmed. Measuring injector pulse width directly is the alternative.

## 5. BMW protocol findings (2026-12-22, from the web, not yet tested on the car)

Supersedes the guesses in section 2. INPA is not needed for the data list or the scaling.

### Connection
- The engine ECU is probably a Siemens EMS2000. Two sources put it on OBD pin 7, the pin already used,
  with the cluster and body modules on pin 8: [EMS2K-R50](https://github.com/jonathan-gtd/EMS2K-R50)
  (written for the R50) and [r53obd](https://r53obd.com/).
- The EMS2K-R50 project uses 9600 baud, even parity, and calls the protocol DS2.
- The [EDIABAS file for EMS2K](https://emdzej.github.io/ediabasx-docs-sgbd/sgbd/EMS2K) describes
  numbered data blocks (LIDs) and diagnostic sessions, which are KWP2000 ideas, and its first data
  byte is byte 6. That fits KWP2000* framing (`B8 12 F1 <len> ...`) with service 0x21. This is an
  inference, so the BMW test mode tries both formats.

### Data blocks of interest
Scaling is from the same file: value = raw x factor + offset. The byte positions of these values are
not given there. They have to be worked out from real replies.

| Block | Value | Factor | Offset | Unit |
| --- | --- | --- | --- | --- |
| 0x14 | Knock sensor voltage (KNKS_BAS) | 0.00489 | 0 | V |
| 0x14 | Knock ignition correction (IGA_CYL_KNK0) | 0.001459144 | 0 | deg crank |
| 0x14 | Knock window energy, noise level (KNK_EGY_0, KNKS_0) | 1 | 0 | - |
| 0x14 | Ignition angle per cylinder (IGA_IGC_0 to 3) | -0.375 | 72 | deg crank |
| 0x16 | Mass airflow (MAF_KGH) | 0.25 | 0 | kg/h |
| 0x19 | Injection time (TI_V_000) | 0.0039999542 | 0 | ms |
| 0x19 | Pre-injection time (TIPR) | 0.016 | 0 | ms |
| 0x18 | Engine speed (N) | 1 | 0 | rpm |
| 0x13 | Manifold pressure (MAP, MAP_UP) | 0.036621653 | 0 | hPa |
| 0x13 | Coolant and intake temperature (TCO, TIA) | 0.75 | -48 | deg C |

- The engine has no air mass meter, so MAF_KGH is the ECU's own calculation.
- RPM, MAP and temperatures are also standard PIDs, so they can be used to check the decoding.

### Next steps
1. Run the BMW test with the ignition on, then at idle, and work out the byte positions.
2. Log the blocks. The same file lists a 62.5k baud session, but only for programming. Do not use it
   for logging until it is understood.
