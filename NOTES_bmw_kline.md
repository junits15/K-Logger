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

## 5. BMW protocol findings (2026-12-22)

Supersedes the guesses in section 2. Taken from a trace of ISTA talking to this car at idle, plus the
[EDIABAS file for EMS2K](https://emdzej.github.io/ediabasx-docs-sgbd/sgbd/EMS2K), which lists the
values and their scaling. The trace is in the project files, not here, because it may hold the VIN.

### Connection
- Siemens EMS2000 on OBD pin 7, the pin already used. The cluster and body modules are reported to be
  on pin 8 ([source](https://github.com/jonathan-gtd/EMS2K-R50), written for the R50).
- 9600 baud. Parity is not in the trace; even is what EDIABAS uses for this connection type.
- Request `B8 13 F7 <len> <data> <xor>`, reply `B8 F7 13 <len> <data> <xor>` (KWP2000* framing).
- The ECU is address 0x13 and the tester 0xF7. ISTA got no answer from 0x12, or using tester 0xF1.
- No wake-up or session start is needed: ISTA goes straight to `1A 80` (identification).
- `21 <block>` reads a data block. The reply data starts with `61 <block>`, then the payload.

### Data blocks
Value = raw x factor + offset. Bytes count from the start of the payload, high byte first.

| Block | Bytes | Value | Factor | Offset | Unit | Basis |
| --- | --- | --- | --- | --- | --- | --- |
| 0x16 | 0-1 | Air mass (MAF_KGH) | 0.25 | 0 | kg/h | ISTA |
| 0x19 | 0-1 | Pre-injection time (TIPR) | 0.016 | 0 | ms | order |
| 0x19 | 4-5 | Injection time (TI_V_000) | 0.0039999542 | 0 | ms | ISTA |
| 0x14 | 0-1 | Knock sensor voltage (KNKS_BAS) | 0.00489 | 0 | V | ISTA |
| 0x14 | 2-3 | Knock ignition correction (IGA_CYL_KNK0, signed) | 0.001459144 | 0 | deg | ISTA |
| 0x14 | 4, 5 | Knock window start, length | 1 | 0 | deg | ISTA |
| 0x14 | 6-7 | Knock window energy (KNK_EGY_0) | 1 | 0 | - | ISTA |
| 0x14 | 8 | Knock noise level (KNKS_0) | 1 | 0 | - | ISTA |
| 0x14 | 9-12 | Ignition angle, cylinders 1, 2, 3, 4 | -0.375 | 72 | deg | ISTA |
| 0x14 | 13 | Ignition angle set point (IGA_SP) | 0.375 | -23.625 | deg | ISTA |
| 0x18 | 0 | Battery voltage | 0.11294118 | 0 | V | order |
| 0x18 | 1 | Vehicle speed | 1 | 0 | km/h | order |
| 0x18 | 2-3 | Engine speed | 1 | 0 | rpm | ISTA |
| 0x18 | 9 | Calculated load | 0.39215686 | 0 | % | ISTA |
| 0x13 | 0, 1 | Coolant, intake air temperature | 0.75 | -48 | deg C | ISTA |
| 0x13 | 2-3 | Manifold pressure (MAP) | 0.036621653 | 0 | hPa | ISTA |
| 0x13 | 4-5 | Pressure between throttle and supercharger (MAP_UP) | 0.036621653 | 0 | hPa | ISTA |
| 0x17 | 0-1 | Short term fuel trim (signed) | 0.001525902 | 0 | % | ISTA |

- **ISTA** = matches the value ISTA showed. Block 0x14, air mass, injection time and
  engine speed were checked with the engine revved, up to 3070 rpm. The others have only been
  checked near idle.
- **order** = ISTA did not show it. Placed by the order in the EDIABAS file, which fits the payload
  length exactly.
- A negative knock correction means less advance. It reached -7.47 deg during throttle blips.
- The ignition set point reads 72 deg (raw 255) for most of the time off idle. Do not treat that as a
  real angle.
- There is no air mass meter, so air mass is the ECU's own calculation.

### First run on the car (2026-12-22, warm-up idle)
- All 28 blocks answered, with no damaged replies. The values are plausible for idle: 741 rpm, MAP
  40.9 kPa, air mass 9.5 kg/h, injection 1.71 ms, 9 deg on all cylinders, no knock correction.
- 120 of 120 speed reads worked, with 20, 5 and 0 ms between requests. No gap is needed.
- A read takes its time on the wire (1.15 ms a byte, both ways) plus about 36 ms, which is the ECU
  waiting before it answers. With no gap, the default list (five blocks, two more on every tenth row)
  should take about 360 ms: 2.7 rows a second.

### Three states on the car (2026-12-23)
Hot idle, about 2,000 rpm with no load, and ignition on with the engine off. No damaged replies.

- Engine off, MAP and MAP_UP both read 101.4 kPa, which is plain air pressure. That confirms their
  scale and that they are absolute. The EDIABAS file calls MAP_UP "before the throttle", but it reads
  36.6 kPa at idle, so it sits after the throttle, before the supercharger.
- Engine off, air mass (2.75 kg/h), knock voltage and energy, ignition angles and the MAP set points
  do not mean anything. The throttle rests at about 8 deg.
- Block 0x17 holds each long term trim twice: the stored value (bytes 4-5 additive, 8-9
  multiplicative) and the one applied now (6-7 and 10-11). The additive trim is applied at idle and
  the multiplicative one off idle, so the multiplicative one reads 0 at idle.
- Trims: at hot idle +2.6% average short term and -0.116 ms. At 2,195 rpm -3.3% and -6.0%, so the ECU
  is taking out about 9% there. The +11% of 2026-12-22 came with 64 deg C intake air.
- A/C pressure read 0.9 bar every time, engine off included, from a sensor voltage of 0.40 V. ISTA shows
  the same. A charged system at rest should read several bar.

### ECU memory (2026-12-23)
Read with service 0x23 (`23 00 <high> <low> <length>`), which needs no session or security access.
IRAM and XRAM read fully. EXRAM answers from 0xC000 to 0xD7FF and refuses 0xD800 up (code 0x52).
Values are low byte first. The timing service (0x83) is refused with code 0x80, "not supported in the
current diagnostic mode".

Places that fit the data blocks at engine off, warm idle and about 2,100 rpm, with the same scaling:

| Address | Bytes | Seems to be |
| --- | --- | --- |
| 0xC950, 0xC864, 0xCA70 | 2 | Engine speed |
| 0xC9B8 | 2 | MAP (the only match) |
| 0xC9AC, 0xC9AE, 0xC852, 0xC73A | 2 | Air mass |
| 0xC8DC, 0xCBAC, 0xCBC8 | 2 | Injection time |
| 0xC40F | 1 | Load (the only match) |
| 0xC416 | 1 | Ignition angle, as 0.375 x raw - 23.625 (the only match) |
| 0xC460-0xC463 | 1 each | Knock noise level, one per cylinder |
| 0xC8EA-0xC8F1 | 2 each | Knock energy, one per cylinder |

These came from three snapshots. See below for the check with changing revs. The knock correction was 0
throughout, so its place was not found this way.

A read costs about 36 ms of waiting plus 18 ms of framing before any data, so scattered values are not
much cheaper than blocks. The best mix found is block 0x14, 0xC9AC-0xC9B9 (air mass and MAP), and RPM and
injection time on their own: about 250 ms, or 4 rows a second, against 2.75 measured now.

The closed loop flag is confirmed: it changed from 0 to 1 in a log at the moment the short term trim
left 0 and the wideband reading moved to 1.0.

### Memory places checked with changing revs (2026-12-23)
35 rounds between 809 and 2,818 rpm. 490 of 490
reads worked.

| Address | Value | Fit |
| --- | --- | --- |
| 0xC950 | Engine speed | correlation 0.9998 |
| 0xC9B8 | MAP | correlation 0.995 |
| 0xC73C | Air mass | same in 27 of 35 rounds |
| 0xCBAC | Injection time | correlation 0.989, the best of the candidates |
| 0xC40F | Load | same in 28 of 35 |
| 0xC416 | Ignition angle for all cylinders | same in 27 of 35 |
| 0xC418 | Ignition set point, as 0.375 x raw - 23.625 | same in 32 of 35 |
| 0xC460 | Knock noise, block 0x14 byte 8 | correlation 0.66; the other three about 0 |

So block 0x14 reports the knock noise of one cylinder only, taken to be cylinder 1. 0xC460 to 0xC463 and
0xC8EA to 0xC8F1 are taken to be cylinders 1, 3, 4, 2, the firing order. That order is not proven.

These fit their blocks in all three snapshots, but have not been checked with changing revs: MAP_UP 0xE4BE,
coolant 0xC580, intake air 0xC583, pedal 0xC56B, battery 0xC5EF, set points for throttle 0xCB8E, MAP
0xCB90 and MAP_UP 0xCB92, applied trims 0xC926 (multiplicative) and 0xC928 (additive).

### A list of our own (service 0x2C, 2026-12-23)
Engine off, the ECU opened both the standard (0x81) and the development (0x86) session. In each it took
`2C F0 03 01 02 00 C9 B8` (two bytes from memory as block 0xF0), returned them for `21 F0`, and cleared
the list with `2C F0 04`. The timing service (0x83) stayed refused with 0x80, so the wait before a reply
cannot be shortened. Reads took the same time during and after the test.

Tests with several values, engine off. The standard and the development session behaved the same:

| Request | Result |
| --- | --- |
| Several addresses in one request, position counted in bytes from 1 | works |
| The same, position counted in values | accepted, but the values overlap |
| Several values from data blocks in one request | works |
| Addresses and data blocks in one request | refused, code 0x12 |
| Position 0 | refused, code 0x50 |
| A second request that adds to the list | refused, code 0x50 |
| A second list (0xF1) beside the first | refused, code 0x12 |
| Memory reads (service 0x23) during the session | refused, code 0x12 |

So there is one list, described in one request: `2C F0`, then `03 <position> <length> 00 <high> <low>` for
each value. A list of 26 values works, also with the engine running. The limit is not known.
BMW logging tries all values, then fewer.

### Where the data blocks get their values
A list can also name a data block: `01 <position> <length> <block> <byte>`, with the byte counted from 1.
It returns memory from the place of that byte, low byte first, not the bytes of the block. The ECU looks
the place up in a table for each block, with one address for every byte. Byte 0 is just before the table,
and holds a pointer to the table of the next block. So `2C F0 01 01 28 17 00` returned the table of block
0x18: 4 other bytes, then 0xC5EF, 0xC5F8, 0xCA71, 0xCA70, 0xC807, 0xC806, 0xC300, 0xC301, 0xC359, 0xC40F.

- That matches the places found before for battery, engine speed and load, and gives vehicle speed
  (**0xC5F8**) and purge (**0xC359**). The table of block 0x19 follows, with injection time at 0xCBEC.
- BMW logging reads the tables of blocks 0x11, 0x13, 0x14, 0x16 and 0x17 this way to find knock
  correction, throttle angle, short term trim and others. It assumes that each table leads to that of the
  block with the next number, as 0x17 leads to 0x18 and 0x19. It uses a table only if all its addresses
  make sense, and a value only if it then matches its data block.
- BMW TEST saves the tables of all blocks.

### Row rates
- Data blocks: 364 ms a row, 2.75 rows a second (measured).
- Grouped memory reads: 250 ms a row, 4.0 rows a second (measured): RPM, then air mass and MAP together,
  then injection time, then one more request in turn.
- One list: 90 ms a row, 11.1 rows a second (measured with 29 bytes, 85 to 104 ms).

### First log with the list (2026-12-23)
434 rows in 39 s, free revving in neutral up to 3,736 rpm and 162 kPa, with no empty cells.

- The ECU's tables gave these addresses: knock correction 0xC8DE, knock sensor voltage 0xF71C, ignition
  cylinder 1 0xF482, closed loop flags 0xC4B1, knock window length 0xC491.
- Air mass fits the engine: it gives a volumetric efficiency of about 0.6 at idle and 0.8 at 100 to
  160 kPa. Idle values agree with the log made from memory reads.
- `Ign` equals `Ign1` in 424 of 434 rows. The rest differ by up to 1.9 deg while the angle moves fast.
- Each cylinder's knock noise follows its own knock energy (correlation of the changes 0.95 to 0.97)
  and not that of the others (0.24 at most). So 0xC460 + n goes with 0xC8EA + 2n. Which cylinder is
  which is still assumed.
- The closed loop flag stayed 1 here, but it was not live: see "The closed loop flag" below.

Knock correction was not 0 only after the four fast openings to full throttle. It looks like a preset
reaction to the throttle (tip-in retard), not to knock:
- It starts in the same row as the pedal or the one after, once at 28 kPa, where knock is not plausible.
- It has the same steps each time: -6.7 then -8.6 deg at about 1,000 rpm, -6.0 then -7.8 at 2,350 rpm. It
  then returns to 0 by about 3 deg a row.
- The knock energies were normal when it started. Energies up to 13,760 with a gentle throttle gave no
  correction.

That does not show that there was no knock. One cylinder 2 reading was 20,493 during a stab, about six
times its usual value.

For a standalone ECU: do not put this correction in the base ignition map, take timing for that map from
steady load only, and set up tip-in retard on its own.

### First road logs (2026-12-23)
Two drives, 276 s with 13 values from the ECU (11.4 rows a second) and 371 s with 26 (8.6). The car is fully
factory, runs on 93 octane and had no knock trouble codes.

- Speed (block 0x18 byte 1, 0xC5F8) is in km/h. Engine speed divided by it falls into four bands: 115.4,
  69.8, 50.0 and 40.7. The overall ratios of gears 1 to 4 in the 2004 to 2006 gearbox are 12.789, 7.793, 5.651
  and 4.615, which gives a tyre circumference of 1.85 to 1.89 m. The stock sizes are 1.94 to 1.95 m
  unloaded. Not compared with GPS.
- The words after 0xC8DE are the knock correction of the other cylinders, in the same order as the energies:

| Address | Value | Name | Old name |
| --- | --- | --- | --- |
| 0xC8DE | Knock correction of cylinder 1 | `KnkCor1` | `KnockCor` |
| 0xC8E0 | Cylinder 3 | `KnkCor3` | `KnkCorA` |
| 0xC8E2 | Cylinder 4 | `KnkCor4` | `KnkCorB` |
| 0xC8E4 | Cylinder 2 | `KnkCor2` | `KnkCorC` |
| 0xC8E6 | Average of the four | `KnkCorAv` | `KnkCorD` |
| 0xC460 | Knock noise of cylinder 1 | `KnkLvl1` | `KnockLvl` |
| 0xC8EA | Knock energy of cylinder 1 | `KnkEn1` | `KnockEn` |

- 0xC8E6 is the average to within 0.01 deg in all 214 rows with a correction. A jump in the energy of cylinder 2
  (18,438) came in the same row as a correction of 0xC8E4 alone. Which cylinder is which still assumes the
  firing order.
- `Ign` includes the average correction: at full throttle it follows `KnkCorAv` one to one (44 rows).
- At steady full throttle in 2nd gear the ECU pulled up to 8.2 deg on cylinders 1 and 2 above 5,800 rpm and 6.0
  on cylinder 3, none on 4. Part of it (3.7, 3.7, 2.6 and 0) stayed for the next pulls and faded slowly. So
  it is not tip-in retard. Whether the ECU heard knock or other noise is not known.
- Tip-in retard is mostly 1.5 to 4.5 deg, about equal on all cylinders, on top of what stayed.
- Injection takes the whole of the two revolutions (100%) from 6,700 rpm. Lambda was 0.75 to 0.83 there.
- At full throttle lambda was 0.95 to 1.0 from 2,000 to 3,700 rpm and 0.80 to 0.88 above 4,000.
- The short term trim was exactly 0 at full throttle in 97 of 99 rows. The closed loop flag was not live.

### The slow fifth row (2026-12-24)
In both road logs every fifth row took 75 to 82 ms longer. That was `ThrDeg`: it only ever changed in that
row (499 of 499 and 507 of 507 changes), so it was not in the list and came from data block 0x13. All other
values changed in every row. Without it the rows take about 73 and 100 ms.

Why its address was not found is not known, because the logger did not record it. It is in none of the
memory that can be read (0xC000 to 0xD7FF, 0xE000 to 0xE7FF, 0xF600 to 0xFDFF), but the ECU's list also
takes other places: ignition cylinder 1 is at 0xF482. Block 0x13 needed the longest table read, 48 bytes,
where 40 is the longest known to work, and one odd address made the logger drop the whole table. In a
simulated ECU both give the same slow fifth row.

Changes, tested with the simulated ECU only:
- Tables are read only as far as needed (28 bytes for `ThrDeg`), and one odd address no longer drops the rest.
- If a value is still left over, the logger makes the list from data block bytes instead of addresses:
  `2C F0`, then `01 <position> <length> <block> <byte>` for each. The ECU then looks up the places itself. Values
  in no data block are read as the memory after one that is: 0xC8DE for the corrections, 0xC460 for the
  noise levels, 0xC8EA for the energies and 0xC40F for `Ign`. It keeps this list only if fewer values are left.
- `BMWLIST.TXT` shows which tables were read, and what they hold for a value that was left out.
- The rate should be about 13 rows a second with the 13 values of the first log and 9.8 with the 26 of the second.

### Injection time while cranking (2026-12-28)
Injection time in the logged starts, all from 0xCBAC except where noted:

| Coolant | While cranking |
| --- | --- |
| 5 C | 0 until 1,335 rpm, then 10.6 ms |
| 25 C | 0 until 1,008 rpm, then 8.0 ms |
| 36 C | 0 until 1,087 rpm, then 7.4 ms |
| 47 C | 0 until 985 rpm, then 6.9 ms |
| 75 C (data block 0x19) | 10.9 and 11.9 ms while the engine speed still read 0 |
| 86 C (see below) | 10.9 ms while the engine speed still read 0, then 10.4 ms |

Engine speed and air mass changed in the same replies, so the link was not the cause. 0xCBAC is a copy that is
not updated while cranking. The ECU's table for block 0x19 names **0xCBEC**, which was equal to 0xCBAC in all
35 rounds with the engine running. `InjTime` now comes from 0xCBEC.

The start at 86 C was almost certainly read with the list by data block, where the ECU looks up 0xCBEC
itself. Its rows took 88.7 ms against 80.4; a simulated ECU gives 8 ms more for that list. The logger
changes to it if a value differs from its data block when connecting. Here that was probably the air mass, which
read 2.25 kg/h with the engine off and 0 in the other logs. `BMWLIST.TXT` of that log was not kept.

The same table puts the pre-injection time at 0xF4FC. It was 0 in all five tests with the engine off, and
12.26 to 12.46 ms, constant within each test, in all six with it running (coolant 62 to 87 C). `InjPre`
logs it.

The engine speed reads 0 for about the first half second of cranking, judged by when MAP starts to move.

Later the same day, read from 0xCBEC, all five logged starts showed the injection time while cranking. `InjPre`
appeared in the same row as the first injection time, 0.14 to 0.35 s before the engine speed, and then stayed:

| Coolant | `InjPre` | `InjTime`, first | `InjTime`, highest while cranking |
| --- | --- | --- | --- |
| 6.8 C | 21.5 ms | 20.1 ms | 24.1 ms |
| 54.0 C | 12.7 ms | 11.5 ms | 15.2 ms |
| 69.0 C | 12.4 ms | 10.9 ms | 12.6 ms |
| 75.8 C | 12.3 ms | 10.9 ms | 11.8 ms |
| 81.8 C | 12.3 ms | 10.9 ms | 11.0 ms |

So it depends on temperature and is set when the start begins, which fits a priming pulse. The battery voltage
was not logged, and may be part of these times.

### The slow fifth row, checked (2026-12-28)
`ThrDeg` is now in the list, at 0xF562 (`ThrPos` at 0xF3DF), and changes in all five row positions. Rows take 80 ms with 14 values
from the ECU, 12.4 a second.

### Pauses while saving (2026-12-28)
One log had 59 pauses of up to 0.9 s, mostly 0.49 s. They come every 2 s plus the pause, which is the time
between saves to the card (`SD_FLUSH_INTERVAL_MS`). Reading the ECU waited for the card. Two stretches of about
70 s had them, the rest of the log did not. Why the card was slow then is not known.

Rows now wait in memory for a task of their own to save them, so a slow card does not hold up reading. With a
simulated card and stalls of 0.5 s the longest pass went from 521 to 22 ms, with no rows lost. On the car,
31 minutes of logs in six files had no gap over 0.11 s. Most older logs had no pauses either, so that is a good
sign and not proof.

### The closed loop flag (2026-12-28)
0xC4B1, the place that the ECU's table gives for the flags in block 0x11, is a copy. The ECU seems to fill it
only when block 0x11 is requested:

- Read from the list, it never changed in any of 11 logs: always 1 in three, always 0 in eight (42,236 rows in
  all). Those have full throttle, fuel cut and long stretches with a moving trim. The value is
  that of the last check against block 0x11, which is the only time the logger asked for that block.
- Read from block 0x11, it does change. On 2026-12-23 it went to 0 after fuel cut and back to 1 three times. In the
  first log of 2026-12-28 (6b7021b or older) it went from 0 to 1 while warming up; the length of the rows shows that
  the logger was asking for the block there.
- In the memory dumps, 0xC4B1 to 0xC4B4 hold bytes 2 and 3 of block 0x11 and then 4 and 5 of block 0x10, side by
  side. That looks like a place to put replies together.

So the logger reads on/off flags from their data block. ISTA calls this one "closed loop enable" (LV_LSCL_1).

Confirmed on the car the same day (227aa15, 47 s warm, three full throttle blips, 11.6 rows a second): the flag was 0 in all
rows at full throttle, and also went to 0 in fuel cut. In 523 of 549 rows it agrees with whether the short term trim
is 0. The others are within a few rows of a change, because the flag is only read every fifth row, or are a trim passing
through 0. A longer full throttle pull has not been logged.

### Long term trims (2026-12-28)
Six logs from 6 to 88 deg C (KLOG_9 to KLOG_14, firmware 3fd9bae). `LTFTadd` was -0.116 ms in all 8,978 rows below
1,100 rpm, 0 in all 14,600 above 1,700 rpm, and stepped between the two around 1,100 to 1,700 rpm. So its place
in memory is right and live, and it is the idle trim only. At 2,195 rpm block 0x17 gave
-6.0% for it and 0xC926 held the same number, without block 0x17 being read in between. In the 227aa15 log `LTFTmul`
was -6.0% above idle and 0 at idle, the reverse of `LTFTadd`, and both stepped between in the same rows.

The ECU does learn the additive trim: -0.156 to -0.144 ms during the ISTA session of 2026-12-22, -0.116 from 2026-12-23
to KLOG_14, and -0.136 in the 227aa15 log.

### Next steps
1. Log a cold start with `InjTime`, `InjPre`, `RPM`, `MAP`, `AirMass`, `Cool`, `Battery` and `LAMBDA_V`. Start
   recording before cranking.
2. Log a warm full-throttle pull in 3rd gear with all knock values.
3. Compare speed with GPS.
4. The EDIABAS file lists a 62.5k baud session, but only for programming. Do not use
   it for logging until it is understood.
