# K-Line Logger (ESP32)

A standalone OBD-II data logger for cars that use the ISO 9141-2 K-line. It runs on a
JC2432W328C board ("Cheap Yellow Display": ESP32, 2.8" ST7789 touchscreen, microSD) and does
six things:

- polls engine parameters over the K-line
- reads an external wideband lambda sensor through the ADC
- on a BMW/MINI with the Siemens EMS2000 ECU, reads the engine's own data, such as air mass,
  injection time and knock
- shows live values on screen and logs them to CSV on the SD card
- reads and clears diagnostic trouble codes
- sends its log files to a phone over Wi-Fi

## Hardware

| Part | Notes |
| --- | --- |
| JC2432W328C | ESP32, 240x320 ST7789 display, CST820 touch, microSD slot, RGB LED |
| L9637D K-line transceiver | On UART1: RX on GPIO22, TX on GPIO21 |
| Wideband lambda controller (optional) | 0-5 V analog output to GPIO35 through a 1:2 resistor divider |
| microSD card | Holds the config file and the logs |

The full pin map is in [include/board.h](include/board.h).

> **Lambda input:** fit the divider (for example 10k from the sensor to GPIO35 and 10k from
> GPIO35 to GND). Without it, readings clip at about 3.1 V (about lambda 1.09), and more than
> about 3.6 V can damage the pin.

## Building and flashing

This is a [PlatformIO](https://platformio.org/) project. The `lovyan03/LovyanGFX` dependency
downloads automatically. The OBD9141 library is vendored in `lib/`.

```powershell
pio run -t upload
```

```powershell
pio device monitor
```

The version shown on the logger is the git commit it was built from, with `-dirty` added if there were
uncommitted changes. After the first USB flash, updates can also
[come from a phone](#updating-the-firmware-from-a-phone).

To flash ready-made files with esptool, write `bootloader.bin` at `0x1000`, `partitions.bin` at
`0x8000`, `boot_app0.bin` at `0xe000` and `firmware.bin` at `0x10000`. Always write all four.

The serial monitor runs at 115200 baud and reports the SD card state, the config,
K-line init and link status, and passes per second.

## Using it

1. Insert an SD card and connect to the car's OBD port with the ignition on.
2. The logger runs the 5-baud K-line init, which takes a few seconds, and retries until the ECU answers.
3. When the link is up, tap the button at the bottom of the screen to start logging. Tap it again to stop and close the file.

The screen shows the first 12 parameters in the order you chose them, link and SD status, the current
log file name, and the update rate in Hz.

### Modes

Tap **MENU** at the top right to switch between logging, BMW logging and code scanning, to choose
the logged parameters, or to open the Wi-Fi link to a phone. The unit starts in the
logging mode used last, normal or BMW, and remembers it without power. The other modes are never
started into. Switching to another mode stops and closes the current log.

### BMW logging mode

Works like normal logging, with its own parameter list, but reads the engine ECU over BMW's own
protocol on the same wiring. It takes about 10 seconds to connect: the ECU has to end its OBD session
first, and then the values are set up and checked. Nothing is stored in the ECU. Made for a 2006 R53.

The ECU waits about 36 ms before every reply, so the rate depends on the number of requests, not the
number of values. The logger uses the fastest way that works when it connects:

1. **A list:** the ECU sends all values together, so every value is new in every row. This gives 11 rows
   a second with 19 values from the ECU and 8.6 with 26, measured on a 2006 R53. The ECU forgets the list
   when you leave the mode or turn the ignition off. Both rates include one value, **ThrDeg**, that was
   read on its own in every fifth row. If a value does not fit in the list, the logger tries a second kind
   of list, which makes connecting a few seconds slower, and then shorter lists.
2. **Memory:** values that are close together in the ECU's memory are read together, at about 4 rows a
   second. **RPM**, **MAP**, **AirMass** and **InjTime** are new in every row. Knock and ignition values
   take turns, so each is new in about every fourth row. All others take a few seconds.
3. **Data blocks:** the ECU's normal way, at about 2.75 rows a second. The knock values of cylinders 2
   to 4, **KnkCorAv** and **Ign** are empty then.

The memory addresses fit one ECU software version, and some are looked up in the ECU itself. Before using
a value, the logger compares it with the same value in the ECU's data blocks, and reads the block instead
if they differ. **KnkLvl1**, **KnkEn1**, the knock values of cylinders 2 to 4, **KnkCorAv** and
**Ign** can't be checked this way. `BMWLIST.TXT` on the card shows how each value was last read.

- **InjTime** is the injection time in ms. Logs made with version b839103 or older can show 0 while
  cranking, because it was read from a copy that the ECU seems to update only once the engine runs.
- **InjPre** is what the ECU calls pre-injection time, in ms. It was 0 before a start and then stayed at
  about 12.3 with the engine warm. It may be the priming pulse at the start, but that is not confirmed.
- **AirMass** is the ECU's own calculation in kg/h; the engine has no air mass meter.
- **KnkCor1** to **KnkCor4** are the ignition correction for knock of each cylinder. Negative means timing
  was pulled. That is not proof of knock: the ECU also pulls timing when the throttle is opened fast
  (tip-in), about equally on all cylinders. **KnkCorAv** is the average of the four.
- **KnkLvl1** to **KnkLvl4** are the background noise level of each cylinder, not a count of knocks.
  **KnkEn1** to **KnkEn4** are the knock energy.
- The cylinder numbers assume that the ECU lists them in firing order: 1, 3, 4, 2.
- **Ign** is one ignition angle for all cylinders. It includes the average knock correction, so the angle
  without it is **Ign** minus **KnkCorAv**. **Ign1** to **Ign4** are the angle of each cylinder.
- **ClLoop** is 1 when the ECU's flag "closed loop enable" is set. It is read every fifth row, about twice a
  second, and takes one extra request (about 60 ms). In logs made with 9d534e9 up to 3fd9bae it can be stuck at 0
  or 1, so do not use it there.
- **LTFTadd** and **LTFTmul** are the long term trim that the ECU applies at that moment. It uses **LTFTadd** (ms) at
  idle and **LTFTmul** (%) above it, and the other one is 0, so log both. Each only moves slowly, as the ECU learns.
- **Speed** is in km/h. It fits the engine speed in gears 1 to 4 to within about 3%.
- **MAP** is in kPa, as in normal logging. **ThrDeg** is in degrees, not percent.

Some knock values had other names before. A saved list with the old names still works, and logs made then
have them as column names:

| Old name | New name |
| --- | --- |
| KnockCor | KnkCor1 |
| KnkCorC | KnkCor2 |
| KnkCorA | KnkCor3 |
| KnkCorB | KnkCor4 |
| KnkCorD | KnkCorAv |
| KnockLvl | KnkLvl1 |
| KnockEn | KnkEn1 |

### Choosing parameters on the device

Tap **MENU**, then **PARAMETERS**. Tap a name to turn it on or off, then **SAVE**. The change applies
right away and is saved to `KCONFIG.TXT`. **BACK** leaves without saving. Stop logging first: the
columns of an open log cannot change. If there is no card, the choice lasts until power-off.

The order in which you tap the names is the order on the logging screen and in the log. Each selected
name shows its number. The first 12 (green) are on the logging screen, left to right and then down: 1 is
top left, 2 is top right, 3 is below 1. The rest (blue) are only in the log. To choose a new order, tap
**CLEAR** and then the names. A name that is turned off and on again goes to the end.

In BMW logging mode this edits the BMW list, which has four pages: engine and air, fuel, ignition,
and knock. A third button at the bottom turns the page.

### Code scan mode

The codes are read as soon as you enter the mode. **READ** reads them again. Stored codes are
shown in red and pending codes (seen, but not confirmed yet) in yellow. If there are more than
8, tap the list for the next page. The state of the check-engine light is at the top.

**CLEAR** asks for confirmation first, because it also erases the freeze-frame data and the
emissions readiness monitors. Clear with the ignition on and the engine off. The codes are read
back afterwards, so what you see is what the ECU still holds.

"READ FAILED" means the ECU did not answer. It is never shown as "NO CODES".

### BMW test mode

Finds out what the engine ECU answers over BMW's own diagnostic protocol, and tests the fast way to
read it that BMW logging uses. It is for research and hidden from the menu: to use it, set
`SHOW_BMW_TEST` to true in [src/main.cpp](src/main.cpp) and build the firmware.

Do it parked. Turn the ignition on, then tap **MENU** and **BMW TEST**. The test starts by itself. It
waits about 6 seconds for the ECU to end its OBD session, asks for the ECU's identification and reads
each known data block. What comes next depends on the engine:

- **Engine off:** saves the ECU's tables of where its values are in memory, then sets up a temporary
  list as BMW logging does, with as many values as possible, checks them and measures the speed. It
  clears the list at the end. This takes about 25 seconds.
- **Engine running:** the screen says **CHANGE THE REVS**. Move them slowly between idle and 3,000 rpm
  until it is done, about 40 seconds. It compares places in the ECU's memory with the known values.

Nothing is written, cleared or programmed in the ECU. The raw messages are saved to `BMW_0.TXT`,
`BMW_1.TXT` and so on. **RUN AGAIN** makes another file.

"NO ANSWER" means the ECU did not reply. Check that the ignition is on.

### Sending logs to a phone

The logger makes its own Wi-Fi network, so this works anywhere, without an app or internet. It
does not need the car either, only power for the board.

1. Stop logging, then tap **MENU** and **WIFI LINK**.
2. Scan the code on the screen with the phone's camera to join the logger's Wi-Fi. The name and
   password are also shown, to type in by hand.
3. The screen then shows a second code. Scan it to open the page, or type the address shown.
4. Tap a file to download it, or **Download all** to get every file in one ZIP. The newest log is
   at the top.
5. Tap **DONE**. This turns Wi-Fi off, goes back to the mode you were in and reconnects to the car.

The phone may say that this network has no internet. Stay connected until the files are saved.
"NOT SENT" on the logger means that a download was cut short: delete that file and download it again.

The page lists the `.CSV` and `.TXT` files in the top folder of the card.

To delete logs, tap **Delete logs** below the list, tap the ones to delete, then **Delete** and
**Delete** again to confirm. This cannot be undone. Only files that the logger numbered itself can be
deleted: `KLOG_0.CSV`, `BMW_0.TXT` and so on. The logger refuses to delete `KCONFIG.TXT`, `PIDS.TXT`,
`BMWLIST.TXT` or any other file. A new log gets the number after the highest one on the card, so
numbers can be used again after the newest log is deleted.

Each unit makes up its own password once and keeps it, so a phone only has to join the first time.
The K-line is paused in this mode, and Wi-Fi is off in all others.

### Updating the firmware from a phone

Needs only a `firmware.bin` built from this version or later. No card or car is needed.

1. Save the file on the phone. On an iPhone, put it in Files.
2. Open the page as for sending logs, up to step 3. Use the phone's normal browser.
3. Tap **Update firmware** and pick the file. The logger shows the progress.
4. The logger then shows the new and the current version. Tap **INSTALL**. It restarts.
5. Keep the power on for the 10 seconds that it says "CHECKING UPDATE". "UPDATED" means it is done.

Settings, the Wi-Fi password and the files on the card are kept.

The flash has two firmware slots, and an update goes into the one not in use. If the upload is cut
short or the file is wrong or damaged, the logger says "NOT UPDATED" and keeps what it has. If the
new version crashes, loses power or cannot start Wi-Fi during the check, the next restart goes back
to the old version and says "UPDATE FAILED".

A USB flash is still needed to change the partition table, to go back to a version from before this
feature, or if a new version passes the check but its update page does not work.

### Status LED

| Colour | Meaning |
| --- | --- |
| Red | No K-line link |
| Yellow | K-line is up, but there is no SD card or the last write failed |
| Amber | Ready: K-line and SD card are up, logging not started |
| Green | Logging |
| Blue | Code scan or BMW test mode, and the ECU is answering |
| Cyan | Wi-Fi link mode |

## Configuration

### SD card: `KCONFIG.TXT`

On first boot with a card inserted, the logger writes `KCONFIG.TXT` to the card. The file lists
every available parameter in its comments. List the parameters to log under `[LOG]`, one per
line:

```
[LOG]
RPM
Timing
Throttle
MAP
LAMBDA_V
LAMBDA
AFR
Load
STFT1
LTFT1
Speed
Cool
```

Available parameters:

- **K-line:** `FuelSys`, `Load`, `Cool`, `STFT1`, `LTFT1`, `STFT2`, `LTFT2`, `MAP`, `RPM`, `Speed`,
  `Timing`, `IAT`, `MAF`, `Throttle`
- **BMW logging:** under `[BMW]` instead of `[LOG]`, with its own names, listed in
  [include/bmw_params.h](include/bmw_params.h). Without a `[BMW]` section the built-in list is used.
- **Analog (GPIO35):** `LAMBDA_V` (sensor volts), `LAMBDA`, `AFR`

`FuelSys` is the fuel system status, logged as a code: 1 = open loop (warming up), 2 = closed loop,
4 = open loop (load or fuel cut), 8 = open loop (fault), 16 = closed loop (O2 sensor fault). Fuel
trims are only meaningful in closed loop.

The logger only changes an existing `KCONFIG.TXT` when you save parameters on the device, and then
only the entries of the list you edited. To get the default list back, delete the
file and reboot. With no card, the logger uses the built-in defaults.

### Supported PIDs: `PIDS.TXT`

The first time it connects after a boot, the logger asks the ECU which standard PIDs it supports.
It prints the list to the serial monitor and saves it to `PIDS.TXT` on the card, replacing the
previous one. The report also warns about parameters in your log list that the ECU does not
support. They are still polled, but each failed read slows the pass, so remove them.

### Firmware settings

Everything else you are likely to change is in the **USER SETTINGS** block at the top of
[src/main.cpp](src/main.cpp):

- **Polling:** `FAST_PARAM_NAMES` are read every pass (default RPM, Timing, Throttle, MAP, MAF).
  Other K-line parameters are read once every `SLOW_POLL_DIVIDER` passes, spread out so every
  pass takes about the same time. Analog inputs are read every pass.
- **K-line timing:** the gap between request bytes starts at 0 ms. If the ECU never answers,
  the logger falls back to the 5 ms the spec calls for until the next reboot.
- **Lambda:** the divider ratio, the voltage-to-lambda calibration table for your wideband
  controller, and the stoichiometric AFR (14.70 for gasoline).
- **Screen:** decimal places shown, how long the name is shown at power-on, backlight and LED
  brightness.
- **Wi-Fi:** the name of the logger's network.
- **SD:** flush interval (the most data lost on a power cut), file name prefix, and SPI speed.

To add a new Mode 01 PID, add a row to `PID_CATALOG` in [include/pids.h](include/pids.h) and
its formula to `scalePid()`.

## Log format

Each logging session creates a new file, `KLOG_0.CSV`, `KLOG_1.CSV` and so on. The first
column is `millis` (milliseconds since boot, since the board has no real-time clock). After
that comes one column per configured parameter. An example with made-up values:

```
millis,RPM,Timing,Throttle,MAP,LAMBDA_V,LAMBDA,AFR,Load,STFT1,LTFT1,Speed,Cool
48211,812.5,9.0,14.1,34.0,2.465,1.006,14.79,21.6,-1.6,2.3,0.0,88.0
```

- K-line values are logged to tenths, except MAF (hundredths) and FuelSys (a whole number).
  Lambda volts and lambda are logged to 3 decimal places, and AFR to 2.
- If the card is slow to save, rows wait in memory (8 KB, about 4 s or more), so reading the ECU goes on. If
  the card takes longer than that, whole rows are left out. They show as a jump in `millis`.
- A slow parameter repeats its last reading on passes where it was not read
  (`SLOW_PARAM_REPEAT_LAST`). A failed read leaves its cell empty.

## How it works

- **Core 0** runs the logger task (K-line polling), a task that saves its rows to the SD card, and an SD
  monitor task that detects card removal and insertion. A fourth task turns Wi-Fi and the web server on and off.
- **Core 1** runs the Arduino loop: display, touch and the status LED.
- The two sides share only a small snapshot behind a spinlock, plus the mode and the
  requests made with the touch buttons.

K-line communication uses Ivor Wanders'
[OBD9141](https://github.com/iwanders/OBD9141) library, modified to set the
inter-byte gap at runtime.

## Notes

[NOTES_bmw_kline.md](NOTES_bmw_kline.md) covers polling-rate analysis and plans for reading
manufacturer-specific (BMW/Mini KWP2000) data beyond standard Mode 01 PIDs.
