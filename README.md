# EGFC Lander Firmware

Firmware for the eelgrass flux chamber lander controller. The firmware controls an SRS RGA, a turbopump, a SCALUP sonde, a PWM/RPM pump, and two H-bridge-driven valves. It logs RGA, SCALUP, valve, and pump records to the built-in SD card and can communicate with the surface over USB serial or Ethernet/UDP.

## Project Layout

- `src/main.cpp`: main setup, loop, surface command handling, run/stop sequencing, SD logging, status messages, and experiment coordination.
- `src/Config.h`: user-tunable hardware pins, serial settings, timing values, thresholds, and network settings.
- `src/RuntimeConfig.cpp` and `src/RuntimeConfig.h`: runtime config storage, command allowlist, parsing, and response formatting.
- `src/ConfigStore.cpp` and `src/ConfigStore.h`: EEPROM persistence for runtime config.
- `src/RGA.cpp` and `src/RGA.h`: RGA serial module with status, noise-floor, and mass-scan helpers.
- `src/SCALUP.cpp` and `src/SCALUP.h`: SCALUP sonde serial parser with the most recent parsed reading.
- `src/PwmRpm.cpp` and `src/PwmRpm.h`: PWM output and RPM pulse-count readback helper.
- `src/Turbo.cpp` and `src/Turbo.h`: turbopump USB host module with start/stop/speed/status helpers.
- `src/Valve.cpp` and `src/Valve.h`: timed dual-valve H-bridge module with chamber/flush methods, commanded-position state, and shared `SLP` control.
- `platformio.ini`: Teensy 4.1 PlatformIO build configuration.

## Hardware and Defaults

- Board: Teensy 4.1
- Main firmware configuration is in `src/Config.h`
- Loop-rate logging is disabled by default with `ENABLE_LOOP_RATE_LOG = 0`; set it to `1` to print loop frequency once per second.
- Full-system autostart is disabled by default with `AUTOSTART_ON_BOOT = false`; it starts the normal `RUN` sequence immediately after boot setup completes.
- RGA serial: `Serial4` at `28800`, `SERIAL_8N1`
- SCALUP serial: `Serial3` at `28800`, `SERIAL_8N1`
- Turbopump serial: USB host serial
- SD card: `BUILTIN_SDCARD`
- Default turbopump speed: `1200 Hz`
- Pump PWM output: pin `7`, default duty `100%`, startup disabled with `PUMP_ON_AT_STARTUP = false`, default PWM frequency `20000 Hz`, 8-bit resolution
- Pump RPM readback: pin `8`, `INPUT_PULLUP`, rising-edge interrupt, 1 pulse/rev, 1 second RPM calculation interval
- Pump RPM is included in the detailed `!:` status row.
- RGA noise floor: `2`
- RGA masses: `2, 15, 16, 18, 28, 30, 32, 33, 34, 40, 44`
- RGA electron multiplier command bias: `1400 V` (`HV1400`); off command uses `HV0`
- RGA electron multiplier (CEM) on RGA start: disabled by default with `RGA_ELECTRON_MULTIPLIER_ON_AT_STARTUP = false`; override at runtime with `CFG,USE_ELECTRON_MULTIPLIER=<true|false>`
- RGA electron multiplier bias: `RGA_ELECTRON_MULTIPLIER_BIAS_V = 1400` (V); override at runtime with `CFG,RGA_ELECTRON_MULTIPLIER_BIAS_V=<10-2490>`
- RGA electron multiplier total pressure limit: `RGA_ELECTRON_MULTIPLIER_MAX_TP_TORR = 5.0e-5` (Torr); total pressure, computed from `TP?` ion current divided by the head's `ST?` sensitivity, must be below this before enabling the multiplier. Set to `0.0` to disable the check
- RGA filament-off dwell before turbopump shutdown defaults to `60000 ms` with `RGA_FILAMENT_OFF_BEFORE_TURBO_STOP_MS`.
- RGA-ready dwell before acquisition defaults to `15 minutes` and is controlled by `RGA_READY_BEFORE_ACQUISITION_MIN`.
- Turbo-ready dwell before RGA startup defaults to `15 minutes` and is controlled by `TURBO_READY_BEFORE_RGA_MIN`.
- Ethernet is enabled in the default PlatformIO build. The `teensy41_ethernet` environment uses UDP while keeping USB serial commands enabled.
- Valve pins are chamber A `2`, chamber B `3`, shared `SLP` `4`, flush A `5`, and flush B `6`.
- Startup valve preflush is disabled by default with `PREFLUSH_ON_STARTUP = false`.
- Valve timing: move time `10000 ms`, preflush interval `20000 ms`, chamber toggle interval `15 minutes`, minimum experiment interval before oxygen checks `180 minutes`, maximum experiment interval `180 minutes`, total flush time `60 minutes`, flush chamber toggle interval `30 minutes`.
- Oxygen flush limits use the latest SCALUP dissolved oxygen reading: minimum `2.0 mg/L`, maximum `12.0 mg/L`.
- SCALUP raw serial echo may be enabled for debugging.

## Build and Upload

Install PlatformIO, then run from the repository root:

```sh
pio run
pio run -t upload
pio device monitor
```

or use the PlatformIO VSCode extension

The default environment is `teensy41_ethernet`, which enables communication with the surface via Ethernet. To build without Ethernet, use `pio run -e teensy41`.

## Commands

Commands are short ASCII strings with no spaces and are terminated with carriage return (`\r`) or newline (`\n`). In Ethernet builds, commands are accepted from either USB serial or one UDP datagram per command.

| Command | Action |
| --- | --- |
| `?` | Query current readable status. |
| `TSTAT` | Query detailed turbopump status. |
| `CFG?` | Print all runtime settings. |
| `CFG,<KEY>?` | Print one runtime setting. |
| `CFG,<KEY>=<VALUE>` | Override an allowed runtime setting for the current power cycle. Rejected while acquiring, acquisition-starting, or busy. |
| `CFGS` | Save current runtime settings to Teensy EEPROM. Rejected while acquiring, acquisition-starting, or busy. |
| `CFGL` | Load runtime settings from Teensy EEPROM. Rejected while acquiring, acquisition-starting, or busy. |
| `CFGD` | Clear saved EEPROM settings and restore `Config.h` defaults. Rejected while acquiring, acquisition-starting, or busy. |
| `SDLS` | List files on the SD card as `SDLS,<name>,<bytes>`. Rejected while acquiring, acquisition-starting, or busy. |
| `SDERA` | Delete all `gems_*.txt` files except the active data file; replies `SDERA,<count>`. Rejected while acquiring, acquisition-starting, or busy. |
| `SDFMT,YES` | Format the SD card, start a new data file, and log a `!:<time>,SDFMT` row. The `YES` token is required. Rejected while acquiring, acquisition-starting, or busy. |
| `TP` | Query raw RGA total pressure integer from `TP?`. Rejected while RGA mass acquisition is active. |
| `ST` | Query RGA stored total-pressure sensitivity factor in `mA/Torr`. Rejected while RGA mass acquisition is active. |
| `SP` | Query RGA stored partial-pressure sensitivity factor in `mA/Torr`. Rejected while RGA mass acquisition is active. |
| `RERR` | Query the RGA STATUS error byte with `ER?`. Rejected while RGA mass acquisition is active. |
| `RCLR` | Clear/update RGA error bytes by querying `EC?`, `ED?`, `EF?`, `EM?`, `EP?`, and `EQ?`, then report `ER?`. Rejected while acquiring. |
| `EMON` | Turn on the RGA electron multiplier using the configured bias voltage. Requires filament on and CDEM option present. Rejected while acquiring. |
| `EMOFF` | Turn off the RGA electron multiplier. Rejected while acquiring. |
| `PSTAT` | Query pump PWM/RPM status. |
| `VSTAT` | Query current valve positions, valve motion state, and pump PWM/RPM status. |
| `PON` | Turn pump PWM output on at the configured/current duty setting. Rejected while acquiring. |
| `POFF` | Turn pump PWM output off. Rejected while acquiring. |
| `FON` | Start manual chamber flushing: set flush valve to `Fl`, start on `C1`, then alternate `C1`/`C2` every `FLUSH_CHAMBER_TOGGLE_INTERVAL_MIN` (`0` disables switching). Rejected while acquiring or while the valves are moving. Accepted during turbopump and RGA startup. |
| `FOFF` | Stop manual chamber flushing or startup valve exercise and set flush valve to `Re`. |
| `VC1` | Manually move the chamber valve to `C1`. Also written to the SD data file as a `V:` row, same as automatic valve changes. Rejected while acquiring, while `FON` flushing is active, or while the valves are moving. Accepted during turbopump and RGA startup, and cancels the startup preflush routine. |
| `VC2` | Manually move the chamber valve to `C2`. Also written to the SD data file as a `V:` row, same as automatic valve changes. Rejected while acquiring, while `FON` flushing is active, or while the valves are moving. Accepted during turbopump and RGA startup, and cancels the startup preflush routine. |
| `VFL` | Manually move the flush valve to `Fl`. Also written to the SD data file as a `V:` row, same as automatic valve changes. Rejected while acquiring, while `FON` flushing is active, or while the valves are moving. Accepted during turbopump and RGA startup, and cancels the startup preflush routine. |
| `VRE` | Manually move the flush valve to `Re`. Also written to the SD data file as a `V:` row, same as automatic valve changes. Rejected while acquiring, while `FON` flushing is active, or while the valves are moving. Accepted during turbopump and RGA startup, and cancels the startup preflush routine. |
| `OFF` | Safe stop all: stop acquisition, verify RGA filament is off, then stop turbo. |
| `TON` | Start turbopump only. |
| `TOFF` | Stop acquisition, then stop turbo only if RGA is off. Cancels an in-progress `TON`/`RUN`/`RDY` startup (that command gets `ERR,<cmd>,Cancelled`). |
| `RON` | Start RGA only if the turbopump is ready. Rejected with `ERR,RON,Shutting down` while a `TOFF`/`OFF` shutdown is in progress. |
| `ROFF` | Stop acquisition and turn off the RGA filament, leaving turbo running if ready. Rejected with `ERR,ROFF,Shutting down` while a `TOFF`/`OFF` shutdown is in progress (the shutdown turns the filament off itself). |
| `AON` | Start acquisition immediately if RGA is ready. |
| `AOFF` | Stop acquisition and leave RGA ready. |
| `RUN` | Full start: turbopump, ready dwell, RGA, then acquisition. |
| `RDY` | Full start to RGA ready, without acquisition. |
| `DG[n]` | RGA ionizer degas for `n` minutes (`1`-`20`); bare `DG` uses the default `3`. Allowed only from `Turbo ready` or `RGA ready` with the turbopump ready. Rejected with `ERR,DG,RGA acquiring` while acquiring or acquisition-starting (send `AOFF` first). Returns `ACK,DG`, then `DONE,DG` on completion, or `ERR,DG,STATUS=<n>` if the RGA reports a nonzero STATUS byte. Afterwards the state returns to `Turbo ready`, or `RGA ready` after a full RGA restart (`CL`/`CA`, plus CDEM if `USE_ELECTRON_MULTIPLIER`). `DG0` aborts a running degas and returns `OK,DG`. `OFF`, `TOFF`, and `ROFF` abort it with `ERR,DG,Cancelled`. A lost turbopump or a timeout (`n` minutes plus `RGA_DEGAS_TIMEOUT_MARGIN_MS`) aborts it and enters `Error`. |
| `SPD####` | Set turbopump target speed in Hz, for example `SPD1200`. |
| `PMP#` | Set pump PWM duty cycle percent from `0` to `100`, for example `PMP50` or `PMP12.5`. Rejected while acquiring. |
| `TIME<unix>` | Set RTC/system time from Unix time. |
| `CLR` | Clear error state. |

Legacy aliases are still accepted:

| Alias | Command |
| --- | --- |
| `!Z10` | `TON` |
| `!Z11` | `RUN` |
| `!Z12` | `RON` |
| `!Z20`, `!Z21`, `!Z22` | `OFF` |
| `!ZFS` | `ROFF` |
| `!RS####` | `SPD####` |
| `T<unix>` | `TIME<unix>` |

Status responses use:

```text
S,<state>,SPD=<target>,TURBO=<ready|not ready>,RGA=<on|off|degas>
CFG,<KEY>=<VALUE>
TS,ERR=<error>,SPD=<actual>,PWR=<watts>,V=<volts>,ETEMP=<degC>,BTEMP=<degC>,MTEMP=<degC>,RGA=<filament>,TP=<raw_total_pressure_current|NA>
TP,<raw_total_pressure_current>
ST,<total_pressure_sensitivity_mA_per_Torr>
SP,<partial_pressure_sensitivity_mA_per_Torr>
RE,STATUS=<status_byte>
PS,STATE=<on|off>,PWM=<duty_percent>,RPM=<rpm>
VS,CHAMBER=<C1|C2|Unknown>,FLUSH=<Re|Fl|Unknown>,VALVES=<idle|moving>,PUMP=<on|off>,PWM=<duty_percent>,RPM=<rpm>
```

Immediate commands return `OK,<command>` when complete. Transition commands return `ACK,<command>` when accepted and `DONE,<command>` when the target state is reached. Errors use `ERR,<command>,<message>`.

Transition commands are `TON`, `RUN`, `RDY`, `DG`, and `OFF`. `OFF` can interrupt another active transition. Other transition commands return `ERR,<command>,Busy` while a transition is active.

Readable states are `Off`, `Turbo starting`, `Turbo ready`, `RGA starting`, `RGA ready`, `Acquisition starting`, `Acquiring`, `Stopping`, `Degassing`, and `Error`.

On boot, valid saved EEPROM settings override the compiled `src/Config.h` defaults. Serial `CFG` writes change the current RAM settings only until `CFGS` is sent. Command-settable keys are:

```text
AUTOSTART_ON_BOOT
PREFLUSH_ON_STARTUP
USE_ELECTRON_MULTIPLIER
RGA_ELECTRON_MULTIPLIER_BIAS_V
RGA_MASSES
RGA_FILAMENT_OFF_BEFORE_TURBO_STOP_MS
RGA_READY_BEFORE_ACQUISITION_MIN
TURBO_READY_BEFORE_RGA_MIN
CHAMBER_VALVE_TOGGLE_INTERVAL_MIN
FLUSH_INTERVAL_MIN
FLUSH_CHAMBER_TOGGLE_INTERVAL_MIN
MIN_EXPERIMENT_INTERVAL_MIN
MAX_EXPERIMENT_INTERVAL_MIN
OXYGEN_MIN_MG_L
OXYGEN_MAX_MG_L
```

The chamber toggle, flush, and experiment interval settings are specified in minutes.

`PUMP_ON_AT_STARTUP` can be queried with `CFG,PUMP_ON_AT_STARTUP?`, but is read-only over serial because pump startup still uses the compiled boot setting.

Data rows use:

```text
R:<timestamp>,<mass>,<current>
```

## Retrieving data (MTP)

The build uses `USB_MTPDISK_SERIAL`: the USB port exposes the serial command port plus an MTP device showing the SD card as "EGFC SD".

- MTP is served **only while idle**. When acquisition starts, the storage disappears from the host; after `SP` completes it reappears (the host re-lists files).
- macOS has no native MTP; use OpenMTP or Android File Transfer. Windows Explorer works directly.
- The active data file stays open and is flushed every 10 s, so a copy is at most about 10 s stale. Do not delete the newest `gems_*.txt` over MTP.
- A new data file triggers a host refresh. MTP stalls briefly during blocking RGA calls.

## Serial Data Output

The USB serial port carries human-readable boot/debug messages plus these machine-readable records:

| Prefix | Format | Meaning |
| --- | --- | --- |
| `S,` | `S,<state>,SPD=<target>,TURBO=<ready/not ready>,RGA=<on/off/degas>` | Current readable status response. |
| `CFG,` | `CFG,<KEY>=<VALUE>` | Runtime config response. |
| `TS,` | `TS,ERR=<error>,SPD=<actual>,PWR=<watts>,V=<volts>,ETEMP=<degC>,BTEMP=<degC>,MTEMP=<degC>,RGA=<filament>,TP=<raw_total_pressure_current/NA>` | Detailed turbopump/RGA status response. |
| `TP,` | `TP,<raw_total_pressure_current>` | Raw 4-byte signed integer from the RGA `TP?` command. Multiply by `1e-16` for amps. |
| `ST,` | `ST,<total_pressure_sensitivity_mA_per_Torr>` | RGA stored total-pressure sensitivity factor response from the RGA `ST?` command. |
| `SP,` | `SP,<partial_pressure_sensitivity_mA_per_Torr>` | RGA stored partial-pressure sensitivity factor response from the RGA `SP?` command. |
| `RE,` | `RE,STATUS=<status_byte>` | RGA error status response. |
| `PS,` | `PS,STATE=<on/off>,PWM=<duty_percent>,RPM=<rpm>` | Pump status response. |
| `VS,` | `VS,CHAMBER=<C1/C2/Unknown>,FLUSH=<Re/Fl/Unknown>,VALVES=<idle/moving>,PUMP=<on/off>,PWM=<duty_percent>,RPM=<rpm>` | Valve and pump status response. |
| `V:` | `V:<timestamp>,<C1/C2>,<Re/Fl>` | Valve position after a change. Also written to the SD data file. |
| `P:` | `P:<rtc_timestamp>,<scalup_timestamp>,<temp_degC>,<sal_PSU>,<pressure_mbar>,<oxygen_mg_L>,<pH>` | SCALUP sonde reading. Also written to the SD data file. |
| `OK,` | `OK,<command>` | Immediate command completed. |
| `ACK,` | `ACK,<command>` | Transition command accepted. |
| `DONE,` | `DONE,<command>` | Transition command reached its target state. |
| `ERR,` | `ERR,<command>,<message>` | Command rejected. |
| `!:` | `!:<timestamp>,<payload>` | Status event or detailed status report. For payload `3`, the row is `!:<timestamp>,<turbo_error>,<turbo_speed_Hz>,<turbo_power_W>,<turbo_voltage>,<turbo_electronics_temp_C>,<turbo_bottom_temp_C>,<turbo_motor_temp_C>,<rga_filament>,<raw_total_pressure_current/NA>,<pump_rpm>`. Also written to the SD data file. |
| `R:` | `R:<timestamp>,<mass>,<current>` | One RGA mass reading. Also written to the SD data file. |

Timestamps are ISO-8601-style UTC strings from the Teensy RTC, for example:

```text
R:2026-06-02T14:30:00Z,28,12345
```

Simple status events use a numeric payload, for example:

```text
!:2026-06-02T14:30:00Z,5
```

Payload `13` marks the start of an RGA degas and `14` marks its completion.

Detailed status rows are sent when `StatusMsg(3)` runs. The payload includes turbopump error code, actual speed, drive power, drive voltage, electronics temperature, pump-bottom temperature, motor temperature, RGA filament status, raw RGA total pressure current, and pump RPM. Multiply the raw total pressure value by `1e-16` for amps. While degassing, the RGA is not queried and the filament and total pressure fields in the `!:` and `TS,` rows read `NA`.

## Running the System

1. Connect cables
  * 15-pin surface power and data
  * 8-pin SCALUP sonde (connector "A")
  * 8-pin pump/valve (connector "P")
  * 6-pin USB (optional, currently some connection issues)
2. Power the system and open the serial monitor at `9600`.
3. Confirm boot output shows RTC, RGA initialization, SD initialization, and `Surface ready`.
4. If needed, set time with `TIME<unix>` (`T<unix>` is still accepted).
5. Start the full measurement sequence with `RUN` (`!Z11` is still accepted), or set `AUTOSTART_ON_BOOT = true` to start automatically after boot setup.
6. The firmware sets turbopump speed, starts the turbopump, checks for readiness, waits `TURBO_READY_BEFORE_RGA_MIN`, turns on the RGA filament, waits `RGA_READY_BEFORE_ACQUISITION_MIN`, then begins mass scans. These dwells apply to `RUN`, including boot autostart.
7. If `PREFLUSH_ON_STARTUP` and `PUMP_ON_AT_STARTUP` are both true, preflush alternates staggered chamber and flush valve changes before acquisition starts. Preflush is off by default, and a manual valve command (`VC1`, `VC2`, `VFL`, `VRE`) or `FON` cancels it.
8. During acquisition, the valve experiment starts with flush recirculating and chamber A selected, toggles the chamber valve on the configured interval, then flushes for `FLUSH_INTERVAL_MIN`, alternating chambers every `FLUSH_CHAMBER_TOGGLE_INTERVAL_MIN`, before starting the next experiment.
9. RGA, SCALUP, valve, and pump rows are printed, written to SD, and sent over UDP if Ethernet is enabled.
10. Stop with `OFF` (`!Z20`, `!Z21`, and `!Z22` are still accepted). This stops acquisition, verifies the RGA filament is off, waits `RGA_FILAMENT_OFF_BEFORE_TURBO_STOP_MS`, then stops the turbopump.

## Notes

- If time permits, start the turbo manually with `TON` and allow to run as long as possible (~1h) before starting the RGA (`RON`) and aquisition (`AON`). This is better for the RGA and aquisition stability.
- RGA mass acquisition is non-blocking during `Acquiring`, but several startup, shutdown, RGA setup, and turbopump operations are still blocking.
- Before enabling the electron multiplier, the firmware checks that acquisition is not active, the filament is on, the CDEM option query `MO?` returns `1`, and, if configured, total pressure (computed from `TP?` ion current divided by `ST?` sensitivity) is below `RGA_ELECTRON_MULTIPLIER_MAX_TP_TORR`. If `ST?` fails or returns a non-positive value, `EMON` is refused rather than skipping the check. Operationally, also verify chamber pressure is safely in the multiplier range, the configured HV/gain calibration is appropriate, and the RGA has no active error status.
- Degas (`DG`) shortens filament life, so prefer a bakeout when possible. Any byte sent to the RGA aborts a degas, so while degassing, `TP`, `ST`, `SP`, `RERR`, `RCLR`, `EMON`, `EMOFF`, `RON`, `AON`, `CFGS`, `CFGL`, and `CFGD` are rejected with `ERR,<command>,RGA degassing`, and `?`, `TSTAT`, and `!:` rows don't query the RGA. Degas turns the CDEM off and leaves it off. The CDEM is turned back on only when degas started from `RGA ready` and `USE_ELECTRON_MULTIPLIER` is true.
- If `USE_ELECTRON_MULTIPLIER` is true (default from `RGA_ELECTRON_MULTIPLIER_ON_AT_STARTUP`), each RGA start fails unless the electron multiplier turns on successfully.
- The active SD file is named `gems_YYYY-MM-DD-HH-MM.txt`.
- Data files rotate every 4th hour when the minute equals `10`.
- Pump RPM accuracy depends on the pump tach signal, pullup/level shifting, interrupt edge, and `pulsesPerRevolution` setting in `PwmRpm::Config`.
