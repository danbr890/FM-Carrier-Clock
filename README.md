# FM carrier clock

Keeps time by counting the carrier cycles of an FM broadcast station, received
with an RTL-SDR dongle and GNU Radio. It also compares that clock with NTP time
to estimate how far the station is off its assigned frequency.

![gui.png](gui.png)

## Files

| File | Purpose |
|---|---|
| `fm_clock.py` | Command-line program, with optional dashboard (`--gui`) |
| `fm_clock.grc` | GNU Radio Companion flowgraph with the same code and dashboard |

The flowgraph carries its own copy of the code. A change to one file does not
change the other.

## Requirements

- RTL-SDR with an R820T, R820T2 or R860 tuner (or RTL-SDR Blog V4), 28.8 MHz crystal
- FM antenna
- GNU Radio 3.10, gr-osmosdr, pyqtgraph

```
sudo apt install gnuradio gr-osmosdr python3-pyqtgraph
```

## Quick start

```
python3 fm_clock.py -f 100.1 --gui --log clock.csv
gnuradio-companion fm_clock.grc
```

Replace 100.1 with your station's frequency in MHz. In the flowgraph, set
`freq_mhz`, `rf_gain`, `station_offset_hz` and `ntp_server`. It logs to
`fm_clock_log.csv`. Each run overwrites the log, so rename logs you want to keep.

Pick a strong, full-power station. Low-power translators are allowed a much
larger frequency error.

## How it works

`carrier cycles / station frequency = elapsed time`

The dongle's crystal drives both its tuner and its sampler, so the crystal's
error cancels. The program reproduces the driver's tuner rounding, which differs
between librtlsdr versions. It detects the version with `pkg-config` or `dpkg`;
use `--driver legacy` (2.0.1 and earlier) or `--driver rounded` (2.0.2 and
later) if detection fails.

If the signal becomes unusable, the clock coasts at its average rate
("holdover"). The starting time of day comes from the computer.

## NTP estimate and NTP cross-check

They compare different pairs of clocks.

| Readout | Compares | Tells you |
|---|---|---|
| NTP estimate | carrier clock vs. NTP-referenced time | how far off the **station** is |
| NTP cross-check | computer clock vs. the NTP server | how far off your **computer** is |

**NTP estimate** is fitted from one timing point per second. Its time reference
depends on the label in brackets:

| Label | Reference |
|---|---|
| `computer clock (NTP synced: yes)` | The computer clock, which the operating system steers with NTP |
| `computer clock corrected by <server>` | The computer clock, corrected using this program's own NTP queries |
| `computer clock (NTP synced: no)` or `unknown` | The computer clock, **uncorrected**: not yet enough queries |

**NTP cross-check** uses only this program's own queries (every 32 s by
default), so it needs at least 8 usable ones spanning 10 minutes. A positive
value means the computer runs fast. Slow round trips are discarded. Over the
internet it is noisy, especially early on.

- Computer synced: the cross-check is information only. It should read near
  zero, within its error bounds. A persistent larger value means the computer
  clock or the network path deserves a look.
- Computer not synced: the cross-check is subtracted from the estimate.

The line can instead show a poll count, `disabled`, or the latest network error.

## Reading ppm

ppm is a rate: 1 ppm is 1 microsecond gained or lost per second.

`time gained (s) = ppm x 1e-6 x elapsed (s)`

1 ppm is 86.4 ms per day, or about 100 Hz of carrier error at 100 MHz. A positive
value means the carrier clock runs fast.

## Calibrating to a station

1. Run for an hour or more.
2. Read `station offset` from the dashboard or console.
3. Restart with `--station-offset-hz <value>` (or set `station_offset_hz`).

The dashboard's station offset is the total from the assigned frequency,
including any value you already entered.

You can also analyze a log. This uses the computer clock only, so the computer
must be NTP synced, and it does not detect lost samples:

```
python3 fm_clock.py -f 100.1 --fit clock.csv
```

The `--fit` result is the error **remaining** in that run. Make the log with a
zero station offset, or add the result to the offset you used.

## Command-line options

| Option | Default | Meaning |
|---|---|---|
| `-f`, `--freq` | required | Assigned station frequency, MHz |
| `--gain` | 30 | Tuner gain, dB |
| `--device` | 0 | RTL-SDR device index |
| `--driver` | auto | `legacy` or `rounded` tuner math |
| `--station-offset-hz` | 0 | Known station error, Hz |
| `--gui` | off | Show the dashboard |
| `--log FILE` | none | CSV log, one row per second |
| `--pps-file FILE` | none | 1 PPS stream as float32 at 240 kS/s (large file) |
| `--duration S` | 0 | Stop after S seconds; 0 runs until Ctrl-C |
| `--quiet` | off | No per-second console line |
| `--ntp-server HOST` | pool.ntp.org | `""` disables queries |
| `--ntp-interval S` | 32 | Seconds between queries, minimum 16 |
| `--iq-file FILE` | none | Replay complex64 IQ at 1.2 MS/s |
| `--realtime` | off | Pace a replay at recorded speed |
| `--fit CSV` | none | Analyze a log instead of receiving |

A replay assumes the file was recorded 300 kHz below the station. NTP comparison
is off for unpaced replay.

## Dashboard

| Item | Meaning |
|---|---|
| LOCK / HOLDOVER | Signal usable, or clock coasting |
| Carrier vs NTP | NTP estimate with error bounds; appears after about a minute |
| Carrier clock minus computer clock | Time difference in ms; its slope is the rate |
| Carrier to noise ratio | Signal quality; below 20 dB raises an alert |
| Carrier offset seen by dongle | Raw offset, including the dongle's own error |
| Peak deviation | 100 % modulation is 75 kHz |
| Pilot deviation | Stereo pilot; normally 6 to 7.5 kHz |
| Channel spectrum, multiplex | Received channel and demodulated audio band |
| dongle ppm | Dongle crystal error relative to the carrier clock |

FCC-limit alerts are hints from an uncalibrated receiver, not compliance
measurements. Full-power FM carriers must be within 2000 Hz of the assigned
frequency (47 CFR 73.1545).

## Log columns

`host_unix` (when the row was written), `host_elapsed` and `carrier_elapsed`
(seconds), `locked`, `ppm`, `unc`, `station_hz`, `power_db`, `cnr_db`,
`offset_hz`, `peak_khz`, `pilot_khz`, `dongle_ppm`, `steps`.

## Troubleshooting

- **`O` printed repeatedly:** samples are arriving faster than they are
  processed, and some are being lost. If it follows a Python error, a block has
  stopped: restart the program. Otherwise close other heavy programs.
- **"time step(s): samples lost":** the fit restarted after a jump. The clock has
  lost that time and is not corrected for it.
- **NTP error text:** check the network and that UDP port 123 is allowed.

## Limitations

- The 1 PPS output is a software stream delayed by buffering, not a hardware signal.
- Lost samples shorter than about 50 ms can go undetected.
- The error bounds include a 1 ms allowance for timing drift. They are estimates,
  not guarantees.
- Testing used simulated signals and a local stand-in NTP server. Accuracy with
  real hardware has not been measured.
