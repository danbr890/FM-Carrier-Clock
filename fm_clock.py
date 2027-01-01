#!/usr/bin/env python3
"""Clock derived from the carrier of an FM broadcast station (GNU Radio + RTL-SDR).

Principle: count carrier cycles.  cycles / assigned_frequency = elapsed time.
    cycles = (tuner+DDC+shift frequency) * samples / sample_rate  +  unwrapped_phase / 2pi
The dongle's crystal drives both the tuner PLL and the ADC, so its error cancels.

The carrier clock is compared with NTP time to estimate the station's frequency
error, shown with signal/station telemetry (--gui for graphs).

Needs an R820T/R820T2/R860 dongle (or RTL-SDR Blog V4) with a 28.8 MHz crystal.
"""
import argparse
import collections
import csv
import math
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

import numpy as np
from gnuradio import blocks, filter as gr_filter, gr
from gnuradio.fft import window

XTAL = 28_800_000
SAMP_RATE = 1_200_000      # exact on the RTL2832U (28.8 MHz / 24)
DECIM = 5
OUT_RATE = SAMP_RATE // DECIM
OFFSET = SAMP_RATE // 4    # tune below the station to dodge the DC spike
CHUNK = OUT_RATE // 100    # 10 ms


# ---------------------------------------------------------------- tuner arithmetic
def if_frequency(bw):
    """IF chosen by librtlsdr for bandwidths of 2.4 MHz or less (r82xx_set_bandwidth)."""
    table = [1700000, 1600000, 1550000, 1450000, 1200000,
             900000, 700000, 550000, 450000, 350000]
    hp1, hp2 = 350000, 380000
    int_freq, real_bw = 2300000, 0
    if bw > table[0] + hp1:
        bw -= hp2
        int_freq += hp2
        real_bw += hp2
    if bw > table[0]:
        bw -= hp1
        int_freq += hp1
        real_bw += hp1
    i = 0
    while i < len(table) and bw <= table[i]:
        i += 1
    if i < len(table) and bw > table[i]:
        i -= 1
    else:
        i = len(table) - 1
    return int_freq - (real_bw + table[i]) // 2


def pll_frequency(freq, style):
    """Frequency the R82xx PLL really produces when asked for `freq` (Hz, integer)."""
    mix_div = 2
    while mix_div <= 64:
        if 1_770_000 <= (freq + 500) // 1000 * mix_div < 3_540_000:
            break
        mix_div *= 2
    vco = freq * mix_div
    if style == "rounded":          # librtlsdr 2.0.2 and later
        div = (XTAL + 65536 * vco) // (2 * XTAL)
        nint, sdm = div >> 16, div & 0xFFFF
    else:                           # "legacy": librtlsdr 2.0.1 and earlier
        nint = vco // (2 * XTAL)
        fra = (vco - 2 * XTAL * nint) // 1000
        ref_khz, n_sdm, sdm = XTAL // 1000, 2, 0
        while fra > 1:
            if fra > 2 * ref_khz // n_sdm:
                sdm += 32768 // (n_sdm // 2)
                fra -= 2 * ref_khz // n_sdm
                if n_sdm >= 0x8000:
                    break
            n_sdm <<= 1
    return 2 * XTAL * (nint + sdm / 65536) / mix_div


def effective_center(requested, style):
    """RF frequency that really lands at 0 Hz when the dongle is asked for `requested`."""
    if_nom = if_frequency(SAMP_RATE)
    lo = pll_frequency(int(requested) + if_nom, style)
    if_reg = int(if_nom * 2 ** 22 / XTAL)          # truncated, as in the driver
    return lo - if_reg * XTAL / 2 ** 22


def detect_driver():
    """Return "legacy" or "rounded" from the installed librtlsdr version.

    Returns None if neither pkg-config nor dpkg can report a version."""
    for cmd in (["pkg-config", "--modversion", "librtlsdr"],
                ["dpkg-query", "-W", "-f=${Version}", "librtlsdr2"],
                ["dpkg-query", "-W", "-f=${Version}", "librtlsdr0"]):
        try:
            out = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, text=True)
            ver = tuple(int(x) for x in out.strip().split("-")[0].split(".")[:3])
            return "legacy" if ver <= (2, 0, 1) else "rounded"
        except (OSError, subprocess.CalledProcessError, ValueError):
            continue
    return None


# ---------------------------------------------------------------- NTP reference
NTP_EPOCH = 2208988800          # seconds from 1900 to 1970
MAX_DEV_KHZ = 75.0              # 100 % modulation, 47 CFR 73.1570


def sntp_query(server, port=123, timeout=2.0):
    """One SNTP exchange.  Returns (monotonic_time, ntp_minus_monotonic, delay)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        sock.connect((server, port))
        cookie = struct.pack("!d", time.monotonic())
        t1 = time.monotonic()
        sock.send(b"\x23" + 39 * b"\0" + cookie)
        reply = sock.recv(512)
        t4 = time.monotonic()
    if (len(reply) < 48 or reply[24:32] != cookie or reply[0] & 7 != 4
            or reply[0] >> 6 == 3 or not 0 < reply[1] < 16):
        raise OSError("unusable NTP reply")

    def stamp(i):
        """Decode the NTP timestamp at byte `i` of the reply into Unix seconds."""
        sec, frac = struct.unpack("!II", reply[i:i + 8])
        if sec < NTP_EPOCH:             # NTP era 1 (after February 2036)
            sec += 1 << 32
        return sec - NTP_EPOCH + frac / 2 ** 32

    t2, t3 = stamp(32), stamp(40)
    return (t1 + t4) / 2, ((t2 - t1) + (t3 - t4)) / 2, (t4 - t1) - (t3 - t2)


def host_sync_status():
    """'yes' / 'no' / 'unknown': is this computer's clock disciplined by NTP?"""
    try:
        out = subprocess.check_output(
            ["timedatectl", "show", "-p", "NTPSynchronized", "--value"],
            stderr=subprocess.DEVNULL, text=True, timeout=3).strip()
        if out == "yes":
            return "yes"
    except (OSError, subprocess.SubprocessError):
        out = ""
    try:                                # chrony does not always set the flag
        text = subprocess.check_output(["chronyc", "tracking"], text=True,
                                       stderr=subprocess.DEVNULL, timeout=3)
        return "no" if "Not synchronised" in text else "yes"
    except (OSError, subprocess.SubprocessError):
        return "no" if out == "no" else "unknown"


def binned_slope(t, y, bins=20, per_bin=3):
    """Least-squares slope and its standard error from block averages, so that
    correlated jitter does not make the uncertainty look better than it is."""
    n = min(bins, len(t) // per_bin)     # needs n >= 3
    tb = np.array([a.mean() for a in np.array_split(t, n)])
    yb = np.array([a.mean() for a in np.array_split(y, n)])
    tb0 = tb - tb.mean()
    sxx = float(np.dot(tb0, tb0))
    slope = float(np.dot(tb0, yb - yb.mean())) / sxx
    res = yb - yb.mean() - slope * tb0
    return slope, math.sqrt(float(np.dot(res, res)) / (n - 2) / sxx)


class ntp_estimator:
    """Frequency of the carrier clock relative to NTP time, in ppm.

    The dense series (carrier - monotonic) is fitted against the computer's
    monotonic clock, which the OS rate-disciplines when NTP is running.  Direct
    SNTP polls cross-check it, and correct it if the computer is not synced.
    """
    SETTLE, MIN_SPAN, STEP = 10, 60, 0.05

    def __init__(self, server="pool.ntp.org", interval=32.0, port=123):
        """server  : NTP host to poll; "" disables polling
        interval: seconds between polls (values below 16 are raised to 16)
        port    : NTP UDP port"""
        self.server, self.interval, self.port = server, max(interval, 16.0), port
        self.points = collections.deque(maxlen=86400)   # (mono, carrier - mono)
        self.polls = collections.deque(maxlen=2700)     # (mono, ntp - mono, delay)
        self.host_sync = "unknown"
        self.error = ""
        self.steps = 0
        self._skip = self.SETTLE
        self._suspect = []
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        """Start the background thread that polls NTP and checks sync status."""
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        """Ask the polling thread to exit (does not wait for it)."""
        self._stop.set()

    def _run(self):
        """Thread body: poll the server each interval until stopped.

        The computer's own sync status is re-checked every 5 minutes. A failed
        poll is recorded in self.error and retried at the next interval."""
        checked = -1e9
        while not self._stop.is_set():
            if time.monotonic() - checked > 300:
                self.host_sync, checked = host_sync_status(), time.monotonic()
            if self.server:
                try:
                    self.polls.append(sntp_query(self.server, self.port))
                    self.error = ""
                except OSError as exc:
                    self.error = str(exc) or type(exc).__name__
            self._stop.wait(self.interval)

    def add(self, mono, diff):
        """Add one once-per-second timing point.

        mono: time.monotonic() of the point, seconds
        diff: carrier elapsed time minus monotonic elapsed time, seconds
        The first SETTLE points are dropped. Three points in a row that jump by
        more than STEP seconds are taken as lost samples and restart the fit."""
        if self._skip:                  # USB buffers are still settling
            self._skip -= 1
            return
        if len(self.points) >= 10:
            base = float(np.median([p[1] for p in list(self.points)[-10:]]))
            if abs(diff - base) > self.STEP:
                self._suspect.append((mono, diff))
                if len(self._suspect) >= 3:     # persistent: samples were lost
                    self.steps += 1
                    self.points.clear()
                    self.points.extend(self._suspect)
                    self._suspect = []
                return
        self._suspect = []
        self.points.append((mono, diff))

    def direct_ntp(self):
        """Slope of (ntp - monotonic) and its error, or None if too little data."""
        polls = list(self.polls)
        if not polls:
            return None
        limit = 1.5 * min(p[2] for p in polls) + 0.005  # discard slow round trips
        good = np.array([p for p in polls if p[2] <= limit])
        if len(good) < 8 or good[-1, 0] - good[0, 0] < 600:
            return None
        return binned_slope(good[:, 0], good[:, 1], bins=len(good), per_bin=1)

    def estimate(self):
        """dict(ppm, unc (about 95 %), span, source) or None while warming up."""
        if len(self.points) < 30:
            return None
        data = np.array(self.points)
        span = data[-1, 0] - data[0, 0]
        if span < self.MIN_SPAN:
            return None
        slope, err = binned_slope(data[:, 0], data[:, 1])
        source = f"computer clock (NTP synced: {self.host_sync})"
        direct = self.direct_ntp()
        if direct and self.host_sync != "yes":
            slope -= direct[0]
            err = math.hypot(err, direct[1])
            source = f"computer clock corrected by {self.server}"
        # scheduling delay can drift by about 1 ms, which statistics cannot see
        return {"ppm": slope * 1e6, "unc": (2 * err + 1e-3 / span) * 1e6, "span": span,
                "source": source}


# ---------------------------------------------------------------- the clock block
class carrier_clock(gr.sync_block):
    """In: station at 0 Hz (complex, out_rate).  Out: 1 PPS, 100 ms wide (float).

    f_station: frequency the carrier is believed to have (assigned + known offset)
    f_center : true RF frequency that maps to 0 Hz at this input, crystal nominal
    f_assigned: the licensed channel frequency
    realtime : False for unpaced file replay, where NTP comparison is meaningless
    """

    def __init__(self, f_station=100.1e6, f_center=100.1e6, out_rate=240000.0,
                 log_path="", quiet=False, f_assigned=None, realtime=True,
                 ntp_server="pool.ntp.org", ntp_interval=32.0, ntp_port=123):
        """See the class docstring for the frequency arguments.

        out_rate    : input sample rate of this block, samples/s
        log_path    : CSV file to write once per second; "" for none
        quiet       : suppress the console line
        ntp_server, ntp_interval, ntp_port: see ntp_estimator"""
        gr.sync_block.__init__(self, name="Carrier Clock",
                               in_sig=[np.complex64], out_sig=[np.float32])
        self.f_station, self.f_center, self.rate = f_station, f_center, out_rate
        self.f_assigned = f_assigned or f_station
        self.chunk = int(out_rate // 100)
        self.set_output_multiple(self.chunk)
        self.n_total = 0        # all samples
        self.n_good = 0         # samples with usable signal
        self.phase = 0.0        # unwrapped residual phase, radians
        self.holdover = 0.0     # seconds added while the signal was unusable
        self.last = None
        self.start_host = None
        self.start_mono = None
        self.next_report = 1
        self.quiet = quiet
        self.realtime = realtime
        self.ntp = ntp_estimator(ntp_server if realtime else "", ntp_interval, ntp_port)
        self.history = collections.deque(maxlen=86400)  # one dict per second
        self.rf_spectrum = self.mpx_spectrum = None
        self._best = None       # least-delayed (mono, carrier - mono) this second
        self._new_second()
        self._blocks = collections.deque(maxlen=10)     # recent IQ and demod
        self.log_path, self.log = log_path, None

    def start(self):
        """GNU Radio hook: start NTP polling when the flowgraph starts."""
        if self.realtime:
            self.ntp.start()
        return True

    def stop(self):
        """GNU Radio hook: stop NTP polling and close the log."""
        self.ntp.stop()
        if self.log:
            self.log.close()
            self.log = None
        return True

    def _new_second(self):
        """Reset the accumulators behind the once-per-second telemetry."""
        self.acc = {"m2": 0.0, "m4": 0.0, "n": 0, "dphi": 0.0, "nphi": 0,
                    "peak": [], "pilot": []}

    def _good_time(self):
        """Seconds counted from carrier cycles while the signal was usable."""
        return (self.n_good / self.rate * (self.f_center / self.f_station)
                + self.phase / (2 * math.pi * self.f_station))

    def elapsed(self):
        """Carrier clock reading: counted time plus holdover, in seconds."""
        return self._good_time() + self.holdover

    def _measure(self, x, dphi, mag, locked):
        """Accumulate signal metrics for one 10 ms chunk.

        x     : complex samples
        dphi  : phase step from each sample to the next, radians
        mag   : abs(x)
        locked: if False, only the power statistics are updated"""
        a = self.acc
        p = mag * mag
        a["m2"] += float(p.sum())
        a["m4"] += float((p * p).sum())
        a["n"] += len(x)
        if not locked:
            return
        a["dphi"] += float(dphi.sum())
        a["nphi"] += len(dphi)
        freq = dphi * (self.rate / (2 * math.pi))       # instantaneous, Hz
        ac = freq - freq.mean()
        a["peak"].append(float(np.percentile(np.abs(ac), 99.9)))
        ref = np.exp(-2j * math.pi * 19000 / self.rate * np.arange(len(ac)))
        a["pilot"].append(2 * abs(np.mean(ac * ref)))
        self._blocks.append((x, ac))

    def _spectra(self):
        """Update rf_spectrum and mpx_spectrum from recent locked chunks.

        Each is a tuple (frequency in kHz, level in dB)."""
        if len(self._blocks) < 2:
            return
        win = np.hanning(self.chunk)
        rf = np.mean([np.abs(np.fft.fft(x * win)) ** 2 for x, _ in self._blocks], axis=0)
        mpx = np.mean([np.abs(np.fft.rfft(f * win)) ** 2 for _, f in self._blocks], axis=0)
        f_rf = np.fft.fftshift(np.fft.fftfreq(self.chunk, 1 / self.rate))
        self.rf_spectrum = (f_rf / 1e3, 10 * np.log10(
            np.fft.fftshift(rf) / win.sum() ** 2 + 1e-20))
        # peak deviation of a tone at that frequency, in dB relative to 1 kHz
        self.mpx_spectrum = (np.fft.rfftfreq(self.chunk, 1 / self.rate) / 1e3,
                             20 * np.log10(np.sqrt(mpx) * 2 / win.sum() / 1e3 + 1e-6))

    def work(self, input_items, output_items):
        """GNU Radio work function: advance the clock and emit the 1 PPS stream.

        Works in 10 ms chunks. Each adds its unwrapped carrier phase to the
        clock, or coasts at the average rate if the signal is unusable.
        Returns the number of samples consumed and produced."""
        x_all, out = input_items[0], output_items[0]
        n_out = len(out) // self.chunk * self.chunk
        for start in range(0, n_out, self.chunk):
            x = x_all[start:start + self.chunk].astype(np.complex128)
            if self.start_host is None:
                self.start_host = time.time()
                self.start_mono = time.monotonic()
                self.last = x[0]
            mag = np.abs(x)
            # FM has a constant envelope; a noisy or absent carrier does not
            locked = bool(mag.mean() > 1e-4 and mag.std() < 0.35 * mag.mean())
            before = self.elapsed()
            prev = np.concatenate(([self.last], x[:-1]))
            dphi = np.angle(x * np.conj(prev))
            if locked:
                self.phase += float(dphi.sum())
                self.n_good += len(x)
            else:   # coast on the average rate seen so far
                nominal = len(x) / self.rate
                ratio = (self._good_time() / (self.n_good / self.rate)
                         if self.n_good else 1.0)
                self.holdover += nominal * ratio
            self.last = x[-1]
            self.n_total += len(x)
            after = self.elapsed()
            self._measure(x, dphi, mag, locked)

            ramp = before + (after - before) * np.arange(1, len(x) + 1) / len(x)
            out[start:start + len(x)] = (np.mod(ramp, 1.0) < 0.1)

            if start + self.chunk >= n_out:     # newest sample: least delayed
                mono = time.monotonic() - self.start_mono
                if locked and (self._best is None or after - mono > self._best[1]):
                    self._best = (self.start_mono + mono, after - mono)
            if after >= self.next_report:
                self.report(after, locked)
                self.next_report = math.floor(after) + 1
        return n_out

    def report(self, elapsed, locked):
        """Once per carrier-second, build the telemetry record.

        The record is appended to self.history, printed, and written to the CSV.
        elapsed: carrier clock reading in seconds
        locked : whether the latest chunk was usable"""
        host = time.monotonic() - self.start_mono
        a = self.acc
        m2, m4 = a["m2"] / a["n"], a["m4"] / a["n"]
        carrier = math.sqrt(max(2 * m2 * m2 - m4, 0.0))     # M2M4 estimator
        noise = max(m2 - carrier, m2 * 1e-7)
        # log and fit the least-delayed (time, carrier) pair seen this second
        t_ref, c_ref = host, elapsed
        if self._best:
            t_ref = self._best[0] - self.start_mono
            c_ref = t_ref + self._best[1]
            if self.realtime:
                self.ntp.add(*self._best)
        self._best = None
        est = direct = None
        try:
            if self.realtime:
                est, direct = self.ntp.estimate(), self.ntp.direct_ntp()
        except Exception as exc:        # never let statistics stop the clock
            print(f"NTP estimate failed: {exc!r}", file=sys.stderr, flush=True)

        r = {
            "t": elapsed, "host": host, "locked": locked,
            "utc": self.start_host + elapsed,
            "power_db": 10 * math.log10(m2 + 1e-20),
            "cnr_db": 10 * math.log10(carrier / noise) if carrier else -20.0,
            "offset_hz": (a["dphi"] / a["nphi"] * self.rate / (2 * math.pi)
                          if a["nphi"] else math.nan),
            "peak_khz": max(a["peak"]) / 1e3 if a["peak"] else math.nan,
            "pilot_khz": float(np.mean(a["pilot"])) / 1e3 if a["pilot"] else math.nan,
            # >0 means the dongle crystal runs fast compared with the carrier
            "dongle_ppm": (self.n_total / self.rate / elapsed - 1) * 1e6,
            "err_ms": (c_ref - t_ref) * 1e3,
            "holdover": self.holdover, "steps": self.ntp.steps,
            "ppm": est["ppm"] if est else math.nan,
            "unc": est["unc"] if est else math.nan,
            "span": est["span"] if est else 0.0,
            "source": est["source"] if est else (
                "warming up" if self.realtime else "off (unpaced file replay)"),
        }
        r["station_hz"] = (self.f_station - self.f_assigned
                           + r["ppm"] * 1e-6 * self.f_station)
        r["unc_hz"] = r["unc"] * 1e-6 * self.f_station
        r["ntp_check"] = (
            f"{self.ntp.error}" if self.ntp.error else
            f"computer vs {self.ntp.server}: {-direct[0] * 1e6:+.2f} "
            f"+/- {2 * direct[1] * 1e6:.2f} ppm" if direct else
            f"{len(self.ntp.polls)} polls (needs 8 over 10 min)"
            if self.ntp.server else "disabled")
        self.history.append(r)
        self._spectra()
        self._new_second()

        if not self.quiet:
            utc = time.strftime("%H:%M:%S", time.gmtime(r["utc"]))
            ppm = (f"{r['ppm']:+8.3f}+/-{r['unc']:.3f}ppm "
                   f"station={r['station_hz']:+.0f}Hz" if est else "warming up")
            print(f"{utc} UTC  t={elapsed:9.2f}s  NTP:{ppm}  CNR={r['cnr_db']:4.1f}dB  "
                  f"dev={r['peak_khz']:5.1f}kHz  pilot={r['pilot_khz']:4.1f}kHz  "
                  f"dongle={r['dongle_ppm']:+7.2f}ppm  "
                  f"{'LOCK' if locked else 'HOLDOVER'}", flush=True)
        if self.log_path:
            if self.log is None:
                self.log = open(self.log_path, "w", newline="")
                self.writer = csv.writer(self.log)
                self.writer.writerow(LOG_FIELDS)
            row = dict(r, host_unix=f"{time.time():.6f}", host_elapsed=f"{t_ref:.6f}",
                       carrier_elapsed=f"{c_ref:.9f}", locked=int(locked))
            self.writer.writerow([row[k] for k in LOG_FIELDS])
            self.log.flush()


LOG_FIELDS = ["host_unix", "host_elapsed", "carrier_elapsed", "locked", "ppm", "unc",
              "station_hz", "power_db", "cnr_db", "offset_hz", "peak_khz", "pilot_khz",
              "dongle_ppm", "steps"]


# ---------------------------------------------------------------- dashboard
def station_flags(r):
    """Plain-language warnings about the signal and the station."""
    flags = []
    if not r["locked"]:
        flags.append("NO LOCK: clock is coasting")
    if r["cnr_db"] < 20:
        flags.append("weak signal: CNR below 20 dB")
    if r["unc_hz"] < 500 and abs(r["station_hz"]) > 2000:
        flags.append("carrier outside +/-2000 Hz (47 CFR 73.1545)")
    if r["cnr_db"] >= 25:       # noise inflates deviation readings below this
        if r["peak_khz"] > MAX_DEV_KHZ * 1.1:
            flags.append("deviation above 110 % (82.5 kHz)")
        if r["pilot_khz"] < 2:
            flags.append("no stereo pilot (mono station)")
        elif not 0.08 * MAX_DEV_KHZ - 0.3 <= r["pilot_khz"] <= 0.10 * MAX_DEV_KHZ + 0.3:
            flags.append("pilot outside 8-10 % (47 CFR 73.322)")
    if r["steps"]:
        flags.append(f"{r['steps']} time step(s): samples lost, fit restarted")
    return flags


def make_dashboard(clock):
    """Build a Qt widget that plots the telemetry of a carrier_clock."""
    import pyqtgraph as pg
    from PyQt5 import QtCore, QtWidgets

    class Dashboard(QtWidgets.QWidget):
        """Window of text readouts and live plots, refreshed once a second."""
        def __init__(self):
            """Lay out the text panel and plots, then start the refresh timer."""
            super().__init__()
            grid = QtWidgets.QGridLayout(self)
            self.text = QtWidgets.QLabel("waiting for samples...")
            self.text.setStyleSheet("font-family: monospace; font-size: 13px;")
            self.text.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            grid.addWidget(self.text, 0, 0, 1, 2)

            def plot(row, col, title, unit, xlabel="elapsed s"):
                """Create one titled plot at grid position (row, col) and return it."""
                w = pg.PlotWidget(title=title)
                w.setLabel("left", unit)
                w.setLabel("bottom", xlabel)
                w.showGrid(x=True, y=True, alpha=0.3)
                w.getAxis("left").enableAutoSIPrefix(False)
                w.setMinimumHeight(150)
                grid.addWidget(w, row, col)
                return w

            w = plot(1, 0, "Carrier vs NTP (yellow) with 95 % bounds", "ppm")
            self.ppm = w.plot(pen="y", connect="finite")
            self.hi = w.plot(pen=pg.mkPen("y", style=QtCore.Qt.DotLine), connect="finite")
            self.lo = w.plot(pen=pg.mkPen("y", style=QtCore.Qt.DotLine), connect="finite")
            self.series = {}
            for key, row, col, title, unit in (
                    ("err_ms", 1, 1, "Carrier clock minus computer clock", "ms"),
                    ("cnr_db", 2, 0, "Carrier to noise ratio", "dB"),
                    ("offset_hz", 2, 1, "Carrier offset seen by dongle (incl. its error)", "Hz"),
                    ("peak_khz", 3, 0, "Peak deviation (red: 100 %)", "kHz"),
                    ("pilot_khz", 3, 1, "19 kHz pilot deviation (red: 8 and 10 %)", "kHz")):
                w = plot(row, col, title, unit)
                self.series[key] = w.plot(pen="c", connect="finite")
                limits = {"peak_khz": [MAX_DEV_KHZ],
                          "pilot_khz": [6.0, 7.5]}.get(key, [])
                for y in limits:
                    w.addItem(pg.InfiniteLine(pos=y, angle=0, pen="r"))
            self.rf = plot(4, 0, "Channel spectrum", "dBFS",
                           "offset from channel kHz").plot(pen="g")
            self.mpx = plot(4, 1, "Demodulated multiplex (pilot 19, stereo 38, RDS 57)",
                            "dB re 1 kHz dev", "kHz").plot(pen="m")
            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.refresh)
            self.timer.start(1000)

        def refresh(self):
            """Redraw the text and plots from the clock's history and spectra."""
            data = list(clock.history)
            if not data:
                return
            r = data[-1]
            data = data[2:] or data     # start-up transients wreck the y axes
            col = {k: np.array([d[k] for d in data], dtype=float)
                   for k in ("t", "ppm", "unc", *self.series)}
            t = col["t"]
            self.ppm.setData(t, col["ppm"])
            self.hi.setData(t, col["ppm"] + col["unc"])
            self.lo.setData(t, col["ppm"] - col["unc"])
            for key, curve in self.series.items():
                curve.setData(t, col[key])
            if clock.rf_spectrum:
                self.rf.setData(*clock.rf_spectrum)
                self.mpx.setData(*clock.mpx_spectrum)

            if math.isnan(r["ppm"]):
                est = f"NTP estimate: {r['source']}"
            else:
                est = (f"NTP estimate: {r['ppm']:+.3f} +/- {r['unc']:.3f} ppm over "
                       f"{r['span'] / 60:.1f} min  [{r['source']}]\n"
                       f"station offset: {r['station_hz']:+.0f} +/- {r['unc_hz']:.0f} Hz "
                       f"from {clock.f_assigned / 1e6:.1f} MHz  "
                       f"(use as station offset next run)")
            utc = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(r["utc"]))
            self.text.setText(
                f"clock: {utc} UTC   elapsed {r['t']:.1f} s   "
                f"{'LOCK' if r['locked'] else 'HOLDOVER'}\n{est}\n"
                f"NTP cross-check: {r['ntp_check']}\n"
                f"power {r['power_db']:.1f} dBFS   CNR {r['cnr_db']:.1f} dB   "
                f"deviation {r['peak_khz']:.1f} kHz ({r['peak_khz'] / .75:.0f} %)   "
                f"pilot {r['pilot_khz']:.2f} kHz   dongle {r['dongle_ppm']:+.2f} ppm   "
                f"holdover {r['holdover']:.1f} s\n"
                f"alerts: {'; '.join(station_flags(r)) or 'none'}")

    return Dashboard()


# ---------------------------------------------------------------- flowgraph
class fm_clock(gr.top_block):
    """Flowgraph: source (dongle or IQ file) -> channel filter -> carrier_clock."""
    def __init__(self, args):
        """Build and connect the blocks from the parsed command-line arguments."""
        gr.top_block.__init__(self, "FM carrier clock")
        requested = int(round(args.freq * 1e6)) - OFFSET
        f_center = effective_center(requested, args.driver) + OFFSET
        f_station = args.freq * 1e6 + args.station_offset_hz

        if args.iq_file:
            src = blocks.file_source(gr.sizeof_gr_complex, args.iq_file, False)
            if args.gui or args.realtime:       # replay at the recorded speed
                src = [src, blocks.throttle(gr.sizeof_gr_complex, SAMP_RATE)]
        else:
            import osmosdr
            src = osmosdr.source(args="numchan=1 rtl=" + args.device)
            src.set_sample_rate(SAMP_RATE)
            src.set_freq_corr(0)            # must stay 0: the math assumes it
            src.set_bandwidth(0)            # automatic (= sample rate)
            src.set_center_freq(requested)
            src.set_gain_mode(False)
            src.set_gain(args.gain)

        taps = gr_filter.firdes.low_pass(1.0, SAMP_RATE, 100e3, 30e3,
                                         window.WIN_HAMMING)
        chan = gr_filter.freq_xlating_fir_filter_ccf(DECIM, taps, OFFSET, SAMP_RATE)
        realtime = not args.iq_file or args.gui or args.realtime
        self.clock = carrier_clock(f_station, f_center, OUT_RATE, args.log, args.quiet,
                                   args.freq * 1e6, realtime,
                                   args.ntp_server, args.ntp_interval)
        sink = blocks.null_sink(gr.sizeof_float)
        chain = src if isinstance(src, list) else [src]
        self.connect(*chain, chan, self.clock, sink)
        if args.pps_file:
            self.connect(self.clock,
                         blocks.file_sink(gr.sizeof_float, args.pps_file))


def fit(path, freq_mhz):
    """Estimate the station's true offset from a long log made on an NTP-synced host."""
    with open(path) as f:
        rows = [r for r in csv.DictReader(f) if r["locked"] == "1"]
    host = np.array([float(r["host_elapsed"]) for r in rows])
    car = np.array([float(r["carrier_elapsed"]) for r in rows])
    keep = host > 10
    if keep.sum() < 100:
        sys.exit("Need more data (at least a few minutes; hours is far better).")
    host, diff = host[keep], (car - host)[keep]
    slope, icpt = np.polyfit(host, diff, 1)
    rms = np.std(diff - (slope * host + icpt))
    hz = slope * freq_mhz * 1e6
    print(f"span {host[-1] - host[0]:.0f} s, residual {rms * 1e3:.2f} ms rms")
    print(f"carrier clock vs host: {slope * 1e6:+.4f} ppm")
    print(f"use: --station-offset-hz {hz:+.2f}")


def main():
    """Parse the command line, then analyse a log (--fit) or run the clock."""
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("-f", "--freq", type=float, required=True,
                   help="assigned station frequency in MHz, e.g. 100.1")
    p.add_argument("--gain", type=float, default=30.0)
    p.add_argument("--device", default="0")
    p.add_argument("--driver", choices=["legacy", "rounded"],
                   help="librtlsdr PLL math: legacy <= 2.0.1, rounded >= 2.0.2")
    p.add_argument("--station-offset-hz", type=float, default=0.0)
    p.add_argument("--log", default="", help="CSV log, one row per second")
    p.add_argument("--pps-file", default="", help="write the 1 PPS stream (float32)")
    p.add_argument("--iq-file", default="", help="replay complex64 IQ at 1.2 MS/s")
    p.add_argument("--duration", type=float, default=0, help="seconds, 0 = until Ctrl-C")
    p.add_argument("--quiet", action="store_true")
    p.add_argument("--fit", metavar="CSV", help="analyse a log instead of receiving")
    p.add_argument("--gui", action="store_true", help="show the dashboard window")
    p.add_argument("--realtime", action="store_true", help="pace --iq-file replay")
    p.add_argument("--ntp-server", default="pool.ntp.org", help='"" disables polling')
    p.add_argument("--ntp-interval", type=float, default=32.0, help="seconds, min 16")
    args = p.parse_args()

    if args.fit:
        return fit(args.fit, args.freq)
    if args.driver is None:
        args.driver = detect_driver()
        if args.driver is None:
            sys.exit("Cannot detect the librtlsdr version; pass --driver.")
        print(f"librtlsdr PLL math: {args.driver}")

    qapp = None
    if args.gui:
        from PyQt5 import QtCore, QtWidgets
        qapp = QtWidgets.QApplication(sys.argv[:1])
    tb = fm_clock(args)
    tb.start()
    try:
        if qapp:
            win = make_dashboard(tb.clock)
            win.setWindowTitle(f"FM carrier clock {args.freq:.1f} MHz")
            win.resize(1200, 900)
            win.show()
            signal.signal(signal.SIGINT, signal.SIG_DFL)
            if args.duration:
                QtCore.QTimer.singleShot(int(args.duration * 1000), qapp.quit)
            qapp.exec_()
            tb.stop()
        elif args.duration:
            time.sleep(args.duration)
            tb.stop()
        tb.wait()
    except KeyboardInterrupt:
        tb.stop()
        tb.wait()
    print(f"final: carrier elapsed {tb.clock.elapsed():.9f} s, "
          f"samples {tb.clock.n_total}, holdover {tb.clock.holdover:.3f} s")


if __name__ == "__main__":
    main()
