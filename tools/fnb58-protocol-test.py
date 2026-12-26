#!/usr/bin/env python3
"""FNB58 protocol test: every fast-charge trigger, one by one, HTML report.

Drives the tester over its USB console, requests a fixed list of voltages
from the connected charger with each protocol and judges every one by the
firmware's own verdict line AND the measured VBUS:

  QC 2.0, QC 3.0, AFC, FCP, SCP, UFCS, PD fixed, PD PPS, PD AVS

Deterministic: the run starts from a rebooted tester, the order and the set
points are fixed (SCP, UFCS and PD points come only from what the charger
advertises), every wait ends on a console line or a fixed timeout, and
nothing is retried (one exception: a charger that enters Quick Charge but
follows no QC 3.0 step gets two fixed extra checks). Every protocol requests
5 V and up first and the voltages below 5 V last, highest first: some chargers
(bench: Blue Star 60W) drop out down there. After such a failure the tester
reboots, so the next set point or protocol starts clean.

The D+/D- protocols run first because an active PD contract blocks them. The tester reboots again before the PD protocols: some
chargers (bench: Novoo 100W) ignore PD, Hard Resets included, once they have
served AFC, FCP or SCP, until the tester restarts. So this test does NOT cover
going from a D+/D- protocol straight to PD.

  !! The output goes up to 20 V. Unplug any device from the tester's output
  !! first, or limit the voltage with --max-mv.

Usage:
  python tools/fnb58-protocol-test.py                 (port found by USB id)
  python tools/fnb58-protocol-test.py COM6 --charger "Samsung EP-TA200"
  python tools/fnb58-protocol-test.py --only qc2,pd,pps --max-mv 12000
  python tools/fnb58-protocol-test.py --baseline protocol-report/results.json

Writes <out>/report.html and <out>/results.json (default: protocol-report).

Verdicts:
  PASS           confirmed by the firmware, VBUS in tolerance for the hold time
  FAIL           the protocol answered, but the voltage was refused or is wrong
  NOT SUPPORTED  the charger does not answer / does not offer this voltage
  ERROR          the test itself could not run (no reply, PD busy, reset, ...)

NOT SUPPORTED cannot tell a charger without the protocol from a firmware that
broke it. Use --baseline with an earlier results.json of the SAME charger: a
set point that passed there and does not pass now is a regression.

Exit code: 0 no FAIL/ERROR/regression, 1 at least one, 2 could not run.
"""

import argparse
import html
import json
import re
import sys
import time
from datetime import datetime
from pathlib import Path

PASS, FAIL, UNSUPPORTED, ERROR = "PASS", "FAIL", "NOT SUPPORTED", "ERROR"

USB_ID = (0x2E3C, 0x5740)
SAMPLE_S = 0.25          # the meter refreshes every ~200 ms
SETTLE_S = 2.0           # verdict line -> VBUS in tolerance
STOP_S = 8.0             # stop command -> lines released
RECOVER_5V_S = 6.0       # lines released -> VBUS back at 5 V
REST_S = 1.0             # pause between two protocols
OFFER_S = 12.0           # boot -> PD offer heard
LOAD_MA = 50             # more than this at the start = a device is attached
LOW_MV = 5000            # set points below this run last in their protocol
PD_TARGETS = (5000, 9000, 12000, 15000, 20000)  # limits.rs FIXED_TARGETS


def low_last(mv):
    """Sort key: 5 V and up ascending, then below 5 V descending."""
    return mv < LOW_MV, abs(mv - LOW_MV)


def tolerance(mv):
    """The firmware's own window (single_wire.rs output_reached)."""
    return max(300, mv * 5 // 100)


class Abort(Exception):
    """The run cannot go on."""


class DeviceReset(Exception):
    """The tester restarted, halted or left the USB in the middle of a test."""


# --- the console ---------------------------------------------------------


class SerialLink:
    """The real tester. Tests replace it with a simulated one."""

    def __init__(self, port):
        self.port = port
        self.ser = None

    now = staticmethod(time.monotonic)

    def open(self, timeout=20.0):
        import serial

        end = time.monotonic() + timeout
        while True:
            try:
                self.ser = serial.Serial(self.port, 115200, timeout=0.05, write_timeout=2)
                return
            except (serial.SerialException, OSError) as e:
                if time.monotonic() > end:
                    raise Abort(f"cannot open {self.port}: {e}") from e
                time.sleep(0.25)

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except OSError:
                pass
            self.ser = None

    def read(self):
        """Whatever arrived within ~50 ms."""
        try:
            return self.ser.read(max(1, self.ser.in_waiting))
        except (OSError, AttributeError, TypeError) as e:
            raise DeviceReset(f"USB port lost: {e}") from e

    def write(self, data):
        try:
            self.ser.write(data)
        except (OSError, AttributeError) as e:
            raise DeviceReset(f"USB port lost: {e}") from e

    def sleep(self, s):
        time.sleep(s)


def find_port():
    from serial.tools import list_ports

    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == USB_ID]
    if len(ports) != 1:
        found = ", ".join(ports) or "none"
        raise Abort(f"expected one FNB58 (USB 2E3C:5740), found: {found}. Give the port, e.g. COM6")
    return ports[0]


CAL_RE = re.compile(
    r"\[cal\] z=(-?\d+) c=(-?\d+) v=(-?\d+) zv=(-?\d+) raw=(\d+)/(\d+) f=(\d)")
HALT_RE = re.compile(r"\[panic\]|\[fault\]|\[boot\] rst=|\[boot\] last stage=|\[log\] boot ring sent")


def _scaled_milli(value, ppm):
    mag = abs(value) * (1_000_000 + ppm) // 1_000_000 // 1000
    return -mag if value < 0 else mag


def parse_meter(m):
    """`c` reply -> (mV, mA), as settings-core/src/calibration.rs computes."""
    z, c, v, zv, bus, cur, fresh = (int(g) for g in m.groups())
    if not fresh:
        return None
    if cur >= 0x8000:
        cur -= 0x10000
    return _scaled_milli(max(bus * 1250 - zv, 0), v), _scaled_milli(cur * 250 - z, c)


class Tester:
    def __init__(self, link):
        self.link = link
        self.buf = b""
        self.t0 = link.now()
        self.log = []            # (seconds, direction, text)
        self.booting = False

    # -- lines

    def _record(self, direction, text):
        self.log.append((self.link.now() - self.t0, direction, text))

    def poll(self):
        """Read once; returns the complete lines that arrived."""
        self.buf += self.link.read()
        *raw, self.buf = self.buf.split(b"\n")
        lines = []
        for r in raw:
            line = r.decode("ascii", "replace").strip()
            if not line:
                continue
            # The meter polls would bury the protocol lines in the report.
            if not line.startswith(("[cal]", "[flash] cmd: c", "[diag")):
                self._record("<", line)
            if HALT_RE.search(line) and not self.booting:
                raise DeviceReset(f"the tester restarted or halted: {line}")
            lines.append(line)
        return lines

    def wait(self, pattern, timeout, on_line=None):
        """The first match of `pattern` in a new line, or None."""
        end = self.link.now() + timeout
        found = None
        while found is None and self.link.now() < end:
            for line in self.poll():
                if on_line:
                    on_line(line)
                found = found or re.search(pattern, line)
        return found

    def pause(self, seconds):
        end = self.link.now() + seconds
        while self.link.now() < end:
            self.poll()

    def send(self, cmd, quiet=False):
        self.poll()              # what is pending belongs to the past
        if not quiet:
            self._record(">", cmd)
        self.link.write(cmd.encode() + b"\r")

    # -- readings

    def meter(self):
        """(mV, mA), or None without a fresh reading."""
        self.send("c", quiet=True)
        m = self.wait(CAL_RE, 1.0)
        return parse_meter(m) if m else None

    def wait_vbus(self, lo, hi, timeout):
        """Two readings in a row inside lo..hi; the last one, or None."""
        end = self.link.now() + timeout
        hits = 0
        while self.link.now() < end:
            r = self.meter()
            hits = hits + 1 if r and lo <= r[0] <= hi else 0
            if hits == 2:
                return r
            self.pause(SAMPLE_S)
        return None

    def offer(self):
        """The charger's PD objects as raw words; [] if none was heard."""
        self.send("q")
        raw = {}

        def take(line):
            # One read can hold the whole answer: collect it in one pass.
            if m := re.match(r"\[pd\] count=(\d+)", line):
                raw["count"] = int(m[1])
            elif m := re.fullmatch(r"p(\d)=([0-9a-f]{8})", line):
                raw[int(m[1])] = int(m[2], 16)

        self.wait(r"^p7=", 2.0, take)
        return [raw[i] for i in range(1, raw.get("count", 0) + 1) if raw.get(i)]

    def reboot(self):
        """The known start state: no trigger, no contract, listening."""
        self.booting = True
        try:
            self.send("reboot")
            try:
                self.wait(r"\[app\] reboot", 2.0)
            except DeviceReset:
                pass             # the port may vanish before the line is read
            self.link.close()
            self.link.sleep(1.5)
            self.buf = b""
            self.link.open()
            # The heartbeat comes after the replayed boot log; its tick
            # (~12 ms each) proves the tester really restarted.
            m = self.wait(r"\[diag (\S+)\] t=(\d+)", 20.0)
            if not m:
                raise Abort("no [diag] line after the reboot (is this the FNB58 console?)")
            if int(m[2]) > 4000:
                raise Abort("the tester did not reboot")
            return m[1]
        finally:
            self.booting = False


# --- the charger's PD offer ----------------------------------------------


def decode_pdo(raw):
    """As trigger-core/src/apdo.rs does."""
    kind = raw >> 28
    if raw and kind <= 3:
        return {"kind": "fixed", "min": ((raw >> 10) & 0x3FF) * 50,
                "max": ((raw >> 10) & 0x3FF) * 50, "ma": (raw & 0x3FF) * 10}
    if kind == 0b1100:
        return {"kind": "pps", "min": ((raw >> 8) & 0xFF) * 100,
                "max": ((raw >> 17) & 0xFF) * 100, "ma": (raw & 0x7F) * 50}
    if kind == 0b1110:
        ma15, ma20 = ((raw >> 10) & 0x3FF) * 10, (raw & 0x3FF) * 10
        if 0 < ma15 <= 5000 and ma20 <= 5000:
            return {"kind": "avs", "min": 9000, "max": 20000 if ma20 else 15000,
                    "ma": ma15}
    return {"kind": "other", "min": 0, "max": 0, "ma": 0}


def fixed_points(pdos, max_mv):
    # The console's P<mV> knows the first six objects only (CAPS_MV).
    mvs = {p["min"] for p in pdos[:6] if p["kind"] == "fixed"}
    return [mv for mv in PD_TARGETS if mv in mvs and mv <= max_mv]


def range_points(pdos, kind, step, floor, max_mv):
    """Bottom, middle and top of every advertised range, ascending."""
    points = set()
    for p in pdos:
        if p["kind"] != kind:
            continue
        lo, hi = max(p["min"], floor), min(p["max"], max_mv)
        if lo > hi:
            continue
        lo = -(-lo // step) * step
        points |= {lo, (lo + hi) // 2 // step * step, hi // step * step}
    return sorted(points)


# --- the protocols -------------------------------------------------------

# What a console line means for the running request.
OK = "ok"                    # confirmed: now measure
MAYBE = "maybe"              # the firmware saw no change: the meter decides
LEVEL = "level"              # this voltage is not offered
ABSENT = "absent"            # the charger does not speak the protocol
BAD = "bad"                  # refused, wire damage, ...
BROKEN = "broken"            # the test could not run
RESET = "reset"              # the tester restarted or left the USB

COMMON = [
    (r"\[qc\] blocked vbus=.*pd_idle=0", BROKEN, "a PD contract or a PD device blocks the D+/D- triggers"),
    (r"\[qc\] blocked vbus=", BROKEN, "VBUS was not at 5 V"),
    (r"\[pd\] refused: passthrough", BROKEN, "PD passthrough is on (SETTINGS > PD PASSTHROUGH)"),
    (r"\[qc\] .*fail (NODCP|NOENTRY)", ABSENT, "no Quick Charge entry: D- never answered"),
]
FOLLOW = r"follow: output followed( late)?$"
IGNORED = r"follow: output ignored$"


class Protocol:
    def __init__(self, key, name, cmd, stop, rules, points, timeout=12.0,
                 ignored=(FAIL, "accepted, but the output did not move")):
        self.key, self.name = key, name
        self.cmd, self.stop = cmd, stop
        self.rules = COMMON + rules
        self.points = points         # list, or f(run, seen lines) -> list
        self.timeout = timeout
        self.ignored = ignored


def mv_cmd(letter):
    return lambda mv: f"{letter}{mv}"


def volt_cmd(letter):
    return lambda mv: f"{letter}{mv // 1000}"


def advertised(first, pattern, step, skip=()):
    """`first`, then the bottom and top of the range the charger reports
    while the first request runs."""
    def points(run, seen):
        if seen is None:
            return [min(first, run.max_mv)]
        ranges = [(int(m[1]), int(m[2])) for m in (re.search(pattern, s) for s in seen) if m]
        ranges = [r for r in ranges if r[1]]
        if not ranges:
            return []
        lo = -(-min(r[0] for r in ranges) // step) * step
        hi = min(max(r[1] for r in ranges), run.max_mv) // step * step
        while lo in skip:
            lo += step
        return [mv for mv in (lo, hi) if lo <= hi and mv != min(first, run.max_mv)]
    return points


def wire_rules(tag):
    return [
        (rf"^{tag} {FOLLOW}", OK, ""),
        (rf"^{tag} {IGNORED}", MAYBE, ""),
        (rf"^{tag} fail NOT OFFERED", LEVEL, "not offered by the adapter"),
        (rf"^{tag} fail (SILENT|NOT FCP|NO SCP/FCP)", ABSENT, "the adapter does not answer"),
        (rf"^{tag} fail (.*?)( err=|$)", BAD, "failed"),
        (rf"^{tag} retarget refused", BAD, "retarget refused"),
        (r"^\[sw\] promote fail", BAD, "D+/D- levels wrong after the entry"),
    ]


PD_RULES = [
    (r"\[pd\] request declined (\S+)", BAD, "the charger declined the request"),
    (r"\[pd\] fixed: not offered", BROKEN, "the tester no longer lists this voltage"),
    (r"\[pd\] (arm: not offered|avs: no range|pps: no range)", BROKEN, "the tester no longer lists this voltage"),
    (r"\[pd\] boot .*(not offered|refused): 5V", BAD, "refused by the PD engine"),
    (r"\[pd\] arm refused", BAD, "refused by the PD engine"),
    (r"\[pd\] restart FAIL", BAD, "the PD session could not be started"),
    (r"\[pd\] no bus", BROKEN, "the PD chip does not answer"),
]


def pd_offer_points(pick):
    return lambda run, seen: pick(run.pdos, run.max_mv) if seen is None else []


def legacy(*mvs):
    return lambda run, seen: [mv for mv in mvs if mv <= run.max_mv] if seen is None else []


PROTOCOLS = [
    Protocol("qc2", "Qualcomm QC 2.0", volt_cmd("Q"), "Q5", [
        (rf"^\[qc\] {FOLLOW}", OK, ""),
        (rf"^\[qc\] {IGNORED}", MAYBE, ""),
    ], legacy(9000, 12000, 20000), ignored=(UNSUPPORTED, "the output ignores this level")),
    Protocol("qc3", "Qualcomm QC 3.0", mv_cmd("C"), "Q5", [
        (r"^\[qc3\] verify ok", OK, ""),
        (r"^\[qc3\] verify limit", LEVEL, "the output stopped short of the target"),
        (r"^\[qc3\] verify exhausted", BAD, "still off after 5 corrective pulses"),
    ], legacy(6000, 9000, 12000, 20000, 3600), timeout=25.0),
    Protocol("afc", "Samsung AFC", volt_cmd("A"), "A5", [
        (rf"^\[afc\] {FOLLOW}", OK, ""),
        (rf"^\[afc\] {IGNORED}", MAYBE, ""),
        (r"^\[afc\] fail (NOT OFFERED|REFUSED)", LEVEL, "not offered by the adapter"),
        (r"^\[afc\] fail SILENT", ABSENT, "the adapter does not answer"),
        (r"^\[afc\] fail (.*)", BAD, "failed"),
        (r"^\[afc\] retarget refused", BAD, "retarget refused"),
        (r"^\[afc\] promote fail", BAD, "D+/D- levels wrong after the entry"),
    ], legacy(9000, 12000)),
    Protocol("fcp", "Huawei FCP", volt_cmd("F"), "F5", wire_rules(r"\[fcp\]"),
             legacy(9000, 12000)),
    Protocol("scp", "Huawei SCP", mv_cmd("S"), "S5000", [
        (r"^\[scp\] no SCP", ABSENT, "no SCP: the adapter only speaks FCP, or nothing"),
        *wire_rules(r"\[scp\]"),
    ], advertised(9000, r"^\[scp\] type0=.* mV=(\d+)-(\d+)", 100, skip=(5000,))),
    Protocol("ufcs", "UFCS", mv_cmd("U"), "U0", [
        (r"^\[ufcs\] verify set=.* ok$", OK, ""),
        (r"^\[ufcs\] verify set=.*MISMATCH", MAYBE, ""),
        (r"^\[ufcs\] not offered", LEVEL, "outside every advertised mode"),
        (r"^\[ufcs\] refused REQUEST", BAD, "refused by the charger"),
        (r"^\[ufcs\] fail (NO HANDSHAKE|SHORTED)", ABSENT, "no UFCS handshake"),
        (r"^\[ufcs\] fail (.*)", BAD, "failed"),
    ], advertised(9000, r"^\[ufcs\] cap \d+: (\d+)-(\d+)mV", 100)),
    Protocol("pd", "USB PD fixed", mv_cmd("P"), "P5000", PD_RULES,
             pd_offer_points(fixed_points), timeout=15.0),
    Protocol("pps", "USB PD PPS", mv_cmd("W"), "P5000", PD_RULES,
             pd_offer_points(lambda p, m: range_points(p, "pps", 20, 3300, m)), timeout=15.0),
    Protocol("avs", "USB PD SPR AVS", mv_cmd("V"), "P5000", PD_RULES,
             pd_offer_points(lambda p, m: range_points(p, "avs", 100, 9000, m)), timeout=15.0),
]
PD_KEYS = ("pd", "pps", "avs")


# --- the run -------------------------------------------------------------


class Run:
    def __init__(self, tester, hold_s=3.0, max_mv=20000, allow_load=False,
                 only=None, say=print):
        self.t = tester
        self.hold_s, self.max_mv, self.allow_load = hold_s, max_mv, allow_load
        self.only = only
        self.say = say
        self.pdos, self.raw = [], []
        self.build = ""
        self.idle = None
        self.pd_mv = 0               # PD contract in force, 0 = no session
        self.touched = False         # a trigger was started
        self.legacy_ran = False      # a D+/D- protocol ran since the reboot
        self.dead = None             # why the rest of the run is impossible

    # -- one voltage

    def point(self, proto, mv):
        t = self.t
        cmd = proto.cmd(mv)
        seen = []
        rules = proto.rules
        if proto.key in PD_KEYS:
            # The PS_RDY line only prints when the voltage changes.
            ok = r"\[pd\] arm ok" if mv == self.pd_mv else rf"\[pd\] psrdy v={mv}mV"
            rules = rules + [(ok, OK, "")]
        res = {"set_mv": mv, "command": cmd, "verdict": ERROR, "reason": "",
               "reply_s": None, "vbus_mv": None, "vbus_min": None,
               "vbus_max": None, "current_ma": None, "tolerance_mv": tolerance(mv)}
        first_log = len(t.log)
        hit = []

        def judge(line):
            seen.append(line)
            for pattern, kind, why in rules:
                m = None if hit else re.search(pattern, line)
                if m:
                    hit.append((kind, why, line, t.link.now()))

        t.send(cmd)
        start = t.link.now()
        try:
            # The console echoes each byte after a space, before anything else.
            if not t.wait(re.escape("[flash] cmd: " + " ".join(cmd)) + "$", 2.0, judge):
                res["reason"] = "the tester did not echo the command"
                return res, seen, None
            while not hit and t.link.now() - start < proto.timeout:
                for line in t.poll():
                    judge(line)
            if not hit:
                res["reason"] = f"no verdict within {proto.timeout:.0f} s"
                return res, seen, None
            kind, why, line, when = hit[0]
            res["reply_s"] = round(when - start, 2)
            if kind in (OK, MAYBE):
                if proto.key in PD_KEYS:
                    self.pd_mv = mv
                self.measure(res, mv, proto, kind)
            else:
                res["verdict"] = {LEVEL: UNSUPPORTED, ABSENT: UNSUPPORTED,
                                  BAD: FAIL, BROKEN: ERROR}[kind]
                res["reason"] = f"{why}: {line}"
            return res, seen, kind
        except DeviceReset as e:
            res["verdict"], res["reason"] = ERROR, str(e)
            return res, seen, RESET
        finally:
            res["log"] = [list(e) for e in t.log[first_log:]]

    def measure(self, res, mv, proto, kind):
        """VBUS must reach the tolerance and stay in it for the hold time."""
        t, tol = self.t, tolerance(mv)
        reached = t.wait_vbus(mv - tol, mv + tol, SETTLE_S)
        samples = []
        end = t.link.now() + (self.hold_s if reached else SAMPLE_S * 4)
        while t.link.now() < end:
            r = t.meter()
            if r:
                samples.append(r)
            t.pause(SAMPLE_S)
        if not samples:
            res["reason"] = "no fresh meter reading"
            return
        volts = sorted(s[0] for s in samples)
        res["vbus_mv"] = volts[len(volts) // 2]
        res["vbus_min"], res["vbus_max"] = volts[0], volts[-1]
        res["current_ma"] = max((s[1] for s in samples), key=abs)
        if reached and all(abs(v - mv) <= tol for v in volts):
            res["verdict"] = PASS
        elif kind == MAYBE:
            res["verdict"], res["reason"] = proto.ignored
        elif reached:
            res["verdict"] = FAIL
            res["reason"] = f"VBUS left the +/-{tol} mV window during the hold"
        else:
            res["verdict"] = FAIL
            res["reason"] = f"confirmed, but VBUS is not within +/-{tol} mV"

    # -- one protocol

    def protocol(self, proto):
        out = {"key": proto.key, "name": proto.name, "points": [], "note": "",
               "checks": []}
        if proto.key in PD_KEYS:
            if not self.pdos:
                out["note"] = "The charger sent no USB PD offer."
            elif self.pd_mv == 0 and not self.fresh_offer():
                # No session yet: the listener must hold an offer again (a
                # D+/D- protocol may have cut VBUS, which clears it).
                out["note"] = "The PD offer heard at the start is gone."
                out["verdict"] = ERROR
                return out
        todo = sorted(proto.points(self, None), key=low_last)
        if not todo and not out["note"]:
            out["note"] = f"Nothing to request at or below {self.max_mv} mV in the charger's offer."
        asked_range = False
        kind = error = None
        dropped = False              # the last point failed below 5 V
        listed = set()               # FCP: the voltages the adapter reported
        while todo:
            mv = todo.pop(0)
            res, seen, kind = self.point(proto, mv)
            for line in seen:
                if m := re.match(r"\[fcp\] listed mV=([\d ]+)", line):
                    listed = {int(v) for v in m[1].split()} - {0}
            if listed and mv not in listed and "retarget refused" in res["reason"]:
                # The firmware words "not offered" and "busy" the same.
                res["verdict"] = UNSUPPORTED
                res["reason"] = ("not offered by the adapter, which lists "
                                 + ", ".join(f"{v} mV" for v in sorted(listed)))
            # Out of the adapter's SCP range the firmware sets the nearest end.
            clamped = next((int(m[1]) for m in (re.match(r"\[scp\] set mV=(\d+)", s)
                                                for s in seen) if m and int(m[1]) != mv), None)
            if clamped:
                res["verdict"] = UNSUPPORTED
                res["reason"] = f"outside the adapter's range, the tester set {clamped} mV"
            out["points"].append(res)
            self.say(f"  {res['command']:<7} {res['verdict']:<14}"
                     + (f" {res['vbus_mv']} mV" if res["vbus_mv"] is not None else "")
                     + (f"  {res['reason']}" if res["reason"] else ""))
            dropped = mv < LOW_MV and kind != RESET and res["verdict"] in (FAIL, ERROR)
            if dropped and todo:
                self.restore(proto, True)
                if not self.dead and (proto.key not in PD_KEYS or self.hear_offer()):
                    continue
                kind = None
            if kind in (ABSENT, BROKEN, RESET, None):
                if todo:
                    out["note"] = (f"{len(todo)} more set point(s) not tried: "
                                   + ", ".join(f"{v} mV" for v in todo))
                break
            if not asked_range:
                asked_range = True
                todo = sorted(todo + proto.points(self, seen), key=low_last)
            if clamped and todo:
                # The range end is set already: request it from a new entry.
                self.legacy_ran = True
                if (error := self.restore(proto, False)) or self.dead:
                    break
        if out["points"] and not error:      # an error has rebooted it already
            # No verdict at all: the state is unknown, so reboot as well.
            self.legacy_ran |= proto.key not in PD_KEYS
            error = self.restore(proto, dropped or kind in (RESET, None))
        if error:
            out["points"].append({
                "set_mv": 5000, "command": proto.stop, "verdict": ERROR, "reason": error,
                "reply_s": None, "vbus_mv": None, "vbus_min": None, "vbus_max": None,
                "current_ma": None, "tolerance_mv": tolerance(5000), "log": []})
            self.say(f"  {proto.stop:<7} {ERROR}  {error}")
        verdicts = {p["verdict"] for p in out["points"]}
        if (proto.key == "qc3" and not error and len(out["points"]) > 1
                and verdicts == {UNSUPPORTED}):
            verdicts.add(self.check_deaf_qc3(proto, out))
        out["verdict"] = next((v for v in (ERROR, FAIL, PASS) if v in verdicts), UNSUPPORTED)
        return out

    def check_deaf_qc3(self, proto, out):
        """Quick Charge entered, but no QC 3.0 step followed: a charger with
        only QC 2.0, or a missed entry? Bench, 2026-12-25: a Tech-Protect
        100W did this in 2 of 6 first runs after plugging in, never later.
        Tries 6 V again from a new entry, then after a tester reboot."""
        out["note"] = ("The charger entered Quick Charge but followed no QC 3.0 step, also not "
                       "from a new entry and after a tester reboot: it seems to have QC 2.0 only.")
        verdict = UNSUPPORTED
        for what in ("a new QC 3.0 entry", "a tester reboot"):
            try:
                if what == "a tester reboot":
                    self.start()
                res, _, kind = self.point(proto, 6000)
            except (Abort, DeviceReset) as e:
                self.dead = str(e)
                out["note"] = f"The QC 3.0 check could not finish: {e}"
                verdict = ERROR
                break
            out["checks"].append({**res, "after": what})
            self.legacy_ran = True
            error = self.restore(proto, kind in (RESET, None))
            if res["verdict"] == PASS:
                out["note"] = (f"The charger ignored every QC 3.0 step at first, but follows them after "
                               f"{what}. It has QC 3.0; the first entry did not work.")
                verdict = FAIL
                break
            if error or res["verdict"] != UNSUPPORTED:
                out["note"] = f"The QC 3.0 check could not finish: {error or res['reason']}"
                verdict = ERROR
                break
        self.say(f"  NOTE: {out['note']}")
        return verdict

    def restore(self, proto, reset):
        """Back to 5 V. Returns what went wrong, or None. A tester that does
        not come back is rebooted, so the next protocol starts clean."""
        t = self.t
        error = None
        try:
            if not reset:
                t.send(proto.stop)
                if proto.key in PD_KEYS:
                    if self.pd_mv != 5000:
                        t.wait(r"\[pd\] psrdy v=5000mV", 3.0)  # VBUS decides below
                    self.pd_mv = 5000
                elif not t.wait(r"\[qc\] lines released|\[qc\] off: released"
                                r"|\[ufcs\] after exit", STOP_S):
                    error = "the trigger did not stop"
                if not error and not t.wait_vbus(4500, 5500, RECOVER_5V_S):
                    error = "VBUS did not return to 5 V"
                if not error:
                    t.pause(REST_S)
                    return None
        except DeviceReset as e:
            error = str(e)
        try:
            self.start()
        except (Abort, DeviceReset) as e:
            self.dead = str(e)
        return error

    # -- all of it

    def start(self):
        self.build = self.t.reboot()
        self.pd_mv = 0
        self.legacy_ran = False
        self.idle = self.t.wait_vbus(4500, 5500, OFFER_S)
        if not self.idle:
            raise Abort("VBUS is not at 5 V: is a charger connected to the tester?")

    def fresh_offer(self):
        """An offer from a charger that no D+/D- protocol has touched."""
        if self.legacy_ran:
            self.say("  (rebooting the tester before USB PD)")
            self.start()
        return self.hear_offer()

    def hear_offer(self):
        """Wait for the charger's PD offer; False if none is heard. An offer
        shorter than an earlier one gets the same time to grow back (bench: a
        Votme 30W leaves out PPS for ~1.5 s after it dropped out)."""
        end = self.t.link.now() + OFFER_S
        while len(raw := self.t.offer()) < max(1, len(self.raw)):
            if self.t.link.now() > end:
                if raw:
                    break
                return False
            self.t.pause(1.0)
        self.raw, self.pdos = raw, [decode_pdo(r) for r in raw]
        return True

    def all(self):
        self.say("Rebooting the tester for a known start state ...")
        self.start()
        if abs(self.idle[1]) > LOAD_MA and not self.allow_load:
            raise Abort(f"{self.idle[1]} mA flows at 5 V: unplug the device from the output "
                        "(the test goes up to 20 V), or pass --allow-load for a test load "
                        "that takes the voltage")
        self.hear_offer()
        self.say(f"Firmware {self.build}, VBUS {self.idle[0]} mV, "
                 f"{len(self.pdos)} PD object(s) offered")
        results = []
        for proto in PROTOCOLS:
            if self.only and proto.key not in self.only:
                continue
            self.say(proto.name)
            self.touched = True
            if not self.dead:
                try:
                    results.append(self.protocol(proto))
                    continue
                except (Abort, DeviceReset) as e:   # between two set points
                    self.dead = str(e)
            results.append({"key": proto.key, "name": proto.name, "points": [],
                            "checks": [], "verdict": ERROR, "note": f"Not run: {self.dead}"})
        return results

    def emergency_stop(self):
        """Interrupted: no raised voltage is left behind."""
        if not self.touched:
            return
        try:
            self.t.reboot()
        except (Abort, DeviceReset):
            print("WARNING: could not reset the tester, check its output voltage", file=sys.stderr)


def compare(baseline, results):
    """Set points that passed in `baseline` and do not now. Protocols that
    this run did not select are left out."""
    now = {(p["key"], q["set_mv"]): q["verdict"] for p in results for q in p["points"]}
    ran = {p["key"] for p in results}
    return [{"protocol": p["name"], "set_mv": q["set_mv"],
             "now": now.get((p["key"], q["set_mv"]), "not requested")}
            for p in baseline["protocols"] if p["key"] in ran
            for q in p["points"]
            if q["verdict"] == PASS and now.get((p["key"], q["set_mv"])) != PASS]


# --- the report ----------------------------------------------------------

CSS = """
:root{color-scheme:light dark;--bg:#f6f7f9;--card:#fff;--fg:#1b1f24;--dim:#5b6570;--line:#d9dee4;
--pass:#17693a;--passbg:#dff3e6;--fail:#a31621;--failbg:#fbe0e2;--na:#4c5661;--nabg:#e7eaee;--err:#7d4a00;--errbg:#fdecc8}
@media (prefers-color-scheme:dark){:root{--bg:#14171b;--card:#1d2126;--fg:#e6e9ed;--dim:#9aa5b1;--line:#343b43;
--pass:#8fe0ae;--passbg:#153d26;--fail:#ffaab0;--failbg:#4c1a1f;--na:#c0c8d0;--nabg:#30373f;--err:#ffd58a;--errbg:#4a3208}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,"Segoe UI",sans-serif}
main{max-width:1040px;margin:0 auto;padding:32px 20px 64px}h1{font-size:26px;margin:0 0 4px}h2{font-size:18px;margin:0}
.dim{color:var(--dim)}section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:18px 20px;margin-top:18px}
.head{display:flex;gap:12px;align-items:center;justify-content:space-between}
.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;margin-top:10px;font-variant-numeric:tabular-nums}
th,td{text-align:left;padding:7px 12px 7px 0;border-bottom:1px solid var(--line);vertical-align:top}
th{font-weight:600;color:var(--dim);font-size:13px}td.n,th.n{text-align:right;white-space:nowrap}
tr:last-child td{border-bottom:0}.why{overflow-wrap:anywhere}
.v{display:inline-block;padding:1px 9px;border-radius:4px;font-size:13px;font-weight:600;white-space:nowrap}
.PASS{color:var(--pass);background:var(--passbg)}.FAIL{color:var(--fail);background:var(--failbg)}
.NOT{color:var(--na);background:var(--nabg)}.ERROR{color:var(--err);background:var(--errbg)}
details{margin-top:12px}summary{cursor:pointer;color:var(--dim)}
pre{overflow-x:auto;font:12.5px/1.5 Consolas,monospace;margin:8px 0 0}
a{color:inherit}
"""


def esc(x):
    return html.escape(str(x))


def badge(v):
    return f'<span class="v {v.split()[0]}">{esc(v)}</span>'


def volts(mv):
    return "" if mv is None else f"{mv / 1000:.3f}"


def table(head, rows):
    """head: names, a leading '>' = a number column."""
    num = [h.startswith(">") for h in head]
    cls = ['class="n"' if n else "" for n in num]
    out = "<tr>" + "".join(f"<th {c}>{esc(h.lstrip('>'))}</th>" for h, c in zip(head, cls)) + "</tr>"
    for row in rows:
        out += "<tr>" + "".join(f"<td {c}>{cell}</td>" for cell, c in zip(row, cls)) + "</tr>"
    return f'<div class="scroll"><table>{out}</table></div>'


def render(data):
    m = data["meta"]
    counts = {v: sum(q["verdict"] == v for p in data["protocols"] for q in p["points"])
              for v in (PASS, FAIL, UNSUPPORTED, ERROR)}
    parts = [f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FNB58 protocol test</title><style>{CSS}</style></head><body><main>
<h1>FNB58 protocol test</h1>
<div class="dim">{esc(m['date'])} &middot; charger: {esc(m['charger'] or 'not named')} &middot;
firmware {esc(m['firmware'])} &middot; {esc(m['port'])} &middot; hold {m['hold_s']:g} s &middot;
limit {m['max_mv'] / 1000:g} V &middot; took {m['duration_s']:.0f} s</div>"""]

    rows = [[f'<a href="#{p["key"]}">{esc(p["name"])}</a>', badge(p["verdict"]),
             sum(q["verdict"] == PASS for q in p["points"]), len(p["points"]),
             esc(", ".join(f"{q['set_mv'] / 1000:g} V" for q in p["points"]
                           if q["verdict"] == PASS) or "-")]
            for p in data["protocols"]]
    parts.append('<section><div class="head"><h2>Result</h2><div>'
                 + " ".join(f"{badge(v)} {n}" for v, n in counts.items() if n) + "</div></div>"
                 + table(["Protocol", "Verdict", ">Passed", ">Tried", "Voltages that passed"], rows)
                 + "</section>")

    if data["regressions"] is not None:
        reg = data["regressions"]
        body = (table(["Protocol", ">Set V", "Now"],
                      [[esc(r["protocol"]), f"{r['set_mv'] / 1000:g}", esc(r["now"])] for r in reg])
                if reg else "<p>Every set point that passed in the baseline still passes.</p>")
        parts.append(f"<section><h2>Regressions against {esc(m['baseline'])}</h2>{body}</section>")

    if data["offer"]:
        names = {"fixed": "Fixed", "pps": "PPS", "avs": "SPR AVS", "other": "Other"}
        rows = []
        for i, o in enumerate(data["offer"], 1):
            rng = f"{o['min'] / 1000:g}" + (f" - {o['max'] / 1000:g}" if o["max"] != o["min"] else "")
            rows.append([i, names[o["kind"]], rng, f"{o['ma'] / 1000:g}", f"<code>{o['raw']}</code>"])
        parts.append("<section><h2>The charger's USB PD offer</h2>"
                     + table([">#", "Type", ">V", ">Max A", "Raw object"], rows) + "</section>")

    for p in data["protocols"]:
        parts.append(f'<section id="{p["key"]}"><div class="head"><h2>{esc(p["name"])}</h2>'
                     f'{badge(p["verdict"])}</div>')
        if p["note"]:
            parts.append(f"<p>{esc(p['note'])}</p>")
        if p["points"]:
            rows = []
            for q in p["points"]:
                got = q["vbus_mv"] is not None
                rows.append([
                    f"{q['set_mv'] / 1000:g}", f"<code>{esc(q['command'])}</code>", badge(q["verdict"]),
                    volts(q["vbus_mv"]),
                    f"{q['vbus_mv'] - q['set_mv']:+d}" if got else "",
                    f"{volts(q['vbus_min'])} - {volts(q['vbus_max'])}" if got else "",
                    "" if q["reply_s"] is None else f"{q['reply_s']:.2f}",
                    f'<span class="why">{esc(q["reason"])}</span>'])
            parts.append(table([">Set V", "Command", "Verdict", ">Measured V", ">Error mV",
                                ">Min - max V", ">Reply s", "Reason"], rows))
            log = "\n".join(f"{t:8.2f} {d} {line}" for q in p["points"] + p["checks"] for t, d, line in q["log"])
            if log:
                parts.append(f"<details><summary>Console log</summary><pre>{esc(log)}</pre></details>")
        parts.append("</section>")

    parts.append(f"""<section><h2>How to read this</h2><p><b>PASS</b>: the firmware confirmed the request
and every VBUS reading of the hold time was within 5% of the set voltage (at least 300 mV), the firmware's own window.
<b>FAIL</b>: the protocol answered, but the voltage was refused or is wrong.
<b>NOT SUPPORTED</b>: the charger does not answer the protocol or does not offer the voltage; without a baseline this can also hide
a firmware fault. <b>ERROR</b>: the test could not run.</p></section></main></body></html>""")
    return "".join(parts)


# --- main ----------------------------------------------------------------


def execute(link, args):
    """Run the test on `link`; returns the exit code."""
    baseline = json.loads(Path(args.baseline).read_text("utf-8")) if args.baseline else None
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    link.open()
    tester = Tester(link)
    run = Run(tester, args.hold, args.max_mv, args.allow_load, args.only)
    started = link.now()
    try:
        results = run.all()
    except BaseException:
        run.emergency_stop()
        raise
    else:
        if run.dead:
            run.emergency_stop()
    finally:
        link.close()

    regressions = compare(baseline, results) if baseline else None
    data = {
        "meta": {"date": datetime.now().strftime("%Y-%m-%d %H:%M"), "charger": args.charger,
                 "firmware": run.build, "port": link.port, "hold_s": args.hold,
                 "max_mv": args.max_mv, "duration_s": round(link.now() - started, 1),
                 "baseline": args.baseline or ""},
        "offer": [{**o, "raw": f"{r:08x}"} for o, r in zip(run.pdos, run.raw)],
        "protocols": results,
        "regressions": regressions,
    }
    (out / "results.json").write_text(json.dumps(data, indent=1), "utf-8")
    (out / "report.html").write_text(render(data), "utf-8")
    for r in regressions or []:
        print(f"REGRESSION {r['protocol']} {r['set_mv']} mV: passed before, now {r['now']}")
    print(f"Report: {(out / 'report.html').resolve()}")
    bad = any(p["verdict"] in (FAIL, ERROR) for p in results)
    return 1 if bad or regressions else 0


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port, e.g. COM6 (default: found by USB id)")
    ap.add_argument("--charger", default="", help="charger name for the report")
    ap.add_argument("--out", default="protocol-report", help="output folder")
    ap.add_argument("--only", type=lambda s: s.lower().split(","),
                    help="comma list of: " + ",".join(p.key for p in PROTOCOLS))
    ap.add_argument("--max-mv", type=int, default=20000, help="never request more than this")
    ap.add_argument("--hold", type=float, default=3.0,
                    help="seconds each voltage must hold (SCP's watchdog is 2 s)")
    ap.add_argument("--allow-load", action="store_true", help="run with a load on the output")
    ap.add_argument("--baseline", help="results.json of an earlier run of the same charger")
    args = ap.parse_args(argv)
    unknown = set(args.only or ()) - {p.key for p in PROTOCOLS}
    if unknown:
        ap.error("unknown protocol: " + ", ".join(sorted(unknown)))
    if not 5000 <= args.max_mv <= 20000:
        ap.error("--max-mv must be 5000..20000")
    return args


def main():
    args = parse_args()
    try:
        return execute(SerialLink(args.port or find_port()), args)
    except (Abort, DeviceReset) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("Interrupted; the tester was reset to 5 V.", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
