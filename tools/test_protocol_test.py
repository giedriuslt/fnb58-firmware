#!/usr/bin/env python3
"""Host test of fnb58-protocol-test.py against a simulated tester.

The simulator answers with the console lines the firmware prints (copied from
firmware/src/qc_task.rs, pd_task.rs) on a virtual clock, so no hardware is
needed and the whole file runs in seconds:  python tools/test_protocol_test.py
"""

import importlib.util
import json
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    "protocol_test", Path(__file__).with_name("fnb58-protocol-test.py"))
pt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pt)


def fixed(mv, ma):
    return (mv // 50) << 10 | ma // 10


def pps(lo, hi, ma):
    return 0xC0000000 | (hi // 100) << 17 | (lo // 100) << 8 | ma // 50


FULL = {
    "pdos": [fixed(5000, 3000) | 0x08000000, fixed(9000, 3000), fixed(12000, 3000),
             fixed(15000, 3000), fixed(20000, 5000),
             0xE0000000 | 300 << 10 | 500, pps(3300, 11000, 3000)],
    "qc2": [9000, 12000], "qc3": 12000, "afc": [9000], "fcp": [9000, 12000],
    "scp": (5500, 10000), "ufcs": [(3400, 5000), (5000, 11000), (11000, 20000)],
}


class SimLink:
    """The tester and a charger, in virtual time."""

    def __init__(self, charger, **faults):
        self.c, self.f = charger, faults
        self.port = "SIMULATED"
        self.t = 0.0
        self.sent = []
        self.cold()

    def cold(self):
        self.queue = []              # (time, bytes)
        self.vbus, self.ramp = 5060, []
        self.mode = None             # the D+/D- protocol that is entered
        self.contract = 0
        self.pd_locked = False
        if self.f.get("qc3_deaf") == "reboot" and "C6000" in self.sent:
            self.f["qc3_deaf"] = False
        self.entries = 0
        self.offer_at = self.t + 3.5
        self.closed = False

    # link interface
    def now(self):
        return self.t

    def open(self, timeout=20.0):
        if self.f.get("never_back") and self.sent:
            raise pt.Abort("cannot open SIMULATED")
        self.say(0.1, "[log] boot ring sent drop=0", "[boot] rst=05 loop start",
                 "[boot] last stage=1 boots=3 dt1rb=0003 dt2=0000")
        self.say(1.0, "[diag r339] t=200 q=16 f=0 i=0 pd= ph=7 vb=5062 T=30.0")

    def close(self):
        self.last_vbus = self.vbus
        self.cold()

    def sleep(self, s):
        self.t += s

    def read(self):
        self.t += 0.05
        while self.ramp and self.ramp[0][0] <= self.t:
            self.vbus = self.ramp.pop(0)[1]
        due = [b for at, b in self.queue if at <= self.t]
        self.queue = [(at, b) for at, b in self.queue if at > self.t]
        return b"".join(due)

    def say(self, delay, *lines):
        self.queue += [(self.t + delay, line.encode() + b"\r\n") for line in lines]
        self.queue.sort(key=lambda e: e[0])

    def go(self, mv, delay):
        self.ramp = [(self.t + delay, mv)]

    def write(self, data):
        cmd = data.decode().strip()
        self.say(0.01, "[flash] cmd: " + " ".join(cmd))
        if cmd == "c":
            raw = self.vbus * 1000 // 1250
            self.say(0.02, f"[cal] z=0 c=0 v=0 zv=0 raw={raw}/{self.f.get('load', 0) * 4} f=1")
            return
        self.sent.append(cmd)
        if cmd == self.f.get("reset_on"):
            self.f.pop("reset_on")
            self.say(0.5, "[boot] rst=05 loop start")
        elif cmd == "reboot":
            self.say(0.02, "[app] reboot")
        elif cmd == "q":
            heard = self.c["pdos"] if self.t >= self.offer_at else []
            if self.f.get("offer_grows") and self.sent.count("reboot") > 1 and self.t < self.offer_at + 1.5:
                heard = heard[:5]
            raw = heard + [0] * (7 - len(heard))
            self.say(0.02, f"[pd] count={len(heard)} pps=1",
                     *(f"p{i}={r:08x}" for i, r in enumerate(raw, 1)))
        elif cmd[0] in "PWV":
            self.pd(cmd[0], int(cmd[1:]))
        else:
            self.legacy(cmd[0], int(cmd[1:]))

    def pd(self, kind, mv):
        if self.pd_locked or self.f.get("pd_dead"):
            self.say(1.5, "[pd] engine code=40 w=0 g=0 c=- r=- x=0 h=---- n=0 s=0 m=0 f=")
            return
        delay = 0.4 if self.contract else 1.8
        if mv == self.f.get("pd_reject"):
            self.say(delay, "[pd] arm ok", f"[pd] request declined reject req={mv}mV hdr=1a44")
            return
        self.say(delay, "[pd] arm ok")
        if mv != self.contract:
            self.say(delay + 0.1, f"[pd] psrdy v={mv}mV ma=3000")
        self.contract = mv
        self.go(self.f.get("pd_stuck", mv + 30), delay + 0.1)
        if mv < 5000 and self.f.get("low_drops"):    # and PD stays dead
            self.pd_locked = True
            self.go(5060, delay + 0.2)

    def stop(self):
        if not self.mode:
            self.say(0.05, "[qc] off: released (5v default)")
        elif self.mode == "U":
            self.say(0.2, "[ufcs] exit acked, lines released")
            self.say(1.5, "[ufcs] after exit vbus=5061mV min=12mV t=1300ms 5V ok")
        elif not self.f.get("stop_hangs"):
            self.say(0.2, "[qc] lines released")
        self.mode = None
        if not self.f.get("stop_hangs"):
            self.go(5060, 0.2)

    def fail(self, delay, *lines):
        self.mode = None
        self.go(5060, delay)
        self.say(delay, *lines)

    def legacy(self, k, v):
        if self.contract:
            self.say(0.05, "[qc] blocked vbus=5060mV pd_idle=0")
            return
        mv = v if k in "CSU" else v * 1000
        if mv == (0 if k == "U" else 5000):
            return self.stop()
        d = 0.3 if self.mode else 1.6
        self.entries += not self.mode
        self.mode = k
        c = self.c
        self.pd_locked |= k in "AFS" and bool(self.f.get("legacy_locks_pd"))
        if k != "U" and not c.get("dcp", True):
            return self.fail(1.3, "[qc] t=1300 fail NODCP dm=2690mV")
        if k == "Q":
            if mv in c["qc2"]:
                self.go(mv + 60, d + 0.1)
                self.say(d + 0.2, "[qc] follow: output followed")
            else:
                self.say(d + 0.6, "[qc] follow: output ignored")
        elif k == "C":
            to = min(mv, c["qc3"])
            self.go(to + 40, d + 0.5)
            if self.f.get("qc3_deaf") == "entry" and self.entries > 1:
                self.f["qc3_deaf"] = False
            if self.f.get("qc3_deaf"):
                to = 5090
            verdict = "ok" if to == mv else "limit"
            self.say(d + 1.5, f"[qc3] verify {verdict} vbus={to + 40}mV target={mv}mV n=0 bias=40mV")
        elif k == "A":
            if mv in c["afc"]:
                self.go(mv + 60, d + 0.2)
                self.say(d + 0.3, "[afc] adapter answered, req 9v sent", "[afc] follow: output followed")
            elif c["afc"]:
                self.fail(d, "[afc] fail NOT OFFERED")
            else:
                self.fail(d, "[afc] fail SILENT")
        elif k == "F":
            if not c["fcp"]:
                self.fail(d, "[fcp] fail SILENT err=TIMEOUT ok=0 gap=70 st=0 ping=0 rx_lo=1 rx_hi")
            elif d < 1 and mv not in c["fcp"]:
                self.mode = "F"
                self.say(0.05, "[fcp] retarget refused (busy/not offered) - ok again")
            elif mv in c["fcp"]:
                self.go(mv, d)
                self.say(d, f"[fcp] listed mV=5000 {' '.join(map(str, c['fcp']))} 0 max mW=18000")
                self.say(d + 0.2, f"[fcp] set mV={mv} mA=0", "[fcp] follow: output followed")
            else:
                self.fail(d, "[fcp] fail NOT OFFERED err=- ok=9")
        elif k == "S":
            if not c["scp"]:
                self.say(d, "[scp] no SCP (TIMEOUT) - trying FCP")
                return
            lo, hi = c["scp"]
            self.say(d, f"[scp] type0=188 type1=0 mV={lo}-{hi} mA=300-")
            if self.f.get("scp_readback"):
                self.fail(d + 0.1, "[scp] fail READBACK err=- ok=14 gap=70 st=0 ping=1 rx_lo=1 rx_h")
            elif lo <= mv <= hi:
                self.go(mv, d)
                self.say(d + 0.2, f"[scp] set mV={mv} mA=2000", "[scp] follow: output followed")
            else:
                near = min(max(mv, lo), hi)      # the firmware clamps
                self.go(near, d)
                self.say(d + 0.2, f"[scp] set mV={near} mA=2000", "[scp] follow: output followed")
        elif k == "U":
            if not c["ufcs"]:
                return self.fail(0.6, "[ufcs] fail NO HANDSHAKE (D+ never answered the D- pulses)")
            self.say(d, *(f"[ufcs] cap {i}: {lo}-{hi}mV 0-3000mA step 10mV/10mA"
                          for i, (lo, hi) in enumerate(c["ufcs"], 1)))
            self.go(mv, d)
            self.say(d + 0.5, f"[ufcs] verify set={mv}mV vbus={mv}mV ok")
            if mv < 5000 and self.f.get("low_drops"):
                self.go(30, d + 0.6)


def run(charger, argv=(), **faults):
    link = SimLink(charger, **faults)
    out = tempfile.mkdtemp()
    with redirect_stdout(StringIO()) as text, redirect_stderr(text):
        code = pt.execute(link, pt.parse_args(["SIM", "--out", out, *argv]))
    data = json.loads(Path(out, "results.json").read_text("utf-8"))
    page = Path(out, "report.html").read_text("utf-8")
    return code, data, page, link


def verdicts(data, key):
    p = next(p for p in data["protocols"] if p["key"] == key)
    return {q["set_mv"]: q["verdict"] for q in p["points"]}


P, F, N, E = pt.PASS, pt.FAIL, pt.UNSUPPORTED, pt.ERROR
NONE = {"pdos": [], "qc2": [], "qc3": 0, "afc": [], "fcp": [], "scp": None, "ufcs": [], "dcp": False}


class ProtocolTest(unittest.TestCase):
    def test_full_charger(self):
        code, data, page, link = run(FULL)
        self.assertEqual(code, 0)
        self.assertEqual([p["key"] for p in data["protocols"]],
                         ["qc2", "qc3", "afc", "fcp", "scp", "ufcs", "pd", "pps", "avs"])
        self.assertEqual(verdicts(data, "qc2"), {9000: P, 12000: P, 20000: N})
        self.assertEqual(verdicts(data, "qc3"), {6000: P, 9000: P, 12000: P, 20000: N, 3600: P})
        self.assertEqual(verdicts(data, "afc"), {9000: P, 12000: N})
        self.assertEqual(verdicts(data, "fcp"), {9000: P, 12000: P})
        self.assertEqual(verdicts(data, "scp"), {9000: P, 5500: P, 10000: P})
        self.assertEqual(verdicts(data, "ufcs"), {9000: P, 3400: P, 20000: P})
        self.assertEqual(verdicts(data, "pd"), dict.fromkeys((5000, 9000, 12000, 15000, 20000), P))
        self.assertEqual(verdicts(data, "pps"), {3300: P, 7140: P, 11000: P})
        self.assertEqual(verdicts(data, "avs"), {9000: P, 14500: P, 20000: P})
        self.assertIn("Console log", page)
        self.assertEqual(link.last_vbus, 5030)    # left at the 5 V contract

    def test_same_input_same_run(self):
        a, b = run(FULL), run(FULL)
        self.assertEqual(a[3].sent, b[3].sent)
        self.assertEqual(a[1]["protocols"], b[1]["protocols"])

    def test_charger_with_nothing(self):
        code, data, _, link = run(NONE)
        self.assertEqual(code, 0)
        self.assertEqual({p["verdict"] for p in data["protocols"]}, {N})
        self.assertFalse([c for c in link.sent if c[0] in "PWV"])
        self.assertEqual(verdicts(data, "qc2"), {9000: N})   # one entry failure is enough

    def test_voltage_limit(self):
        _, _, _, link = run(FULL, ["--max-mv", "9000"])
        asked = [int(c[1:]) * (1 if c[0] in "CSUPWV" else 1000)
                 for c in link.sent if c not in ("q", "reboot")]
        self.assertLessEqual(max(asked), 9000)

    def test_scp_readback_is_a_failure_and_the_range_is_still_tried(self):
        code, data, _, _ = run(FULL, ["--only", "scp"], scp_readback=True)
        self.assertEqual(code, 1)
        self.assertEqual(verdicts(data, "scp"), {9000: F, 5500: F, 10000: F})

    def test_scp_range_that_ends_below_the_first_request(self):
        # Bench, 2026-12-25: the SP 20W power bank offers SCP 3.4-5.5 V.
        code, data, _, link = run({**FULL, "scp": (3400, 5500)}, ["--only", "scp"])
        self.assertEqual((code, verdicts(data, "scp")), (0, {9000: N, 5500: P, 3400: P}))
        self.assertEqual([c for c in link.sent if c[0] == "S"],
                         ["S9000", "S5000", "S5500", "S3400", "S5000"])

    def test_scp_on_an_fcp_adapter(self):
        _, data, _, _ = run({**FULL, "scp": None}, ["--only", "scp"])
        self.assertEqual(verdicts(data, "scp"), {9000: N})

    def test_pd_reject_and_wrong_output(self):
        code, data, _, _ = run(FULL, ["--only", "pd"], pd_reject=12000)
        self.assertEqual((code, verdicts(data, "pd")[12000], verdicts(data, "pd")[15000]), (1, F, P))
        code, data, _, _ = run(FULL, ["--only", "pd"], pd_stuck=5060)
        self.assertEqual(verdicts(data, "pd"), {5000: P, 9000: F, 12000: F, 15000: F, 20000: F})

    def test_charger_that_locks_pd_after_a_wire_protocol(self):
        # Bench, 2026-12-25: the Novoo 100W ignores PD after AFC/FCP/SCP.
        code, data, _, link = run(FULL, legacy_locks_pd=True)
        self.assertEqual(code, 0)
        self.assertEqual(set(verdicts(data, "pd").values()), {P})
        self.assertEqual(link.sent.count("reboot"), 2)

    def test_qc3_that_never_moves(self):
        # QC 2.0 only: both extra checks fail too.
        code, data, _, link = run(FULL, ["--only", "qc3,afc"], qc3_deaf=True)
        q = data["protocols"][0]
        self.assertEqual((code, q["verdict"], len(q["checks"])), (0, N, 2))
        self.assertIn("QC 2.0 only", q["note"])
        self.assertEqual(verdicts(data, "afc")[9000], P)
        # Cured by a new entry / by a reboot: the charger does have QC 3.0.
        for cure, text, checks in (("entry", "a new QC 3.0 entry", 1), ("reboot", "a tester reboot", 2)):
            code, data, page, _ = run(FULL, ["--only", "qc3,afc"], qc3_deaf=cure)
            q = data["protocols"][0]
            self.assertEqual((code, q["verdict"], len(q["checks"])), (1, F, checks))
            self.assertIn(f"after {text}", page)
        self.assertEqual(run(FULL, ["--only", "qc3"])[1]["protocols"][0]["checks"], [])

    def test_below_5v_comes_last_in_each_protocol(self):
        _, _, _, link = run(FULL)
        asked = lambda k: [int(c[1:]) for c in link.sent if c[0] == k and c not in ("S5000", "U0")]
        self.assertEqual(asked("C"), [6000, 9000, 12000, 20000, 3600])
        self.assertEqual(asked("S"), [9000, 5500, 10000])
        self.assertEqual(asked("U"), [9000, 20000, 3400])
        self.assertEqual(asked("W"), [7140, 11000, 3300])

    def test_dropout_below_5v_spoils_nothing_else(self):
        # Bench, 2026-12-25: the Blue Star 60W resets or cuts VBUS below 5 V.
        pdos = FULL["pdos"][:5] + [FULL["pdos"][5], pps(3300, 5900, 3000)]
        code, data, _, _ = run({**FULL, "pdos": pdos}, low_drops=True)
        self.assertEqual(code, 1)
        self.assertEqual(verdicts(data, "ufcs"), {9000: P, 20000: P, 3400: F})
        self.assertEqual(set(verdicts(data, "pd").values()), {P})
        self.assertEqual(verdicts(data, "pps"), {5900: P, 4600: F, 3300: F})
        self.assertEqual(set(verdicts(data, "avs").values()), {P})

    def test_fcp_voltage_the_adapter_does_not_list(self):
        code, data, _, _ = run({**FULL, "fcp": [9000]}, ["--only", "fcp"])
        self.assertEqual((code, verdicts(data, "fcp")), (0, {9000: P, 12000: N}))

    def test_offer_that_is_short_at_first_after_a_reboot(self):
        # Bench, 2026-12-25: the Votme 30W sends PPS only in its second offer.
        code, data, _, _ = run(FULL, offer_grows=True)
        self.assertEqual((code, len(data["offer"])), (0, 7))
        self.assertEqual(set(verdicts(data, "pps").values()), {P})

    def test_dead_pd_is_an_error_in_every_pd_protocol(self):
        _, data, _, _ = run(FULL, ["--only", "pd,pps"], pd_dead=True)
        self.assertEqual((verdicts(data, "pd"), verdicts(data, "pps")), ({5000: E}, {7140: E}))

    def test_pps_first_after_boot(self):
        code, data, _, _ = run(FULL, ["--only", "pps,avs"])
        self.assertEqual(code, 0)
        self.assertEqual(verdicts(data, "pps"), {3300: P, 7140: P, 11000: P})

    def test_reset_in_the_middle_goes_on_with_the_next_protocol(self):
        code, data, page, link = run(FULL, reset_on="C9000")
        self.assertEqual(code, 1)
        self.assertEqual(verdicts(data, "qc3"), {6000: P, 9000: E})
        self.assertEqual(verdicts(data, "afc")[9000], P)
        self.assertEqual(link.sent.count("reboot"), 3)   # start, recovery, PD

    def test_trigger_that_does_not_stop(self):
        code, data, _, link = run(FULL, ["--only", "qc2,fcp"], stop_hangs=True)
        self.assertEqual(verdicts(data, "qc2")[5000], E)
        self.assertEqual(verdicts(data, "fcp")[9000], P)

    def test_tester_never_comes_back(self):
        link = SimLink(FULL, never_back=True)
        link.sent = []
        out = tempfile.mkdtemp()
        with redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            with self.assertRaises(pt.Abort):
                pt.execute(link, pt.parse_args(["SIM", "--out", out]))

    def test_load_is_refused(self):
        with self.assertRaisesRegex(pt.Abort, "unplug"):
            run(FULL, load=200)
        self.assertEqual(run(FULL, ["--allow-load", "--only", "qc2"], load=200)[0], 0)

    def test_baseline(self):
        out = tempfile.mkdtemp()
        base = Path(out, "base.json")
        base.write_text(json.dumps(run(FULL)[1]), "utf-8")
        self.assertEqual(run(FULL, ["--baseline", str(base)])[0], 0)
        # AFC gone silent alone is NOT SUPPORTED; the baseline exposes it.
        code, data, page, _ = run({**FULL, "afc": []}, ["--only", "afc", "--baseline", str(base)])
        self.assertEqual(code, 1)
        self.assertEqual([(r["protocol"], r["set_mv"]) for r in data["regressions"]],
                         [("Samsung AFC", 9000)])
        self.assertIn("Regressions", page)

    def test_meter_math_matches_the_firmware(self):
        # r326 boot log calibration: z=765 c=30629 v=6825 zv=3750
        m = pt.CAL_RE.search("[cal] z=765 c=30629 v=6825 zv=3750 raw=4060/65526 f=1")
        self.assertEqual(pt.parse_meter(m), (5105, -3))

    def test_report_escapes(self):
        _, _, page, _ = run(FULL, ["--only", "qc2", "--charger", "<b>x</b>"])
        self.assertNotIn("<b>x</b>", page)


if __name__ == "__main__":
    unittest.main()
