"""Gates V0-V5 as tests (python -m unittest). V0 and V5's export check need
a checkout of sim_project, our own simulation code, which is not public: set
SIM_PROJECT=/path/to/sim_project, else skipped."""
import json
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from gramian_workshop import gates  # noqa: E402
from gramian_workshop.arrange import Arrangement  # noqa: E402
from gramian_workshop.finger import Finger, all_fingers, load_record  # noqa: E402
from gramian_workshop.readout import soft_hold  # noqa: E402
from gramian_workshop.task import load_task  # noqa: E402
from gramian_workshop.turn import schedule  # noqa: E402

WM = os.environ.get("SIM_PROJECT")


class Gates(unittest.TestCase):
    @unittest.skipUnless(WM, "set SIM_PROJECT to compare against the source")
    def test_v0_vendored_identical(self):
        self.assertTrue(gates.v0(os.path.abspath(WM))["pass"])

    def test_v1_solver_vs_brute_force(self):
        self.assertTrue(gates.v1()["pass"])

    def test_v2_frames(self):
        self.assertTrue(gates.v2(load_task("cup_hold"))["pass"])

    def test_v3_v4_closure_and_symmetry(self):
        v3, v4 = gates.v3_v4(load_task("cup_hold"))
        self.assertTrue(v3["pass"])
        self.assertTrue(v4["pass"])

    def test_v5_provenance(self):
        wm = os.path.abspath(WM) if WM else None
        self.assertTrue(gates.v5(wm)["pass"])


class Q1Gates(unittest.TestCase):
    def test_q1_g1_reduction(self):
        self.assertTrue(gates.q1_g1(load_task("cup_hold"))["pass"])

    def test_q1_g2_g3_rigid_limit_and_closure(self):
        g2, g3 = gates.q1_g2_g3(load_task("cup_hold"))
        self.assertTrue(g2["pass"])
        self.assertTrue(g3["pass"])


class Smoke(unittest.TestCase):
    def test_template_record_loads_and_reads(self):
        f = Finger(load_record(os.path.join(ROOT, "examples",
                                            "template_actuator.json")))
        self.assertEqual(f.b_rule, "polarity")
        task = load_task("cup_hold")
        a = Arrangement(f, task, 3, "aimed", 0.0)
        c = a.cup
        r = soft_hold(c.points, c.normals, c.com, c.weight_demand(), c.mu,
                      c.L, a.B, a.F, a.D)
        self.assertEqual(r["reason"], "met")

    def test_schedule_counts(self):
        made = schedule(4, 0.82)
        self.assertEqual(sorted(set(made.sum(1))), [3, 4])

    def test_vendored_schema_unchanged(self):
        import hashlib
        import json
        with open(os.path.join(ROOT, "gramian_workshop", "vendor",
                               "SCHEMA_MANIFEST.json")) as f:
            man = json.load(f)
        for path, e in man.items():
            with open(os.path.join(ROOT, path), "rb") as f:
                self.assertEqual(hashlib.sha256(f.read()).hexdigest(),
                                 e["sha256"], path)

    def test_every_record_validates(self):
        from gramian_workshop.vendor import actuator_record as ar
        man = json.load(open(os.path.join(ROOT, "data", "records",
                                          "MANIFEST.json")))
        for e in man["records"].values():
            rec = ar.load(os.path.join(ROOT, "data", "records", e["file"]))
            self.assertEqual(ar.validate(rec)[0], [], e["file"])

    def test_every_record_loads(self):
        self.assertEqual(len(all_fingers()), 27)   # 22 + 5 published-data records imported 27 Oct


if __name__ == "__main__":
    unittest.main()
