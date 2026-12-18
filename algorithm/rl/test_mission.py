import math
import unittest
from mission import build_plan, Mission, Feedback, Skill
from comparison import traditional


class MissionTests(unittest.TestCase):
    CODE = "456+231+645+312"

    def test_plan(self):
        p = build_plan(self.CODE)
        self.assertEqual(len(p), 30)
        self.assertEqual(p[-1].kind, "return_start")
        self.assertEqual([(t.color, t.slot) for t in p if t.kind == "stack_storage"],
                         [(6, 1), (4, 2), (5, 3)])
        self.assertEqual(sum(t.kind in ("pick", "retrieve_rough") for t in p), 12)

    def test_invalid_qr(self):
        for code in ("123", "112+123+123+123", "123+124+123+123", "123+123+456+123"):
            with self.subTest(code=code), self.assertRaises(ValueError):
                build_plan(code)

    def test_completion(self):
        m = Mission("run", self.CODE)
        count = 0
        while m.current() is not None:
            self.assertTrue(m.submit(Feedback(m.current(), "succeeded", True)))
            count += 1
        self.assertEqual((m.state, m.step, count), ("succeeded", 30, 54))

    def test_no_advance_on_running(self):
        m = Mission("run", self.CODE)
        req = m.current()
        self.assertTrue(m.submit(Feedback(req, "running")))
        self.assertEqual(m.current(), req)

    def test_unconfirmed(self):
        m = Mission("run", self.CODE)
        self.assertFalse(m.submit(Feedback(m.current(), "succeeded")))
        self.assertEqual((m.state, m.step), ("failed", 0))
        self.assertIsNone(m.current())

    def test_stale(self):
        m = Mission("run", self.CODE)
        req = m.current()
        self.assertTrue(m.submit(Feedback(req, "succeeded", True)))
        self.assertFalse(m.submit(Feedback(req, "succeeded", True)))
        self.assertEqual(m.state, "failed")

    def test_wrong_source(self):
        m = Mission("run", self.CODE)
        self.assertFalse(m.submit(Feedback(m.current(), "succeeded", True, source="REAL")))
        self.assertEqual(m.state, "failed")

    def test_stop(self):
        m = Mission("run", self.CODE)
        m.stop("timeout")
        self.assertIsNone(m.current())
        self.assertEqual(m.reason, "timeout")

    def test_baseline_action(self):
        x,y,w = traditional([1.,1.,0.,1.])
        self.assertAlmostEqual(math.hypot(x,y), 1.)
        self.assertEqual(w, 0.)
        self.assertEqual(traditional([0.,0.,1.,0.]), (0.,0.,0.))


if __name__ == "__main__":
    unittest.main()
