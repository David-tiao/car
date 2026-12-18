import unittest
from benchmark import Profile, PROFILES, summarize, wilson, Disturbance, baseline

class BenchmarkTest(unittest.TestCase):
    def test_empty_and_failure(self):
        self.assertIsNone(summarize([])["success_rate"])
        row={"success":False,"duration_s":12,"grasp_error_mm":None,"return":-2}
        s=summarize([row])
        self.assertEqual(s["success_rate"],0)
        self.assertIsNone(s["mean_success_s"])
        self.assertIsNone(s["mean_grasp_error_mm"])
    def test_mixed_denominators(self):
        a={"success":True,"duration_s":3,"grasp_error_mm":5,"return":10}
        b={"success":False,"duration_s":12,"grasp_error_mm":None,"return":-2}
        s=summarize([a,b])
        self.assertEqual(s["success_rate"],.5)
        self.assertEqual(s["mean_success_s"],3)
        self.assertEqual(s["grasp_n"],1)
        self.assertEqual(s["mean_return"],4)
        self.assertLess(wilson(90,100)[0],.9)
        self.assertGreater(wilson(90,100)[1],.9)
    def test_same_seed_and_delay(self):
        import numpy as np
        a,b=Disturbance(PROFILES["combined"],7),Disturbance(PROFILES["combined"],7)
        obs=np.zeros(19,dtype=np.float32)
        np.testing.assert_array_equal(a.observe(obs),b.observe(obs))
        np.testing.assert_array_equal(obs,np.zeros(19))
        cmd=np.ones(5,dtype=np.float32)
        for _ in range(2):
            np.testing.assert_array_equal(a.command(cmd),[0,0,0,-1,-1])
        np.testing.assert_allclose(a.command(cmd),[.8,.8,.8,1,1])
        np.testing.assert_array_equal(cmd,np.ones(5))
        self.assertEqual(baseline(obs).shape,(5,))

if __name__=="__main__":
    unittest.main()
