import unittest
import numpy as np
from domain_config import PROFILES,validate_profile
from domain_env import make_env

class DomainTest(unittest.TestCase):
    def test_bad_profile(self):
        with self.assertRaises(ValueError):
            validate_profile("invalid")
    def test_seed_and_no_accumulation(self):
        env=make_env("stress")
        a,_=env.reset(seed=7)
        sample=env.domain.copy()
        mass=env.model.body_mass.copy()
        env.reset(seed=8)
        b,_=env.reset(seed=7)
        np.testing.assert_array_equal(a,b)
        np.testing.assert_array_equal(mass,env.model.body_mass)
        self.assertEqual(sample,env.domain)
        for name,(low,high) in vars(PROFILES["stress"]).items():
            self.assertGreaterEqual(sample[name],low)
            self.assertLessEqual(sample[name],high)
        self.assertAlmostEqual(mass[env.base],env.nominal["body_mass"][env.base]*sample["base_mass_scale"])
        self.assertAlmostEqual(mass[env.cube],env.nominal["body_mass"][env.cube]*sample["cube_mass_scale"])
        env.close()
    def test_step_finite_and_domain_record(self):
        env=make_env("mild")
        obs,_=env.reset(seed=4)
        for _ in range(20):
            obs,r,done,truncated,info=env.step([.2,0,0,-1,-1])
            self.assertEqual(obs.shape,(19,))
            self.assertTrue(np.isfinite(obs).all())
            self.assertTrue(np.isfinite(r))
            self.assertEqual(info["domain"],env.domain)
            if done or truncated:break
        env.close()

if __name__=="__main__":
    unittest.main()
