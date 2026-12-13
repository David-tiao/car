import math
import unittest
from policy_contract import vector, commands, schema, EXAMPLE
class ContractTest(unittest.TestCase):
    def test_contract(self):
        self.assertEqual(len(schema()["observation_order"]),19)
        self.assertEqual(len(vector(EXAMPLE,19)),19)
    def test_invalid(self):
        for value in ([0]*18,[True]*19,[float("nan")]*19,[float("inf")]*19,[10**400]*19,["0"]*19):
            with self.assertRaises(ValueError):
                vector(value,19)
    def test_mapping(self):
        a=commands([1,1,1,-1,1])
        self.assertAlmostEqual(math.hypot(a["vx_body_m_s"],a["vy_body_m_s"]),.2)
        self.assertEqual(a["yaw_rate_rad_s"],.5)
        self.assertEqual(a["lift_target_m"],0)
        self.assertEqual(a["jaw_each_target_m"],.024)
if __name__=="__main__":
    unittest.main()
