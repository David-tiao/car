import unittest
import math
from stm32_trace import Encoder, wheel_linear, pulse_us, wrapped_delta, jaw_angle, PULSE_PER_M, build_rows

class TraceTest(unittest.TestCase):
    def test_kinematics(self):
        self.assertEqual(wheel_linear(.2,0,0),(.2,)*4)
        self.assertEqual(wheel_linear(0,.2,0),(-.2,.2,.2,-.2))
        self.assertAlmostEqual(PULSE_PER_M,1750.704374,places=4)
    def test_counter_and_filter(self):
        e=Encoder()
        for _ in range(1000):
            row=e.step((.2,)*4)
        self.assertEqual(e.count,[350,(-350)%65536,350,(-350)%65536])
        for n in ("lf","rf","lb","rb"):
            self.assertGreater(row[n+"_feedback_pps"],0)
        self.assertEqual(wrapped_delta(0,65535),1)
        self.assertEqual(wrapped_delta(65535,0),-1)
    def test_servo(self):
        self.assertEqual(pulse_us(0),500)
        self.assertEqual(pulse_us(359),2500)
        self.assertEqual(pulse_us(140),1280)
        self.assertEqual(jaw_angle(.024,.024),140)
    def test_timebase(self):
        a={"t":0.,"wheel":(0.,)*4,"target":(0.,)*4,"jaw_actual":0.,"jaw_target":0.,"lift_mm":0.,"lift_target_mm":0.}
        b={**a,"t":.005,"wheel":(.2,)*4,"lift_mm":12.}
        rows=build_rows([a,b])
        self.assertEqual(len(rows),5)
        self.assertEqual(rows[-1]["time_ms"],5)
        self.assertEqual(rows[-1]["lift_equivalent_steps"],-800)

if __name__=="__main__":
    unittest.main()
