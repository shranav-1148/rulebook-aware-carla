"""Offline tests only; no CARLA server connection or physics test."""
import importlib.util
import io
import contextlib
from pathlib import Path
import tempfile
import unittest

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('native',ROOT/'carla_native_brake_isolation.py')
native=importlib.util.module_from_spec(spec);spec.loader.exec_module(native)

class TestNativeIsolation(unittest.TestCase):
    def test_only_two_levels(self):
        self.assertEqual(native.require_brake(0.0),0)
        self.assertEqual(native.require_brake(0.02),0.02)
        for bad in [-.02,.001,0.05,float('nan'),float('inf')]:
            with self.subTest(bad=bad),self.assertRaises(ValueError):native.require_brake(bad)
    def test_coordinate_rotation(self):
        x,y=native.body_center(2,3,0,1,-2)
        self.assertAlmostEqual(x,3);self.assertAlmostEqual(y,1)
        x,y=native.body_center(2,3,90,1,0)
        self.assertAlmostEqual(x,2);self.assertAlmostEqual(y,4)
    def test_displacement(self):
        self.assertEqual(tuple(round(x,5) for x in native.displacement(10,3,12,3,180)),(2,0))
    def test_angle_wrap(self):self.assertEqual(native.angle_wrap_deg(359),-1)
    def test_sequence_one_pulse(self):
        s=native.PulseSequence(.02);ph=[]
        ph.append(s.command(0,0)[0])
        for i in range(3):ph.append(s.command(.8,.5+i*.05)[0])
        phase,th,br=s.command(.9,.65);self.assertEqual((phase,th,br),('test_pulse',0,.02))
        self.assertEqual(s.pulses,1)
        for i in range(3):ph.append(s.command(.8,.7+i*.05)[0])
        self.assertEqual(s.command(.7,.85)[0],'stop')
        self.assertEqual(s.pulses,1)
        for i in range(4):self.assertFalse(s.done('stop',0.))
        self.assertTrue(s.done('stop',0.))
    def test_sequence_invalid_entry(self):
        s=native.PulseSequence(0)
        for i in range(3):s.command(.8,.5)
        with self.assertRaisesRegex(RuntimeError,'Pulse entry speed'):
            s.command(.3,.6)
    def test_sequence_acceleration_timeout(self):
        s=native.PulseSequence(0)
        with self.assertRaisesRegex(RuntimeError,'Target speed'):s.command(.3,1.7)
    def test_sequence_invalid_speed(self):
        s=native.PulseSequence(0)
        with self.assertRaises(RuntimeError):s.command(float('nan'),0)
    def test_safety_pass(self):
        a=dict(t_s=.05,phase='coast_pre',forward_speed_mps=.85,total_speed_mps=.85,distance_m=.5,
               lateral_m=0.,yaw_change_deg=0.,vertical_speed_mps=0.)
        b=dict(a,t_s=0.,forward_speed_mps=.86)
        self.assertTrue(native.safety(a,b,[]))
    def test_safety_abrupt_deceleration(self):
        a=dict(t_s=.05,phase='test_pulse',forward_speed_mps=.01,total_speed_mps=.01,distance_m=.5,
               lateral_m=0.,yaw_change_deg=0.,vertical_speed_mps=0.)
        b=dict(a,t_s=0.,forward_speed_mps=1.0,total_speed_mps=1.)
        with self.assertRaisesRegex(RuntimeError,'abrupt speed loss'):native.safety(a,b,[])
    def test_safety_stop_allowed(self):
        a=dict(t_s=.05,phase='stop',forward_speed_mps=.01,total_speed_mps=.01,distance_m=.5,
               lateral_m=0.,yaw_change_deg=0.,vertical_speed_mps=0.)
        b=dict(a,t_s=0.,forward_speed_mps=1.0)
        self.assertTrue(native.safety(a,b,[]))
    def test_safety_collision(self):
        a=dict(t_s=.05,phase='stop',forward_speed_mps=0.,total_speed_mps=0.,distance_m=0.,
               lateral_m=0.,yaw_change_deg=0.,vertical_speed_mps=0.)
        with self.assertRaisesRegex(RuntimeError,'Collision'):native.safety(a,None,[{'frame':20}])
    def test_safety_lateral(self):
        a=dict(t_s=.05,phase='stop',forward_speed_mps=0.,total_speed_mps=0.,distance_m=0.,
               lateral_m=.2,yaw_change_deg=0.,vertical_speed_mps=0.)
        with self.assertRaisesRegex(RuntimeError,'motion bound'):native.safety(a,None,[])
    def test_safety_nonconsecutive(self):
        a=dict(t_s=.09,phase='stop',forward_speed_mps=0.,total_speed_mps=0.,distance_m=0.,
               lateral_m=0.,yaw_change_deg=0.,vertical_speed_mps=0.)
        b=dict(a,t_s=0.)
        with self.assertRaisesRegex(RuntimeError,'Time-step'):native.safety(a,b,[])
    def test_offline_default(self):
        o=io.StringIO()
        with contextlib.redirect_stdout(o):ret=native.main([])
        self.assertEqual(ret,0);self.assertIn('OFFLINE ONLY',o.getvalue())
    def test_drive_confirmation_required(self):
        with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            native.main(['--execute','--brake','0.0'])
    def test_drive_output_overwrite_refused(self):
        with tempfile.TemporaryDirectory() as d:
            with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                native.main(['--execute','--confirm-drive','--brake','0.0','--out',d])
    def test_invalid_brake_rejected(self):
        with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            native.main(['--execute','--confirm-drive','--brake','0.05','--out','unused'])

if __name__=='__main__':unittest.main()
