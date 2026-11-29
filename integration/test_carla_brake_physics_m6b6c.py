"""Mocked tests. Never connects to CARLA or drives a vehicle."""
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch

import carla_brake_physics_m6b6c as m


def fixture_physics():
    return S(mass=1845.0,max_rpm=15000,final_ratio=9,
             drag_coefficient=.15,use_gear_autobox=True,
             damping_rate_full_throttle=.15,
             damping_rate_zero_throttle_clutch_engaged=2.,
             damping_rate_zero_throttle_clutch_disengaged=.35,
             center_of_mass=S(x=0,y=0,z=-.4),
             torque_curve=[S(x=9000,y=743)],steering_curve=[S(x=0,y=1.)],
             forward_gears=[S(ratio=1,down_ratio=.2,up_ratio=.7)],
             wheels=[S(max_brake_torque=1500.,max_handbrake_torque=3000.,
                       radius=37.,tire_friction=2.0,damping_rate=.25,
                       max_steer_angle=5.5,position=S(x=150,y=100,z=-20))
                     for _ in range(4)])


def summary(brake, status):
    return dict(schema_version='m6b6b-brake-pulse-v1', status=status,
                test_brake=brake, collisions=[],sample_dt_s=.05,
                source_hashes=dict(route_sha256='same',map_sha256='same'),
                cleanup=dict(vehicle_destroy_returned_success=True,
                             sensor_destroy_returned_success=True, settings_restored=True),
                pulse_response=dict(t_s=1.05,speed_before_mps=.9705276699199555,
                speed_after_mps=.9773396929031339 if brake==0 else .006787968517600753,
                finite_difference_accel_mps2=.13624045966356801 if brake==0 else -19.274794028047094,
                applied_brake=brake))


class PureTests(unittest.TestCase):
    def test_physics_serialization_all_wheels(self):
        p=m.physics_report(fixture_physics())
        self.assertEqual(p['mass'],1845.)
        self.assertEqual(len(p['wheels']),4)
        self.assertEqual(p['wheels'][0]['max_brake_torque'],1500.)
        self.assertEqual(p['wheels'][3]['wheel_label'],'rear_right')
        self.assertEqual(p['damping_rate_zero_throttle_clutch_engaged'],2.)
        self.assertEqual(p['wheels'][0]['max_handbrake_torque'],3000.)
        self.assertEqual(p['center_of_mass_m'],[0.,0.,-.4])

    def test_missing_fields_are_null_not_default(self):
        p=m.physics_report(S(wheels=[S()]));self.assertEqual(len(p['wheels']),1)
        self.assertIsNone(p['wheels'][0]['max_brake_torque'])
        self.assertIsNone(p['mass'])
        self.assertIsNone(m.illustrative_torque_estimate(p))

    def test_torque_estimate_is_only_hypothetical(self):
        p=m.physics_report(fixture_physics())
        r=m.illustrative_torque_estimate(p)
        self.assertAlmostEqual(r['calculated_deceleration_mps2'],(.02*4*1500/.37/1845),places=8)
        self.assertIn('HYPOTHETICAL',r['IMPORTANT'])

    def test_invalid_mass_and_radius_block_estimate(self):
        p=m.physics_report(fixture_physics());p['mass']=0
        self.assertIsNone(m.illustrative_torque_estimate(p))
        p['mass']=1845;p['wheels'][0]['radius']=0
        self.assertIsNone(m.illustrative_torque_estimate(p))

    def test_sanitize_nonfinite(self):
        self.assertIsNone(m.num(S(x=float('nan')),'x'))
        self.assertIsNone(m.num(S(x=float('inf')),'x'))
        self.assertIsNone(m.num(S(),'x'))

    def test_control_readback_does_not_infer_gear_engagement(self):
        p=m.control_report(S(throttle=0.,steer=0.,brake=0.,hand_brake=False,
                            reverse=False,manual_gear_shift=False,gear=0))
        self.assertEqual(p['gear_field'],0.)
        self.assertFalse(p['manual_gear_shift'])

    def test_2002_summary_comparison(self):
        with tempfile.TemporaryDirectory() as d:
            a,b=Path(d,'a.json'),Path(d,'b.json')
            a.write_text(json.dumps(summary(0.,'completed')))
            b.write_text(json.dumps(summary(.02,'aborted')))
            r=m.load_pulses(a,b)
            self.assertAlmostEqual(r['observed_step_deceleration_difference_mps2'],19.4110344877,places=6)

    def test_mismatched_hashes_are_refused(self):
        with tempfile.TemporaryDirectory() as d:
            a,b=Path(d,'a.json'),Path(d,'b.json')
            x=summary(.02,'aborted');x['source_hashes']['map_sha256']='bad'
            a.write_text(json.dumps(summary(0.,'completed')));b.write_text(json.dumps(x))
            with self.assertRaisesRegex(ValueError,'provenance mismatch'):m.load_pulses(a,b)

    def test_mismatched_initial_speed_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            a,b=Path(d,'a.json'),Path(d,'b.json')
            x=summary(.02,'aborted');x['pulse_response']['speed_before_mps']=1.6
            a.write_text(json.dumps(summary(0.,'completed')));b.write_text(json.dumps(x))
            with self.assertRaisesRegex(ValueError,'starting speeds'):m.load_pulses(a,b)

    def test_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d,'x.json')
            m.save_json(p,{'status':'original'})
            with self.assertRaises(FileExistsError):m.save_json(p,{'status':'replace'})
            self.assertEqual(json.loads(p.read_text())['status'],'original')

    def test_cli_rejects_nonconfirmed_spawn(self):
        with self.assertRaises(SystemExit) as e:
            m.main(['--capture-physics'])
        self.assertEqual(e.exception.code,2)

    def test_cli_rejects_confirm_without_capture(self):
        with self.assertRaises(SystemExit) as e:
            m.main(['--confirm-temporary-spawn'])
        self.assertEqual(e.exception.code,2)


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.obs={'body_center_cr_xy_m':[384.5908,1.9933],
                  'yaw_cr_rad':3.14106,'sha256':'mocked-obs','source_frame':967030}

    def setup_mocks(self, *, fail_physics=False, fail_destroy=False):
        class Vehicle:
            id=913
            type_id='vehicle.tesla.model3'
            def __init__(self):self.destroyed=False
            def get_physics_control(self):
                if fail_physics:raise RuntimeError('Mocked physics read failure')
                return fixture_physics()
            def get_control(self):
                return S(throttle=0,steer=0,brake=0,hand_brake=False,reverse=False,
                         manual_gear_shift=False,gear=0)
            def destroy(self):
                self.destroyed=True
                return not fail_destroy
        vehicle=Vehicle()
        class World:
            def get_settings(self):
                return S(synchronous_mode=False,fixed_delta_seconds=None,
                         no_rendering_mode=False,substepping=False,
                         max_substep_delta_time=.01,max_substeps=10)
            def try_spawn_actor(self, *_):return vehicle
            def apply_settings(self,*_):raise AssertionError('Physics inspector must not alter settings')
            def tick(self,*_):raise AssertionError('Physics inspector must not tick')
            def wait_for_tick(self,*_):raise AssertionError('Physics inspector must not wait for tick')
        world=World()
        carla=S(Transform=lambda location,rotation:S(location=location,rotation=rotation),
                Location=lambda x,y,z:S(x=x,y=y,z=z),
                Rotation=lambda yaw:S(yaw=yaw))
        return vehicle,world,(carla,None,world,S(id='vehicle.tesla.model3'),S(location=S(z=.04)),dict(map='Carla/Maps/Town01'))

    def test_capture_cleans_without_control_or_ticks(self):
        vehicle,world,pre=self.setup_mocks()
        with tempfile.TemporaryDirectory() as d:
            args=S(out=Path(d),observation='unused',host='localhost',port=2000,timeout=10)
            with patch.object(m.base,'preflight',return_value=pre):
                status=m.capture(args,self.obs)
            self.assertEqual(status,0)
            self.assertTrue(vehicle.destroyed)
            r=json.loads((Path(d)/'brake_physics_report.json').read_text())
            self.assertTrue(r['no_vehicle_controls_applied'])
            self.assertTrue(r['cleanup']['settings_unchanged'])
            self.assertEqual(len(r['physics']['wheels']),4)

    def test_capture_failure_still_destroys_actor(self):
        vehicle,world,pre=self.setup_mocks(fail_physics=True)
        with tempfile.TemporaryDirectory() as d:
            args=S(out=Path(d),observation='unused',host='localhost',port=2000,timeout=10)
            with patch.object(m.base,'preflight',return_value=pre):
                status=m.capture(args,self.obs)
            self.assertEqual(status,2)
            self.assertTrue(vehicle.destroyed)
            report=json.loads((Path(d)/'brake_physics_report.json').read_text())
            self.assertEqual(report['status'],'inspection_failed')

    def test_capture_unconfirmed_destroy_is_failure(self):
        vehicle,world,pre=self.setup_mocks(fail_destroy=True)
        with tempfile.TemporaryDirectory() as d:
            args=S(out=Path(d),observation='unused',host='localhost',port=2000,timeout=10)
            with patch.object(m.base,'preflight',return_value=pre):
                status=m.capture(args,self.obs)
            self.assertEqual(status,2)
            report=json.loads((Path(d)/'brake_physics_report.json').read_text())
            self.assertEqual(report['status'],'cleanup_or_settings_unconfirmed')

    def test_capture_refuses_overwrite_before_contact(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d,'brake_physics_report.json');p.write_text('{}')
            with patch.object(m.base,'preflight',side_effect=AssertionError('must not contact server')):
                with self.assertRaises(FileExistsError):
                    m.capture(S(out=Path(d)),self.obs)


if __name__=='__main__':unittest.main()
