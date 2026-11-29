"""Offline-only unit tests; no CARLA server, actors, controls or ticks."""
from __future__ import annotations
import csv
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
import carla_brake_audit_m6b6b as audit
import carla_brake_probe_m6b6b as probe


def fixture(folder,name,feedback,status,brake_tick=None):
    root=Path(folder)/name;root.mkdir()
    n=40 if status=='aborted' else 85
    report={'schema_version':'m6b6-longitudinal-tracking-v1','status':status,
            'speed_feedback_mode':feedback,'collision_count':0,'cleanup_ok':True,
            'settings_restored':True,'manual_first_gear':True,'samples':n}
    report.update({k:'same-sha' for k in ('reference_sha256','route_sha256','map_sha256',
              'model_sha256','observation_sha256','longitudinal_fit_sha256')})
    (root/'summary.json').write_text(json.dumps(report),encoding='utf8')
    cols=['frame','t_s','forward_speed_mps','reference_speed_mps','speed_error_mps',
          'command_throttle','command_brake','applied_brake','phase','position_error_m']
    rows=[]
    for i in range(n):
        speed=1.0
        if name=='failed' and i>=38:speed=.2
        b=.001825 if brake_tick is not None and i==brake_tick else (0.65 if i>=45 else 0.)
        rows.append(dict(frame=200+i,t_s=i*.05,forward_speed_mps=speed,
            reference_speed_mps=1.0,speed_error_mps=speed-1.,command_throttle=0.,
            command_brake=b,applied_brake=b,phase='coast' if i<45 else 'brake',position_error_m=0.))
    with (root/'calibration_samples.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=cols);w.writeheader();w.writerows(rows)
    return root/'summary.json'


class AuditTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        d=self.tmp.name
        self.ps=fixture(d,'baseline','off','completed')
        self.pf=fixture(d,'failed','on','aborted',brake_tick=38)
        self.pc=fixture(d,'corrected','on','completed')
    def load(self):
        return {k:audit.load_run(path,mode,status) for k,path,mode,status in
                [('baseline',self.ps,'off','completed'),('failed',self.pf,'on','aborted'),
                 ('corrected',self.pc,'on','completed')]}
    def test_valid_sources_and_audit(self):
        r=audit.audit(self.load())
        self.assertAlmostEqual(r['failed_tiny_brake_event']['t_s'],1.9)
        self.assertEqual(r['baseline_to_failed_same_window']['compared_samples'],40)
        self.assertEqual(r['status'],'offline_diagnostic_only')
    def test_corrected_run_optional(self):
        runs=self.load();runs.pop('corrected')
        result=audit.audit(runs)
        self.assertIsNone(result['baseline_to_corrected_same_window'])
        self.assertEqual(len(result['sources']),2)

    def test_modified_hash_refused(self):
        obj=json.loads(self.pc.read_text());obj['route_sha256']='tampered'
        self.pc.write_text(json.dumps(obj))
        with self.assertRaises(ValueError):audit.audit(self.load())
    def test_frame_gap_refused(self):
        p=self.ps.parent/'calibration_samples.csv'
        with p.open() as f: rows=list(csv.DictReader(f))
        rows[9]['frame']='500'
        with p.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
        with self.assertRaises(ValueError):self.load()
    def test_modified_speed_error_refused(self):
        p=self.pf.parent/'calibration_samples.csv'
        with p.open() as f: rows=list(csv.DictReader(f))
        rows[11]['speed_error_mps']='50'
        with p.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
        with self.assertRaises(ValueError):self.load()
    def test_report_count_mismatch_refused(self):
        obj=json.loads(self.ps.read_text());obj['samples']=100;self.ps.write_text(json.dumps(obj))
        with self.assertRaises(ValueError):self.load()
    def test_cli_out_no_overwrite(self):
        out=Path(self.tmp.name)/'audit'
        args=['--baseline-summary',str(self.ps),'--failed-summary',str(self.pf),
              '--corrected-summary',str(self.pc),'--no-plots','--out',str(out)]
        self.assertEqual(audit.main(args),0)
        self.assertTrue((out/'brake_audit.json').exists())
        with self.assertRaises(SystemExit):audit.main(args)


class ProbeTest(unittest.TestCase):
    def test_allowed_brake_levels(self):
        for n in probe.BRAKE_LEVELS:self.assertEqual(probe.validate_brake(n),n)
        for n in (-.1,.001825,.16,1.,float('nan')):
            with self.assertRaises(ValueError):probe.validate_brake(n)
    def test_sequence_pulse_exactly_once(self):
        state=probe.Sequence(.02)
        result=[]
        for i in range(35):
            speed=.78 if i>=5 else .10*i
            phase,th,br=state.command(speed,i*.05)
            result.append((phase,th,br))
            if phase=='stop' and state.end_step(0.,phase):break
        self.assertEqual(sum(x[0]=='test_pulse' for x in result),1)
        self.assertTrue(state.reached_target)
        self.assertTrue(state.brake_phase_started)
        self.assertEqual(result[-1][0],'stop')
        self.assertTrue(all(x[2]==0 for x in result if x[0].startswith('coast')))
        self.assertTrue(all(x[1]*x[2]==0 for x in result))
    def test_fails_to_reach_speed(self):
        state=probe.Sequence(.05)
        with self.assertRaises(RuntimeError):state.command(0.,1.71)
    def test_abrupt_pulse_detected(self):
        before={'t_s':1.85,'forward_speed_mps':1.0}
        after={'t_s':1.9,'forward_speed_mps':.01,'total_speed_mps':.01,
             'distance_from_start_m':1.0,'cross_track_m':0.,'heading_from_start_deg':0.,
             'vertical_speed_mps':0.,'phase':'test_pulse'}
        with self.assertRaisesRegex(RuntimeError,'abrupt speed loss'):
            probe.pure_safety(after,before,[])
        after['phase']='stop'
        self.assertTrue(probe.pure_safety(after,before,[]))
    def test_collision_and_limits_detected(self):
        v={'t_s':.05,'forward_speed_mps':1.0,'total_speed_mps':1.0,
           'distance_from_start_m':.3,'cross_track_m':0.,'heading_from_start_deg':0.,
           'vertical_speed_mps':0.,'phase':'coast'}
        self.assertTrue(probe.pure_safety(v,None,[]))
        with self.assertRaisesRegex(RuntimeError,'collision'):probe.pure_safety(v,None,[1])
        v['distance_from_start_m']=2.81
        with self.assertRaisesRegex(RuntimeError,'motion safety'):probe.pure_safety(v,None,[])
    def test_drive_requires_explicit_acknowledgment(self):
        for args in [['--execute-probe','--test-brake','0.02'],
                     ['--confirm-drive'],['--execute-probe','--confirm-drive','--test-brake','0.0018']]:
            with self.assertRaises(SystemExit):probe.main(args)


if __name__=='__main__':unittest.main()
