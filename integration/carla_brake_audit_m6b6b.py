"""Offline-only longitudinal brake response audit for the CARLA/CommonRoad study.

Reads the ORIGINAL completed fixed-control run, failed feedback run and corrected
feedback run. Produces provenance-bound diagnostics/graphs; never drives CARLA,
never modifies a reference, Rulebook source file or existing tracking controller.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE/'output/carla_calibration_6b6'
DEFAULTS={
    'baseline':ROOT/'speed_off_001'/'summary.json',
    'failed':ROOT/'speed_on_001'/'summary.json',
    'corrected':ROOT/'speed_on_002_coastfix'/'summary.json',
}
SCHEMA='m6b6b-brake-audit-v1'
DT=0.05

def hash_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def num(row,key):
    try:v=float(row[key])
    except (KeyError,ValueError,TypeError) as e:raise ValueError(f'Missing/non-numeric {key}') from e
    if not math.isfinite(v):raise ValueError(f'Nonfinite {key}')
    return v

def load_run(path,expected_mode,expected_status):
    path=Path(path)
    obj=json.loads(path.read_text(encoding='utf-8'))
    required=('reference_sha256','route_sha256','map_sha256','model_sha256',
              'observation_sha256','longitudinal_fit_sha256')
    if (obj.get('schema_version')!='m6b6-longitudinal-tracking-v1'
        or obj.get('status')!=expected_status or obj.get('speed_feedback_mode')!=expected_mode
        or obj.get('collision_count')!=0 or obj.get('cleanup_ok') is not True
        or obj.get('settings_restored') is not True or not obj.get('manual_first_gear')
        or not all(obj.get(k) for k in required)):
        raise ValueError(f'Unacceptable run provenance or status: {path}')
    samples=path.parent/'calibration_samples.csv'
    with samples.open(newline='',encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    if len(rows)<15 or obj.get('samples')!=len(rows):raise ValueError('Report/CSV sample count mismatch')
    if expected_status=='completed' and len(rows)!=85:raise ValueError('Expected 85 completed samples')
    if expected_status=='aborted' and len(rows)>=85:raise ValueError('Expected partial aborted run')
    fields=('frame','t_s','forward_speed_mps','reference_speed_mps','command_throttle',
            'command_brake','applied_brake','phase','position_error_m','speed_error_mps')
    for i,r in enumerate(rows):
        if any(k not in r for k in fields):raise ValueError(f'Missing CSV field in {samples}')
        if abs(num(r,'t_s')-DT*i)>1e-4:raise ValueError('Incorrect time grid')
        if i and int(r['frame'])!=int(rows[i-1]['frame'])+1:
            raise ValueError('Nonsequential CARLA frame numbers')
        th=num(r,'command_throttle');br=num(r,'command_brake')
        if not(0<=th<=.25+1e-6 and 0<=br<=.65+1e-6 and th*br<1e-8):
            raise ValueError('Unsafe/mismatched CARLA control command')
        if i and abs(num(r,'applied_brake')-br)>.05:
            raise ValueError('Brake readback differs from requested control')
        if abs(num(r,'forward_speed_mps')-num(r,'reference_speed_mps')-num(r,'speed_error_mps'))>.003:
            raise ValueError('Speed error mismatches sample values')
    return {'summary':obj,'rows':rows,'summary_path':str(path),'csv_path':str(samples),
            'summary_sha256':hash_file(path),'csv_sha256':hash_file(samples)}

def largest_drops(rows,limit=5):
    events=[]
    for previous,cur in zip(rows,rows[1:]):
        v0=num(previous,'forward_speed_mps');v1=num(cur,'forward_speed_mps')
        dv=v1-v0
        if dv<0:
            events.append({'t_s':num(cur,'t_s'),'delta_speed_mps':dv,
                'approx_acceleration_mps2':dv/DT,
                'command_brake':num(cur,'command_brake'),
                'applied_brake':num(cur,'applied_brake'),
                'phase':cur['phase'],'prior_speed_mps':v0,'next_speed_mps':v1})
    return sorted(events,key=lambda r:r['delta_speed_mps'])[:limit]

def first_brake(rows,predicate=lambda v:v>0):
    for a,b in zip(rows,rows[1:]):
        if predicate(num(b,'command_brake')) and num(a,'command_brake')==0:
            return {'t_s':num(b,'t_s'), 'prior_speed_mps':num(a,'forward_speed_mps'),
                    'next_speed_mps':num(b,'forward_speed_mps'),
                    'brake':num(b,'command_brake'),
                    'delta_v_mps':num(b,'forward_speed_mps')-num(a,'forward_speed_mps')}
    return None

def aligned_metrics(a,b):
    n=min(len(a),len(b));av=a[:n];bv=b[:n]
    return {'compared_samples':n,'last_time_s':num(av[-1],'t_s'),
        'mean_abs_speed_difference_mps':sum(abs(num(x,'forward_speed_mps')-num(y,'forward_speed_mps')) for x,y in zip(av,bv))/n,
        'max_abs_speed_difference_mps':max(abs(num(x,'forward_speed_mps')-num(y,'forward_speed_mps')) for x,y in zip(av,bv)),
        'baseline_same_window_rms_error_mps':math.sqrt(sum(num(x,'speed_error_mps')**2 for x in av)/n),
        'comparison_same_window_rms_error_mps':math.sqrt(sum(num(y,'speed_error_mps')**2 for y in bv)/n)}

def audit(runs):
    a=runs['baseline']['summary'];
    ids=('reference_sha256','route_sha256','map_sha256','model_sha256','observation_sha256','longitudinal_fit_sha256')
    if any(runs[k]['summary'].get(field)!=a[field] for field in ids for k in runs if k!='baseline'):
        raise ValueError('Cannot compare results with unequal source identifiers')
    rows={k:v['rows'] for k,v in runs.items()}
    failed_event=first_brake(rows['failed'],lambda v:0<v<.01)
    if not failed_event:raise ValueError('Expected missing tiny-brake event in archived failed run')
    return {'schema_version':SCHEMA,'status':'offline_diagnostic_only',
      'no_plant_identification_claim':True,'no_reference_replacement':True,
      'no_original_rulebook_or_scenic_used':True,
      'sources':{k:{'summary_path':v['summary_path'],'summary_sha256':v['summary_sha256'],
                     'samples_path':v['csv_path'],'samples_sha256':v['csv_sha256'],
                     'status':v['summary']['status']} for k,v in runs.items()},
      'shared_source_hashes':{k:a[k] for k in ids},
      'baseline_to_failed_same_window':aligned_metrics(rows['baseline'],rows['failed']),
      'baseline_to_corrected_same_window':aligned_metrics(rows['baseline'],rows['corrected']) if 'corrected' in rows else None,
      'first_brake_events':{k:first_brake(v) for k,v in rows.items()},
      'failed_tiny_brake_event':failed_event,
      'largest_speed_drops':{k:largest_drops(v) for k,v in rows.items()},
      'conclusion':'Tiny coast-phase brake command coincides with large measured speed drop; root cause is not identified. Strong brake stop is extremely abrupt. No predictive brake model established.',
      'next_measurement':'Controlled low-speed, single-pulse CARLA probes under the same preflight/collision/road gates. Do not retune the original reference until pulse response has been measured.'}

def make_plots(runs,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    cols={'baseline':'#5C7792','failed':'#B99073','corrected':'#56968C'}
    styles={'baseline':'Fixed control','failed':'Original feedback (aborted)','corrected':'Corrected feedback'}
    fig,ax=plt.subplots(figsize=(10,4.7))
    first=runs['baseline']['rows']
    ax.plot([num(r,'t_s') for r in first],[num(r,'reference_speed_mps') for r in first],color='#555',ls=':',lw=2,label='Unfitted reference')
    for k,v in runs.items():
        ax.plot([num(r,'t_s') for r in v['rows']],[num(r,'forward_speed_mps') for r in v['rows']],color=cols[k],lw=1.8,label=styles[k])
    ax.axvline(1.9,color='#999',lw=1,ls='--');ax.axvline(2.25,color='#999',lw=1,ls='--')
    ax.set(xlabel='Time (s)',ylabel='Forward speed (m/s)',title='CARLA measured speed vs original reference');ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.tight_layout();fig.savefig(out/'speed_trace_comparison.png',dpi=180);plt.close(fig)
    fig,axs=plt.subplots(2,1,figsize=(10,6),sharex=True)
    for k,v in runs.items():
        rows=[r for r in v['rows'] if 1.65<=num(r,'t_s')<=2.40]
        axs[0].plot([num(r,'t_s') for r in rows],[num(r,'forward_speed_mps') for r in rows],lw=1.8,color=cols[k],marker='.',label=styles[k])
        axs[1].step([num(r,'t_s') for r in rows],[num(r,'command_brake') for r in rows],where='post',color=cols[k],lw=1.6,label=styles[k])
    axs[0].set(ylabel='Speed (m/s)',title='Coast-to-brake transition: same reference, different control')
    axs[1].set(xlabel='Time (s)',ylabel='Commanded brake [0, 1]')
    for ax in axs:ax.grid(alpha=.2)
    axs[0].legend(fontsize=8);fig.tight_layout();fig.savefig(out/'brake_transition_comparison.png',dpi=180);plt.close(fig)

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    for name,default in DEFAULTS.items():p.add_argument('--'+name+'-summary',type=Path,default=default)
    p.add_argument('--out',type=Path,default=ROOT/'brake_audit_001')
    p.add_argument('--no-plots',action='store_true',help='Generate JSON only (matplotlib not required)')
    a=p.parse_args(argv)
    if a.out.exists():p.error('Refusing to overwrite existing audit folder')
    try:
        runs={'baseline':load_run(a.baseline_summary,'off','completed'),
              'failed':load_run(a.failed_summary,'on','aborted')}
        if a.corrected_summary.is_file():
            runs['corrected']=load_run(a.corrected_summary,'on','completed')
        else:
            print('CORRECTED CSV/REPORT not available; auditing baseline + aborted run only')
        result=audit(runs)
        a.out.mkdir(parents=True,exist_ok=False)
        (a.out/'brake_audit.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
        if not a.no_plots:make_plots(runs,a.out)
        print('BRaKE AUDIT: offline only. Anomalous brake at t=',result['failed_tiny_brake_event']['t_s'])
        print('Same-window failed vs baseline RMS:',result['baseline_to_failed_same_window'])
        print('Saved',a.out)
        return 0
    except (OSError,ValueError,KeyError,TypeError) as e:
        print('BRAKE AUDIT FAILED:',type(e).__name__,str(e));return 2

if __name__=='__main__':raise SystemExit(main())
