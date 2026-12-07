"""Scenario assets, reproducible planning and result validation."""
from __future__ import annotations
import csv
import hashlib
import json
from pathlib import Path, PurePosixPath
import shutil
from dataclasses import asdict
from datetime import datetime,timezone
from shapely.geometry import Polygon,Point
from .geometry import read_route,read_road
from .planning import Model,State,model_from_dict,search,select_path,samples_of,diagnostics,separation

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
DATA=HERE/'data'
SCENARIOS=HERE/'scenarios'
RUNS=ROOT/'runs'
ROUTE_HASH='2de19d8ba7d2d3ecbb939851df26cecaa1dbc744879493192f9c9cc82a98eca9'
MAP_HASH='ec39bef27dea672bf05a6ad70cf437f38370c0963ad297a3fdde2a2bfac1cdfb'


def sha256(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def import_data(project_root):
    """One-time COPY of scenario DATA, never import older Python modules.

    The copied inputs become canonical package-owned assets.
    """
    project_root=Path(project_root).resolve()
    sources={
        'route.csv':project_root/'integration'/'output'/'town01_graph'/'route_waypoints.csv',
        'road.xml':project_root/'integration'/'maps'/'Town01.rpp_compat.xml',
    }
    expected={'route.csv':ROUTE_HASH,'road.xml':MAP_HASH}
    for name,path in sources.items():
        if not path.is_file():raise FileNotFoundError(f'Missing source DATA {path}. Copy it manually to {DATA/name} or restore it from your project backup.')
        if sha256(path)!=expected[name]:raise ValueError(f'Unexpected SHA256 for {path}: refusing to import a different scenario')
    DATA.mkdir(exist_ok=True)
    for name,source in sources.items():
        dest=DATA/name
        if dest.exists() and sha256(dest)!=expected[name]:raise ValueError(f'{dest} exists with different content; refusing to overwrite')
        shutil.copyfile(source,dest)
    return {k:str(DATA/k) for k in sources}


def load(name):
    if not name.isidentifier() or name.startswith('_'):raise ValueError('Invalid scenario name')
    path=SCENARIOS/(name+'.json')
    if not path.is_file():raise ValueError(f'Unknown scenario: {name}; available: {names()}')
    doc=json.loads(path.read_text(encoding='utf-8'))
    return doc


def names():return sorted(f.stem for f in SCENARIOS.glob('*.json'))


def assets():
    route=DATA/'route.csv';road=DATA/'road.xml'
    for p,expected in ((route,ROUTE_HASH),(road,MAP_HASH)):
        if not p.is_file():raise FileNotFoundError(f'Missing canonical input data: {p}. Run: python -m carla_rulebook setup')
        if sha256(p)!=expected:raise ValueError(f'Canonical input data SHA256 mismatch: {p}')
    return read_route(route),read_road(road),{'route_sha256':ROUTE_HASH,'map_sha256':MAP_HASH}


def start_from_case(doc,cfg):
    s=doc['start_state']
    
    speed=float(s['v'])
    if speed<-1e-4:raise ValueError('Unexpected reverse motion in a forward-only bicycle model')
    return State(float(s['x']),float(s['y']),float(s['yaw']),max(0.,speed),float(s['steer']))


def _obstacle(doc):
    p=Polygon(doc['obstacle_polygon_cr_xy_m'])
    if not p.is_valid or p.is_empty or p.area<=1e-6:raise ValueError('Invalid measured obstacle polygon')
    return p.buffer(float(doc.get('hard_margin_m',.1)))


def next_run(name):
    root=RUNS/name
    for i in range(1,10000):
        folder=root/f'run_{i:03d}'
        if not folder.exists():return folder
    raise RuntimeError('No free result directory')


def save_csv(path,rows):
    with Path(path).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def plan(name='encounter', output=None):
    doc=load(name);route,(road,n_lanelets),src=assets()
    cfg=model_from_dict(doc['model'])
    start=start_from_case(doc,cfg)
    hard=_obstacle(doc)
    from .geometry import route_projection
    from .planning import body_center
    s0,d0,_=route_projection(route,*body_center(start,cfg))
    minimum=s0+float(doc['min_progress_m'])
    if minimum>route[-1][0]:raise ValueError('Scenario demands progress beyond end of route')
    nodes,terminals,layers,rejects=search(route,road,cfg,start,hard)
    selections={};sample_sets={}
    for profile in ('safety_first','corridor_first'):
        path=select_path(nodes,terminals,profile,minimum)
        samples=samples_of(path,cfg,profile)
        check=diagnostics(path,road,hard,cfg)
        if check['hard_collision_sampled'] or check['max_road_outside_area_m2']>cfg.road_area_tolerance_m2+1e-8:
            raise RuntimeError('Selected trajectory did not pass sampled geometric feasibility')
        selections[profile]={'proxy_costs':{'R9_clearance':path[-1].costs[0],
                                            'R5_centerline':path[-1].costs[1],
                                            'R4_effort':path[-1].costs[2]},
                             'terminal_station_m':path[-1].station,
                             'diagnostics':check}
        sample_sets[profile]=samples
    result={'status':'complete','scenario':name,
            'planner':'diversity-pruned bicycle motion tree; lexicographic Rulebook-inspired PROXY',
            'original_rulebook_planner_used':False,'actual_carla_driving':False,
            'source_hashes':src,'lanelet_count':n_lanelets,
            'configuration':asdict(cfg),'start_state':asdict(start),
            'obstacle_polygon_cr_xy_m':doc['obstacle_polygon_cr_xy_m'],
            'hard_obstacle_margin_m':doc.get('hard_margin_m',.1),
            'minimum_final_station_m':minimum,
            'retained_nodes':len(nodes),'layers':layers,'rejections':rejects,
            'profiles':selections,'divergence':separation(*[sample_sets[k] for k in ('safety_first','corridor_first')]),
            'limitations':['Finite action lattice and beam pruning; no global optimality guarantee',
                           'Project-defined proxy costs, NOT upstream Rulebook rule evaluation',
                           'Sampled footprint checks do not prove continuous collision freedom',
                           'Reproduction of recorded scenario conditions, not new live sensor input']}
    dest=Path(output) if output is not None else next_run(name)
    if dest.exists():raise FileExistsError(f'Result directory already exists: {dest}')
    dest.mkdir(parents=True)
    for p,rows in sample_sets.items():save_csv(dest/(p+'.csv'),rows)
    try:
        from .figure import plot
        plot(dest/'routes.png',route,road,hard,sample_sets,name)
        result['route_plot_generated']=True
    except ImportError:
        result['route_plot_generated']=False  # Matplotlib is optional for planning.
    (dest/'result.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    latest=RUNS/name/'latest.json'
    latest.write_text(json.dumps({'result_directory':_result_pointer_value(dest)},indent=2),encoding='utf-8')
    return dest,result


def _result_pointer_value(dest):
    """Store project-owned run directories relative to the project root.

    This keeps runs produced by WSL readable by Windows playback (and vice versa).
    Explicit output destinations outside the project retain their absolute path.
    """
    absolute=Path(dest).resolve()
    try:
        return absolute.relative_to(ROOT.resolve()).as_posix()
    except ValueError:
        return str(absolute)


def _resolve_result_pointer(name, value):
    """Resolve a portable pointer or an older WSL absolute-run pointer.

    An old WSL /mnt/d/... path can resolve incorrectly under Windows.
    Only remap a legacy absolute path whose suffix is runs/<name>/run_NNN.
    """
    if not isinstance(value,str) or not value:
        raise ValueError('Invalid result_directory in latest.json')
    path=Path(value)
    if not path.is_absolute():
        path=ROOT/path
    if (path/'result.json').is_file():
        return path
    # Compatibility with the proxy planner's older absolute WSL pointers.
    if value.startswith('/mnt/'):
        legacy=PurePosixPath(value)
        if (len(legacy.parts)>=4 and
                tuple(legacy.parts[-3:-1])==('runs',name) and
                legacy.name.startswith('run_')):
            return RUNS/name/legacy.name
    return path


def last_plan(name):
    pointer=RUNS/name/'latest.json'
    if not pointer.is_file():raise FileNotFoundError(f'No recorded planning result for {name}. First run: python -m carla_rulebook plan {name}')
    path=_resolve_result_pointer(name,json.loads(pointer.read_text())['result_directory'])
    result=json.loads((path/'result.json').read_text())
    if result['scenario']!=name:raise ValueError('Result belongs to another scenario')
    if result['source_hashes']!={'route_sha256':ROUTE_HASH,'map_sha256':MAP_HASH}:raise ValueError('Result references a different map or route')
    data={}
    for profile in ('safety_first','corridor_first'):
        with (path/(profile+'.csv')).open(newline='',encoding='utf-8') as f:data[profile]=list(csv.DictReader(f))
        if not data[profile]:raise ValueError('Empty trajectory CSV')
    return path,result,data
