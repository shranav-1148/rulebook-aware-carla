"""Canonical CLI. Scenario settings live in JSON, not command-line flags."""
import sys
from pathlib import Path
from . import project


def main(args=None):
    args=list(sys.argv[1:] if args is None else args)
    command=args.pop(0) if args else 'help'
    scenario=args.pop(0) if args else 'encounter'
    if args:
        raise SystemExit('Too many arguments. Use: python -m carla_rulebook <command> [scenario]')
    if command=='setup':
        print('Canonical assets:',project.import_data(Path.cwd()))
    elif command in ('plan','plan-all'):
        from .original import execute
        for name in (project.names() if command=='plan-all' else [scenario]):
            dest,report=execute(name)
            print('Original Rulebook result:',dest)
            print('Time-aligned separation:',report['divergence']['max_time_aligned_separation_m'],'m')
    elif command in ('proxy','proxy-all'):
        for name in (project.names() if command=='proxy-all' else [scenario]):
            dest,report=project.plan(name)
            print('PROXY result (not original Rulebook):',dest)
            print('Time-aligned separation:',report['divergence']['max_time_aligned_separation_m'],'m')
    elif command=='audit':
        from .original import audit_existing
        audit_existing(scenario)
    elif command=='capture':
        from .capture import capture
        capture()
    elif command in ('show','record','inspect'):
        from . import carla_view
        carla_view.run(scenario,mode=command)
    elif command=='help':
        print('Canonical CARLA–Rulebook integration (no legacy experiment scripts)')
        print('  python -m carla_rulebook setup            # one-time map/route COPY')
        print('  python -m carla_rulebook plan encounter   # ORIGINAL solver in WSL rpp_solver')
        print('  python -m carla_rulebook plan-all         # original solver, all cases')
        print('  python -m carla_rulebook proxy encounter  # earlier validated comparison baseline')
        print('  python -m carla_rulebook audit encounter  # inspect latest saved candidates; NO replan')
        print('  python -m carla_rulebook inspect          # isolated CARLA preflight in Windows')
        print('  python -m carla_rulebook show encounter   # replay most recent selected run')
        print('  python -m carla_rulebook record encounter # record most recent run to MP4')
        print('  python -m carla_rulebook capture          # passive CARLA observation')
        print('Scenarios: '+', '.join(project.names()))
    else:
        raise SystemExit(f'Unknown command: {command}. Use help.')

if __name__=='__main__':main()
