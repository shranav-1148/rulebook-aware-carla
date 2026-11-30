"""Run canonical scenarios using a minimal command interface."""
import sys
from pathlib import Path
from . import project


def main(args=None):

    # Configure args: if no args then reroute to help and encounter
    # Extract command and scenario from the command line args first command and then scenario
    args=list(sys.argv[1:] if args is None else args)
    command=args.pop(0) if args else 'help'
    scenario=args.pop(0) if args else 'encounter'

    # Too many args
    if args:raise SystemExit('Too many arguments. Use: python -m carla_rulebook [setup|plan|plan-all|capture|inspect|show|record|help] [scenario]')


    if command=='setup':
        # Run from D:\\carla-rulebook, where your source data already exist.
        print('Copied canonical scenario assets:',project.import_data(Path.cwd()))
    elif command=='plan':
        # Motion planning
        dest,report=project.plan(scenario)
        print('Saved:',dest,'\nPlanner: PROXY (not original Rulebook)')
        print('Max separation:',report['divergence']['max_time_aligned_separation_m'],'m')
    elif command=='plan-all':
        # motion planning all scenarios
        for name in project.names():
            dest,report=project.plan(name)
            print(name,':',dest,', separation:',round(report['divergence']['max_time_aligned_separation_m'],3),'m')
    elif command=='capture':
        # Capture motion planning execution in CARLA
        from .capture import capture
        capture()
    elif command in ('show','record','inspect'):
        # Record the captured CARLA simulation
        from . import carla_view
        carla_view.run(scenario,mode=command)
    elif command=='help':
        # Printing help instructions if no args found or want help
        print('Canonical CARLA–CommonRoad integration. No archived experiment scripts required.')
        print('  python -m carla_rulebook setup             # copy scenario map/route DATA once')
        print('  python -m carla_rulebook plan encounter    # offline proxy planning')
        print('  python -m carla_rulebook plan-all          # all available scenarios')
        print('  python -m carla_rulebook capture           # passive stable CARLA scenario capture')
        print('  python -m carla_rulebook inspect           # CARLA read-only preflight')
        print('  python -m carla_rulebook show encounter    # CARLA physics-disabled replay')
        print('  python -m carla_rulebook record encounter  # clean MP4 of the replay')
        print('Scenarios: '+', '.join(project.names()))
    else:raise SystemExit(f'Unknown command: {command}. Use help.')

if __name__=='__main__':main()
