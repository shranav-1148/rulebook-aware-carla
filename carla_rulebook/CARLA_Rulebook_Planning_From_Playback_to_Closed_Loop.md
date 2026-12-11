# CARLA Rulebook planning — from trajectory playback to repeated closed-loop driving

Run these commands in the **VS Code PowerShell terminal** from `D:\carla-rulebook`. They use the project's Windows virtual environment and compiled `planner.exe`. For simulation commands, start CARLA 0.9.16 with Town01 loaded in an empty, asynchronous world. Let each command finish before starting the next.

The paths below identify your recorded runs. Reruns create new numbered folders. To replay or compare a new result, substitute the scenario name, CSV path, or run folder printed by that command.

## 1. Plan and replay the saved Town01 encounter

Generate a safety-first trajectory from the saved encounter and print the maneuver count, progress, and output CSV. This first command runs offline.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.planning_planner_run --solver .\planner.exe --scenario encounter --profile safety_first
```

Replay the trajectory from your original run in CARLA. The vehicle follows the recorded poses with physics disabled.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.carla_view .\runs\planning_encounter\run_001\safety_first.csv
```

## 2. Capture a moving encounter, then plan and replay from it

Capture one moving frame. The terminal prints its measured speed, footprint difference, and saved scenario name.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.capture --moving
```

Plan and replay using your recorded frame 26066. To use the capture you just made, replace `live_encounter_003` with its printed name.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.planning_planner_run --solver .\planner.exe --scenario live_encounter_003 --show
```

## 3. Run live shadow planning

**One decision.** Measure the live state, call the solver, and display the selected trajectory with the same ego vehicle and cone present.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.capture --moving --shadow --solver .\planner.exe
```

**Two decisions.** Plan at A, let the vehicle coast for ten ticks, plan again at B, and draw both trajectories.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.capture --moving --shadow --replan --solver .\planner.exe
```

## 4. Drive one saved plan under vehicle physics

Track decision A from your recorded two-frame run. Pass the folder containing both the scenario and selected CSV. The command prints tracking error, progress, and sampled cone clearance.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.track .\runs\planning_replan\run_004\A
```

## 5. Drive and replan once under closed-loop control

Drive ten ticks under A, measure the resulting state, switch to B on that frame, and track B for its full eight-second horizon.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.capture --moving --closed-loop --solver .\planner.exe
```

## 6. Drive with repeated safety-first replanning

Replan every ten control ticks. A complete run produces 17 decisions and 170 commands over 8.5 simulation seconds. Your recorded successful baseline is `runs\planning_repeat\run_002`.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.capture --moving --closed-loop --repeat --profile safety_first --solver .\planner.exe
```

## 7. Compare both priorities on identical saved graphs

For each of the baseline's 17 measured states, build the graph once and run both priorities. The terminal prints how many selected paths differed across the eight-second horizon and during the first half-second. This comparison runs offline.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.compare_priorities .\runs\planning_repeat\run_002 --solver .\planner.exe
```

## 8. Drive with repeated corridor-first replanning

Use the same Town01 encounter and replanning schedule with corridor offset as the highest-priority rule. Your recorded corridor-first run is `runs\planning_repeat\run_004`.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.capture --moving --closed-loop --repeat --profile corridor_first --solver .\planner.exe
```

## 9. Compare the two driven trajectories

Pass the safety-first folder first and the corridor-first folder after `--driven`. This offline command prints the initial states, driven centerline offsets, minimum sampled clearance, intersections, and actual route progress.

```powershell
.\.venv\Scripts\python.exe -m carla_rulebook.compare_priorities .\runs\planning_repeat\run_002 --driven .\runs\planning_repeat\run_004
```

## Print results from the recorded runs

Each command below reads an existing result in PowerShell. They can be run individually with CARLA closed.

**Fixed-plan tracking summary**

```powershell
Get-Content .\runs\planning_tracking\run_001\summary.json -Raw
```

**Single-handoff closed-loop summary**

```powershell
Get-Content .\runs\planning_closed_loop\run_001\summary.json -Raw
```

**Repeated closed-loop summaries, safety-first then corridor-first**

```powershell
Get-Content .\runs\planning_repeat\run_002\summary.json -Raw
Get-Content .\runs\planning_repeat\run_004\summary.json -Raw
```

**Frame-by-frame comparison of selected paths**

```powershell
Import-Csv .\runs\priority_comparison\run_001\same_graph_comparison.csv |
    Format-Table decision, frame, candidates, same_path, max_separation_m, first_half_second_max_separation_m -AutoSize
```

**Driven comparison, including all saved metrics**

```powershell
Import-Csv .\runs\priority_comparison\run_002\driven_comparison.csv | Format-List *
```
