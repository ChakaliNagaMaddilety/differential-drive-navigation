# 2D Autonomous Mobile Robot Simulation with Obstacle Avoidance and Path Planning

**A Python-Based Differential Drive Robot Navigation and Simulation System**

How can a two-wheel robot drive from (1, 4) to (11, 4) when the straight line crosses several barriers? This project separates choosing a route, commanding wheels and checking the resulting motion. The goal is to measure how much extra travel each layout requires and verify arrival with a finite robot footprint.

![Slalom final pose and range returns](results/map-3.png)

## Simulation Demo

![Autonomous Robot Navigation](slalom.gif)

## Run locally

Use Python 3.11 or 3.12 with a desktop Matplotlib backend for playback. NumPy handles ray geometry, Matplotlib draws the simulation and Python's heapq and unittest handle search and testing. No hardware or services are required.

Extract the ZIP, open the folder containing main.py in VS Code and run in Windows PowerShell.

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py
```

On Linux or macOS use the following commands.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python main.py
```

Select the virtual environment in VS Code. With that environment active, use these commands or substitute the Windows interpreter path above.

```bash
python main.py --case 1
python main.py --case 2
python main.py --case 3
python main.py --report
python -m unittest discover -v
```

Default playback shows map 3. Close the figure to exit. The simulation runs first, then replays recorded poses at a nominal 100 ms per frame. Rendering speed depends on the computer. Report mode runs without a display and rewrites all three PNGs and the [report](results/performance_report.txt). If no window appears, check that your Python installation includes Tk support and that MPLBACKEND is not set to Agg.

## Results

Each map measures 12 × 8 m. Click a scenario for its final screenshot.

| Scenario | Simulated s | Planned m | Driven m | Circles detected | Efficiency | Outcome |
|---|---:|---:|---:|---:|---:|---|
| [1 · Open corridor](results/map-1.png) | 12.0 | 10.00 | 10.00 | 3/3 | 100% | Arrived |
| [2 · Obstacle field](results/map-2.png) | 20.8 | 12.22 | 12.22 | 4/5 | 81.85% | Arrived |
| [3 · Slalom](results/map-3.png) | 37.8 | 19.78 | 19.78 | 9/9 | 50.56% | Arrived |

All three runs started 10 m from the goal and ended 0 m away at report precision, with zero colliding poses and zero rejected steps. The slalom requires passing above, below and above three barriers. Efficiency measures directness, so a necessary detour lowers the score even if the route is optimal on the grid.

- Time equals completed steps × 0.1 s, including turns. Each 0.25 m straight edge takes three ticks at the speed cap because the last move is shortened.
- Planned and driven lengths sum consecutive Euclidean distances over waypoints and recorded poses respectively. They agree because the ideal controller aligns and lands exactly on each waypoint.
- Efficiency equals 100 × initial Euclidean distance / driven distance on arrival. Failed runs have no efficiency value.
- Detection counts unique circle IDs returned across all scans. Walls are excluded. Overlapping circles count separately. A circle outside beam range or hidden behind another can go unseen.
- A collision counts a recorded pose touching or overlapping a wall or circle. A blocked step counts a proposed unsafe sweep rejected before motion. Arrival requires remaining distance at most 0.000001 m and stops both wheels. The default timeout is 2,000 ticks.

## Architecture and mathematics

The entry point main.py calls navsim.simulation.run and passes the route and history to navsim.plot.render. All distances use meters and control angles use radians.

1. **world.py** defines circles and bounds. **planner.py** samples a 0.25 m grid, inflating obstacles by the 0.22 m body radius plus 0.12 m clearance. A* pops the smallest estimated total cost f = g + h. Here g is the best known travel cost and h is straight-line distance to the goal. This lower bound directs search without overestimating remaining grid cost. Eight neighbors allow diagonal travel. Both adjacent axial cells must be free for a diagonal. Every edge is checked geometrically. Parent pointers recover the route. Invalid endpoints or no route raise ValueError.
2. **sensor.py** casts 36 simulated rays from the center over 360 degrees. For unit direction u and center offset c, the near intersection is t = c·u − √((c·u)² − ‖c‖² + r²). Ignore negative discriminants and backward hits. The nearest circle or wall wins. A miss returns the range cap (2.2 m) and ID −1. Walls use −2. Pass reach and beams to scan to change these defaults.
3. **controller.py** wraps target bearing minus heading into [−π, π). Turn at up to 2 rad/s, then drive at up to 1 m/s. A forward return below 1.1 m halves the speed cap. Each command is clipped to the remaining turn or travel. Inverse kinematics give left and right wheel rates (v ∓ ωL/2)/R.
4. **drive.py** converts wheel rates to rim speeds using R = 0.06 m. With track L = 0.36 m the forward Euler update is

```text
v = (v_right + v_left) / 2
ω = (v_right - v_left) / L
x_next = x + v cos(θ) Δt
y_next = y + v sin(θ) Δt
θ_next = wrap(θ + ω Δt)
```

5. **simulation.py** checks each proposed segment before accepting it. Project each circle center onto the segment, clamp to its endpoints and compare the closest distance with the combined radii. Check both endpoints against inset walls. This catches crossing between samples. **plot.py** reconstructs scans for display. The yellow dashes lie over the wider teal track.

## Scope and next steps

This is a software-only 2D simulation. It assumes a known static map, perfect pose, ideal motors and noiseless synthetic measurements. Global avoidance comes from the map. Range readings regulate speed. There is no online mapping or dynamic replanning. The grid limits available headings and turn costs are excluded from A*. A useful next experiment is to add bounded encoder noise, measure tracking error and compare a continuous steering controller. Hardware validation remains future work.

## Author

[Chakali Naga Maddilety](https://github.com/ChakaliNagaMaddilety) · Electronics and Communication Engineering, SRM University AP · Class of 2027

[MIT license](LICENSE) · [Demo and viva guide](INTERVIEW.md)
