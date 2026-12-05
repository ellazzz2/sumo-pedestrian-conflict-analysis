# Pedestrian–Vehicle Conflict Analysis at a Signalised Intersection (SUMO + Python)

A small simulation study comparing two signal designs at a four-arm signalised intersection, using **Post-Encroachment Time (PET)** as a surrogate safety measure.

![Comparison of scenarios](comparison.png)

## Research question

At signalised intersections, turning vehicles must cross crosswalks while pedestrians have a concurrent green. Does a **Leading Pedestrian Interval (LPI)**, which gives pedestrians a 5-second head start before vehicles, reduce pedestrian–vehicle conflicts, and what does it cost in delay?

## Scenarios

| Scenario | Signal design | Cycle |
|---|---|---|
| A: Baseline | Pedestrians and parallel vehicle movements receive green at the same time | 90 s |
| B: LPI | Each green phase starts with 5 s of pedestrian-only green; vehicles follow | 90 s |

Both scenarios use the same network, the same demand (random arrivals, 1 hour) and 5 random seeds each.

## Method

1. **Network**: one signalised intersection with sidewalks and crosswalks, built with `netconvert` from node and edge files.
2. **Simulation**: SUMO 1.28.0, 0.1 s time step, 1 hour of demand per run; trajectories recorded within 20 m of the junction centre.
3. **Conflict detection (Python)**: the junction area is divided into 1 m × 1 m cells. For each pedestrian–vehicle pair passing through the same cell, PET is the time between the first road user leaving and the second arriving. Events with PET < 3 s are counted as conflicts, PET < 1.5 s as severe conflicts.
4. **Efficiency**: mean vehicle and pedestrian delay (time loss) from SUMO trip information output.

## Results (mean of 5 runs)

| Indicator | A: Baseline | B: LPI |
|---|---|---|
| Conflicts per hour (PET < 3 s) | ~228 | ~165 (about −27%) |
| Mean vehicle delay (s) | ~26 | ~34 |
| Mean pedestrian delay (s) | ~41 | ~41 |

The LPI reduced pedestrian–vehicle conflicts by about a quarter, mainly between turning vehicles and pedestrians on the crosswalk, at the cost of higher vehicle delay. Pedestrian delay did not change. Severe conflicts (PET < 1.5 s) were too rare in this setting to compare.

## Limitations

- Simulated road users in SUMO follow the rules and never collide, so conflict levels are lower than in real traffic.
- The 1 m cell size and the PET thresholds are simplifications; a full study would calibrate them against literature and observed data.
- Only PET is computed; Time-to-Collision (TTC), which also uses speeds and headings, is a natural next step.

## Files

| File | Purpose |
|---|---|
| `intersection.net.xml` | Road network with sidewalks and crosswalks |
| `routes_1h.rou.xml` | 1-hour vehicle and pedestrian demand with random arrivals |
| `tls_lpi.add.xml` | Signal plan for scenario B (LPI) |
| `area.add.xml` | Polygon used to record trajectories near the junction only |
| `lesson3_compare.py` | Runs all simulations, computes PET and delays, draws the comparison |
| `lesson2_conflicts.py` | Single-run conflict analysis with a conflict location map |

## How to run

Requires SUMO (tested with 1.28.0) and Python 3 with `numpy`, `pandas` and `matplotlib`.

```bash
python lesson3_compare.py
```

Runtime is about 2–5 minutes. Outputs: `summary.csv`, `results_by_run.csv`, `conflicts_all.csv` and `comparison.png`.

## Author

Zhang Jingjie, MSc Urban Systems Engineering, University of Debrecen
