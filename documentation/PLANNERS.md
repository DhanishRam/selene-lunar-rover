# Replanning on the SELENE reference grid

All three planners agreed on the optimal cost at every stage. After the first wall appeared, D* Lite repaired the route with **555 expansions**. A* used **923** and Dijkstra used **1,823**. A* still finished faster on each wall edit in this local run.

This standalone benchmark uses the [supplied 41 × 61 map](../data/SELENE-terrain.csv). The rover continues to use [energyRoute](../navigation/energyRoute.m) for its directional energy estimate. The benchmark makes no changes to mission records.

## Reproduce the comparison

Run from the project root in base MATLAB. The commands leave the saved measurements intact.

```matlab
T = comparePlanners();
disp(T)
setupSelene
checkReplanning()
```

[Full measurements](evidence/planners.csv) include each planner's start, map edits, reachability, route length, cost, expansions and median milliseconds. The last three columns below count expansions.

| Stage | Newly changed cells | Steps | Optimal cost | Dijkstra | A* | D* Lite |
|---|---:|---:|---:|---:|---:|---:|
| Initial | 0 | 96 | 108.045 | 1,985 | 1,568 | 1,532 |
| Moved | 0 | 48 | 54.108 | 1,122 | 377 | 0 |
| Partial wall | 11 | 72 | 114.942 | 1,823 | 923 | 555 |
| Extended wall | 1 | 74 | 118.688 | 1,837 | 956 | 409 |
| Closed wall | 9 | — | No route | 1,061 | 1,061 | 423 |
| Reopened | 10 | 72 | 114.942 | 1,823 | 923 | 235 |
| Unchanged | 0 | 72 | 114.942 | 1,823 | 923 | 0 |

The start moves from `[2 20]` to `[30 40]` along the initial route. The goal stays at `[58 20]`. At x = 32 the comparison blocks y = 21 through 40, then y = 20 as well, then the entire column. Reopening restores the partial wall and preserves the original terrain obstacles. A final identical query tests reuse. Edit counts include only cells whose occupancy changed since the preceding stage.

Each cardinal move costs `1 + 3 * terrain_penalty` at the destination. The first cell is free. [comparePlanners](../comparePlanners.m) checks route endpoints, adjacency, obstacle avoidance, repeated cells and the sum of entry prices. It checks each result against Dijkstra within 0.000000001 and checks for identical output across repeated calls to each planner. An unreachable route returns an empty path and infinite cost.

## Reuse the search

```matlab
setupSelene
m = loadReference();
price = 1 + 3*m.penalty;
[path,cost,expanded,s] = dstarLite(m.blocked,price,m.start,m.goal);
wall = m.blocked;
wall(22:end,33) = true;
[detour,cost,expanded,s] = dstarLite(wall,price,[30 40],m.goal,s);
```

[D* Lite](../navigation/dstarLite.m) searches backward from the goal. It stores each cell's cost estimate `g`, its one-step estimate `rhs` and a priority queue of cells where they disagree. Moving the start adjusts the key offset. Changes in occupancy or price trigger updates at the affected cells and their predecessors. Pass the returned state back after each edit. Omit the state for a new goal or grid size.

[checkReplanning](../tests/checkReplanning.m) covers the seven stages, asymmetric prices, increases and decreases, blocked and restored endpoints, a rounding regression and 60 seeded changes of position, occupancy and price.

## Reading the timing results

The [grid searches](../navigation/gridRoute.m) start fresh and count each finite queue removal, including the goal. D* Lite counts each queue removal that updates `g`. Refreshing a stale key is excluded. A cell can be expanded more than once. Even with zero expansions, checking for changes and extracting a route take time.

The CSV records MATLAB R2026b Update 3 on Apple silicon. Each row discards one warm-up call and takes the median of five timed calls with identical inputs, including the incoming cache. Only one resulting state advances to the next stage. Timing includes planner setup, map comparison where applicable and route extraction. Map loading, test assertions outside the planner and CSV export are excluded. System load varied during the run. The dense queue scans all cells to find its minimum, so fewer expansions do not guarantee lower elapsed time. These measurements describe one small grid.
