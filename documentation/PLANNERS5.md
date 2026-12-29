# When fewer expansions still cost more time

In 21 development cases with a newly closed route cell, incremental repair visited **29.5% fewer states** in total than A* when counted by expansion events. Its Python implementation still took more wall time. Updating one-step costs, managing stale heap entries and propagating inconsistencies have real costs on a small graph. Timing the individual operations would be necessary to attribute the overhead.

## Controlled experiment

The [Python experiment](../tools/compare_plans5.py) compares Dijkstra, A* and reverse Lifelong Planning A* (LPA*) on the [same terrain](LUNAR5.md). All use the same directed edge costs, four-neighbour geometry, fixed endpoints, deterministic node IDs, reverse search direction, path extraction and path checks. The initial graphs use all 25 windows each of Site01 and Site04. Site20 and Site23 are excluded. No map or path is rejected for slow performance.

Of 50 original queries, 29 had blocked endpoints and 21 yielded a path. The 29 preflight rejections remain in the raw data with zero expansions. For the 13 reachable Site01 and 8 reachable Site04 cases, a separate untimed Dijkstra path determines a single cell to close at its middle index. All three planners then receive that identical closure, followed by the reopening of the same cell. Both changes test all incident edges. The static energy surface is held constant. This models a new occupancy constraint without a change in soil. All 21 paths remained feasible after the closure.

All three methods agreed exactly on reachability and integer route cost for **92 query stages** across five repeated passes. The 1,380 timed calls reflect repetition across methods and stages. There were 50 geographic windows, and reopened graphs have the initial geometry. Expanded states are summed over one pass. A state expanded again by a repair counts again. Stale priority queue entries do not count.

| Query | Method | Expansions | Median wall time (µs) | Median process CPU (µs) |
|---|---|---:|---:|---:|
| Initial, 50 | Dijkstra | 13,293 | 6.7 | 6 |
| Initial, 50 | A* | 2,251 | 7.0 | 6 |
| Initial, 50 | LPA* | 2,251 | 11.3 | 10 |
| Close, 21 | Dijkstra | 14,089 | 1,209.0 | 1,105 |
| Close, 21 | A* | 3,639 | 393.4 | 351 |
| Close, 21 | LPA* | 2,566 | 1,316.7 | 1,197 |
| Reopen, 21 | Dijkstra | 13,293 | 1,114.1 | 1,006 |
| Reopen, 21 | A* | 2,251 | 243.7 | 228 |
| Reopen, 21 | LPA* | 589 | 258.3 | 250 |

Initial medians are dominated by immediate endpoint rejections. Timings pool the five repetitions on each window. The timer covers per-query search setup or incremental repair, path extraction and verification. Graph preparation and reference edit selection occur outside the timer. The order rotates by window and repeat. The process ran under Python 3.13.5 on Apple silicon without dedicated CPU isolation. Timing is sensitive to competing work.

For paired comparison, first take the median of five repeated timings on each window. Then subtract A* from LPA* and average the 21 paired differences. On closure, the mean change was −51.1 expansions and +1,087 µs wall time. The respective 95% bootstrap percentile intervals were [−60.4, −42.9] and [+867, +1,424] µs. On reopening the wall-time difference was +54.7 µs [−2.1, +148.4]. These changes differ from subtracting the pooled medians in the table. The [analysis](../tools/lunar_stats.py) draws 10,000 paired tile resamples within the two fixed sites, seed 7166. These intervals describe sensitivity to the set of reachable windows. A systematic grid at two regions cannot characterize uncertainty for the entire Moon.

## Algorithms and limits

The comparison isolates the translational cost used in the lightweight model. One metre of motion contributes a baseline of 8/(0.86 × 0.965) + 6 + 8 × 0.035/0.965 joules. Add 8 times the destination penalty plus 9 times the positive elevation change. Each edge is rounded to the nearest nano-watt-hour. For A* and LPA* the Manhattan distance times the floored baseline edge cost is a consistent lower bound. Every reverse relaxation uses the original forward cost, preserving uphill directionality.

The LPA* queue is ordered by the smaller of the accumulated cost and its one-step backup, plus the heuristic, with that smaller value breaking ties. After a closure or reopening only incident vertices are updated directly. Inconsistencies propagate until the start is consistent and no better queue key remains. LPA* reuses search state within each repeat. Fresh searches allocate new state. See [Koenig, Likhachev and Furcy, 2004](https://doi.org/10.1016/j.artint.2003.12.001).

This is a point-agent shortest-path experiment. Heading costs, body inflation, adaptive clearance, vehicle dynamics, sensors and moving queries are outside it. No timing here measures the MATLAB controller or ROS 2. A change in expansion count cannot establish a change in mission energy or arrival rate.

## Verify

[All timed calls](evidence/v5/planner-trials.csv) · [Summary](evidence/v5/planner-summary.json) · [Paired contrasts](evidence/v5/planner-analysis.json) · [Independent forward Bellman-Ford checks](../tests/testLunarPlanner.py)

```sh
python3 -m unittest discover -s tests -p 'testLunar*.py' -v
python3 tools/compare_plans5.py --out results/planner5
```

Running without the output option refreshes the tracked trials and summary. Then run `python3 tools/lunar_stats.py` to refresh the contrasts and terrain support statistics. New timings will differ.
