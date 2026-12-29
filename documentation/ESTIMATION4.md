# Delayed landmark fixes in SELENE 4

At 0.10 s of landmark delay, using the observation time reduced planar position RMSE from 0.2255 m to 0.1904 m on 12 development recordings. The largest individual error grew from 0.9413 m to 1.0288 m. Both filters produced identical outputs with zero delay.

## Reproduce the comparison

From the repository root in MATLAB, run

```matlab
setupSelene
[summary,rows] = checkEstimate4();
disp(summary)
disp(rows(rows.delayS == .5,:))
```

The check records one combined-fault drive per seed from 6301 through 6312 using `selene3Config` with varied terrain, fixed rules and zero added packet delay. Each record supplies five paired replays. Only the landmark ID, range and bearing move later in time. Wheel, gyro and other sensor histories, controller actions and recording lengths stay fixed. Packets that would arrive after a recording ends are omitted from both filters.

The original EKF applies a fix to the pose at receipt. The timestamped EKF applies it to the pose when acquired and replays motion to the present. Each filter sees the same delivered measurements. Scoring compares the current pose returned at each tick with simulator truth offline. Earlier errors remain in the score even when later updates improve the estimate.

For each recording, take the mean squared Euclidean position error across ticks. Average those 12 values equally, then take the square root. Each delay covers 25,856 ticks in total. The acceptance columns count landmark updates that passed the innovation gate.

| Delay (s) | Delivered | Original accepted | Timed accepted | Original RMSE (m) | Timed RMSE (m) | Original peak (m) | Timed peak (m) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 1,214 | 1,213 | 1,213 | 0.1864 | 0.1864 | 1.0095 | 1.0095 |
| 0.10 | 1,212 | 1,136 | 1,211 | 0.2255 | 0.1904 | 0.9413 | 1.0288 |
| 0.25 | 1,212 | 903 | 1,211 | 0.3630 | 0.1967 | 1.2714 | 1.0575 |
| 0.50 | 1,210 | 501 | 1,209 | 6.1105 | 0.2081 | 35.5011 | 1.1039 |
| 1.00 | 1,202 | 362 | 1,201 | 3.5403 | 0.2335 | 30.9241 | 1.1129 |

The timestamped filter reduced RMSE on each of the 12 recordings at each nonzero delay. The original filter's unusually high 0.50 s aggregate reflects two large errors. On seed 6312 it accepted just 4 of 126 fixes and reached 18.29 m RMSE. On 6304 it accepted 7 of 108 and reached 10.29 m. Median per-record RMSE at that delay was 0.740 m for the original filter and 0.218 m for the timestamped one. These paired replays isolate the estimator. They cannot establish how changing the controller's inputs affects arrivals, clearance or battery use in a live drive.

## Online interface

```matlab
% Set history = [] before the first tick.
[x,P,w,ok,drift,corr,history] = v4.estimate(x,P,w,z,L,c,history,k,stamp);
```

Use the previous tick's state, covariance and wheel pose, the current sensor row, the surveyed landmarks and onboard settings. Supply consecutive arrival tick `k` and the acquisition tick carried by the delivered landmark packet. With no packet, use `stamp = 0` and `z(5) = 0`. The filter needs no simulated delay setting, fault schedule or ground truth.

A circular buffer holds each tick's prior state, covariance, wheel pose and three motion channels. At the standard 0.05 s step it retains 41 slots, including the current tick. The maximum accepted lag is 40 ticks or 2 s. For a delayed fix, the filter restores the acquisition prior and runs the original prediction and innovation gate there. On acceptance it refreshes every intervening prior in chronological order. Two consecutive packets delayed by more than one landmark period can therefore share part of the replay interval. At most 41 prediction steps are needed on a tick.

Accepted timestamps increase strictly. This lets motion replay proceed without applying any intervening landmark correction twice. The tradeoff is that an older packet arriving after a newer accepted one is discarded even if its acquisition time is still in the buffer. One landmark packet per acquisition tick is supported.

| `history.status` | Effect |
|---|---|
| `none` | Motion prediction only. |
| `accepted` | Updated using the landmark at acquisition. `history.lastAccepted` holds that acquisition tick. |
| `rejected` | Innovation failed the original EKF gate. Keep the current prediction and retain the previous acceptance time. |
| `duplicate` | An attempt at this acquisition tick already passed through the gate, including a rejected attempt. |
| `outOfOrder` | A newer fix was already accepted. |
| `stale` | Acquisition predates retained history. |
| `future` | Acquisition time is later than the current tick. |
| `invalid` | Missing or malformed timestamp, identifier, range or bearing. |

Only `accepted` returns `ok = true`. The longitudinal correction `corr` refers to acquisition. On other ticks it is NaN. Use acquisition times to compute correction intervals and landmark age. The returned state, covariance, wheel pose and gyro disagreement always refer to the current tick.

The check compares all six filter outputs exactly at zero lag and checks covariance symmetry and positive definiteness throughout the replays. A separate synthetic sequence checks rejection paths, ring wraparound, overlapping late fixes and the two-second boundary. Each accepted replay must exactly match chronological processing of only the packets received so far.
