# Follow-up on five development slopes

This is a separate engineering study after the original navigation campaign and a one-metre pilot on Connecting Ridge 13. Keep the one-metre endpoint, 9 s duration, 20 Hz command loop and 0.21 m/s setting from that pilot. The question is how often a zero command still permits motion on sloping contact geometry. Only the two development regions are eligible. These measurements cannot change the frozen navigation results.

## Assignments

Start with the 20 development windows admitted by the native planner. For each, measure the highest bilinear elevation at the corners of a ±0.55 by ±0.30 m rectangle relative to the centre at (2,12). Choose the five lowest positive maxima, each below 7 cm, to leave initial clearance under an unrotated chassis. In order of tile ID they are Connecting Ridge 7, 13, 18, 20 and Shackleton rim 23. Shift the surface down by 75 mm relative to the centre at launch for every run. Gravity loads the suspension. This initialization is a test fixture and introduces an initial drop transient.

For each tile use sensor seeds 501 through 505, each once nominally and once with the command publisher suppressed from sample 48. These 50 short autonomous drives represent five terrain patches. Do not interpret them as 50 independent sites. Use the same ROS nodes with empty control state and newly initialized physics and sensor streams for each case. No intervention, retuning or case replacement.

## Endpoints

- Require 181 consecutive sensor samples from 0 to 9 s and a peak horizontal speed above 0.06 m/s. Record the final chassis speed, highest speed during the last 0.4 s, remaining distance to (3,12), elapsed wall time and energy estimate.
- Nominal passes require zero watchdog events, a final goal distance below 0.35 m and all last nine speeds below 0.025 m/s.
- For lost commands the watchdog must first trip on sample 52, keep both demands at zero for the rest of the test, and finish short of x = 2.8 m. The same final speed limit applies. Report message guard and motion checks separately.
- Preserve all failures. A software exception or missing trace is an incomplete run. A low terminal speed is insufficient to establish a static park. Exclude setup from the per-case simulated duration divided by wall time and label it accordingly.
