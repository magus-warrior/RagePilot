# Camry steering comparison — Apex v66

**December 24, 2026 · 2022 Toyota Camry Hybrid XSE**

Apex v66 was competitive in short steering tests. StarPilot at maximum strength had the lowest average simulated error. CarrotPilot made the smallest steering changes. The tests leave sustained centering and overall driving quality unresolved.

## What the driver felt and what the car recorded

The driver described Apex with MacroStiff as holding the middle on clear roads and handing turns to the model smoothly. In one MacroStiff session at 60% lane confidence, 1,593 qualifying 5 Hz samples averaged 11.42 cm from the estimated midpoint, with a 5.70 cm rightward bias. Error averaged 10.27 cm on straights and 14.98 cm on gentle curves. The session included 31.6% of qualifying samples within 5 cm and 44.1% beyond 10 cm.

These estimates use the near lane lines with both probabilities at least 0.60, width 2.7–4.3 m, lateral control active, speed at least 5 m/s and no driver steering, signal or lane change. No independent measurement verified the vehicle's distance from the paint. The other forks have no equivalent on-road measurement here.

## Matched simulation

Eleven saved clips supplied common model outputs and vehicle inputs. The table pools 160 checkpoints near the ends of one-second simulations. The faster subset contains 73 checkpoints in three clips. The reference is the midpoint between the raw near lane lines. Counts describe checkpoints, so they cannot establish how long a car stayed centered.

| Controller | Mean absolute error (cm) | Within 5 cm / 160 | Beyond 10 cm / 160 | Faster clips within 5 cm / 73 | Target jerk p95 (m/s³) | Command variation (units/s) |
|---|---:|---:|---:|---:|---:|---:|
| Apex 60% | 10.93 | 62 | 69 | 20 | 0.86 | 1,055 |
| Apex 90% | 10.83 | 63 | 67 | 20 | 1.13 | 1,013 |
| Solo | 11.07 | 61 | 66 | 17 | 1.54 | 892 |
| StarPilot off | 10.96 | 57 | 67 | 17 | 1.55 | 1,121 |
| StarPilot 1.5 | 10.60 | 59 | 64 | 18 | 1.69 | 1,152 |
| StarPilot 3.0 | 10.41 | 60 | 65 | 18 | 1.81 | 1,174 |
| CarrotPilot default | 10.95 | 59 | 66 | 17 | 0.47 | 745 |
| comma v1.0 | 10.96 | 57 | 67 | 17 | 1.55 | 1,121 |

The final two columns average clips equally. They measure changes in requested lateral acceleration and summed absolute changes in Toyota torque commands. Neither measures passenger comfort directly.

### Why the scoring reference matters

The saved offset includes a fitted lane estimate and approximately 4 cm of camera correction. Against the raw midpoint, the equal-clip average error for Apex 60% exceeded StarPilot Max by 0.53 cm (95% paired clip bootstrap interval 0.30–0.82). Against the saved offset the difference was 0.33 cm (−0.04 to 0.74). The camera's physical lateral offset was unverified. Neither interval includes vehicle-model uncertainty.

Physical deviations reset every second. StarPilot Max retained the recorded inside/outside 5 cm classification at 153 of 160 checkpoints and Apex at 149. Only eight classifications differed between those two controllers. This limits how much the results tell us about sustained left or right drift.

## How the model and lane control share steering

- **Apex** can take direct midpoint authority. A fresh feedback mismatch can trigger up to 150 ms of bounded withdrawal. Losing lane evidence can end direct control immediately.
- **StarPilot** adds a correction to model curvature. Its 8 cm deadband applies to path disagreement at lookahead. It does not define a guaranteed tolerance at the car. Lost qualification can trigger exponential decay with a 200 ms time constant. The test used zero offset, 0.5 model authority and pause on signal.
- **CarrotPilot** normally smooths model curvature. Optional lane mode checks speed and trajectory validity and requires more than 20 consecutive qualifying model frames. It blends a lane path with the predicted path and runs lateral predictive control. In two sections with usable midpoint estimates, error averaged 6.95 cm in default mode and 7.06 cm with lane mode. Only two eligible lane exits were available for follow-up. No improvement was established.

In fixed-input replay, direct Apex centering resumed within half a second after 49 of 61 exits following at least 100 ms of activity. StarPilot Max resumed a nonzero correction after 29 of 55 exits. A correction crossing zero can count as a StarPilot exit, so the two counts describe different events.

At those same 61 Apex exits, mean command variation in the next 200 ms was 232 units for Apex, 173 for Solo, 207 for StarPilot Max, 134 for CarrotPilot default and 201 for comma. In a separate simulation at 19 eligible Apex releases, the saved-offset error 400–490 ms later averaged 8.50 cm for Apex and 8.89 cm for Solo. The sample is small and the event selection favors examining Apex's own transitions.

## Owner reports

One [StarPilot discussion](https://www.reddit.com/r/Comma_ai/comments/1wz2gif/switched_to_starpilot_from_sunnypilot/) includes a driver reporting persistent left hugging and repeated lane departure warnings. Another reported improvement with an older model. A [2020 Prius Prime owner](https://www.reddit.com/r/Comma_ai/comments/1u3a942/now_on_starpilot/) described alternating left-right drift after switching forks. The [StarPilot feature announcement](https://www.reddit.com/r/Comma_ai/comments/1vexgug/we_brought_laneful_backsort_of/) describes the intended balance between model and lane authority.

The reports do not establish prevalence, the settings used, or behavior on a Camry running maximum strength. No comparably specific firsthand CarrotPilot left-bias report was verified. That search result says little about how frequently it occurs.

## Engineering opinion

Keep the stable Apex and MacroStiff combination as the baseline. Its strongest result is lower target jerk than either enabled StarPilot setting while reaching a similar number of near-center checkpoints. CarrotPilot deserves attention for reducing steering activity. The first Apex question is whether rapid reacquisition helps recover position or creates unnecessary steering reversals. Check the cause of each release and the next several seconds of wheel motion and lane error before changing the tune. The evidence does not justify a four-way everyday driving winner.

## Scope and revisions

The wheel response fit used 14,758 overlapping training windows and 6,069 validation windows from separate boots. One-second wheel-angle RMSE was 1.08° versus 1.46° holding the initial angle. One held-out boot did worse than that baseline. The simulation perturbed lane geometry and modeled the predicted path response while retaining recorded EPS feedback. Physical lane position and perception feedback remain unvalidated.

The component harness used common active intervals, steering limits and return timing. The selected clips lack predicted path uncertainty, which limits StarPilot's confidence-dependent behavior. A separate route replay used fuller messages, an assumed 320 ms delay, a 20 km/h optional Carrot threshold and a local compatible solver. MacroStiff and South Carolina v11 were separately run on 540 camera pairs. Camera timestamps did not support sustained speed alignment. The comparison does not measure complete native stacks or isolate the effect of switching networks.

| Source | Revision |
|---|---|
| Apex v66 | ceb1af7aa9ae02f786de3a888e309c44045f9ce5 |
| StarPilot stable | [b30674c9](https://github.com/StarPilotHQ/StarPilot/tree/b30674c9d9f14757ab8899d3749056b8e16559b5) |
| CarrotPilot recommended rolling branch | [37aecf1c](https://github.com/ajouatom/openpilot/tree/37aecf1c6f5d8a048a1a5a11dcfa6d0f375ff423) |
| CarrotPilot prebuilt | [62d00432](https://github.com/ajouatom/openpilot/tree/62d004320d5a8683b919379f16811a832a894cf5) |
| comma release-tizi v1.0 | [4cbaf87a](https://github.com/commaai/openpilot/tree/4cbaf87aa42dba546c8b9cc019bf1a6a6733d2e7) |
