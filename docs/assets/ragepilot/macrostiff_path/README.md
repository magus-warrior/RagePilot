# Camry · MacroStiff right lean and Apex v66 recovery

[Open the 7.25-second recording as a CSV](path.csv). Both lane probabilities stayed above 90%. Lateral control was active with no steering override, blinker or lane change.

| Time | Model path 12 m ahead | Estimated vehicle position |
|---:|---:|---:|
| 2.66 s | 21.4 cm right | 21.2 cm right |
| 2.81 s | 21.9 cm right | 18.9 cm right |
| 6.16 s | 10.8 cm right | 0.2 cm left |

Apex tracked the midpoint for 581 control ticks. At 6.16 s it requested less right curvature than the model (0.00140 vs 0.00334 m⁻¹). Midpoint tracking ended at 6.17 s as speed fell below 10 m/s. The estimate reached 7.6 cm left after handoff and finished 3.7 cm left.

The CSV uses positive offsets for left. At each distance, path offset is the midpoint of the two lane lines minus the predicted path's lateral coordinate. The three `*_y_m` columns are sampled at `lookahead_m`. The [lane fit](../../../../selfdrive/toad_modeld/path_recovery.py) includes a 4 cm camera correction in `vehicle_left_cm`. The uncorrected near midpoint, `raw_near_left_cm`, moved from 25.2 cm right at 2.66 s to 3.8 cm right at 6.16 s.

## Recorded telemetry

The two Zstandard files contain JSON lines with relative times and frame numbers. Run from the repository root.

```sh
python3 tools/camry_drive_view.py --read docs/assets/ragepilot/macrostiff_path --at 3
python3 tools/camry_drive_view.py --read docs/assets/ragepilot/macrostiff_path --at 3 --steering
```

- [samples.zst](samples.zst) contains 146 model frames. Each `lines` array holds the left marking, right marking and predicted path as separate pairs of x and y arrays in metres. Controller snapshots have their own `age_s`.
- [steering.zst](steering.zst) contains 729 steering samples. Compare `target` and `sent` from the same output packet in CAN units. The normalized `req` can already refer to a newer command. Use `ts` for individual message times in nanoseconds relative to the first model frame.
