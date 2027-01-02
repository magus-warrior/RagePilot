[Current 3D player and reconstruction](drive/README.md) · [Paired accessory](../README.md)

# Apex Vision replay lab · version 5

This private viewer has no connection to vehicle commands. Keep recordings, credentials and generated pages outside the checkout. Consult the local shared handoff for the current preview, data locations and rollback procedure.

## Compare the lead and the person

Try walk 461, 485, 513 and 590 in Split. At 485 the full image misses both people. Toggle **Pi detail** to see the two additional detections. Left and right crops use L and R track numbers and dashed boxes. The camera candidate and recorded lead are separate. Neither determines whether the person is in the path. At 513 the walkers have disappeared at the sedan. The loss message refers to a past observation. No hidden figure is placed. At turn 498 the primary slot was empty and the person at the minivan was to the right of the projected path. Try rider 285 to see the bicycle evidence and rain 711 to see a false person box on an SUV.

The upper three timelines mark an image candidate, a logged lead and additional crop boxes. The two-frame and Smooth switches change the drawing. The comparison strip uses current observations and earlier frames. The lower observation strip and counts always refer to the original full frame.

- The camera estimate needs the recorded calibration. It tests vehicle width, aspect, repeated observation and lateral position against the model path, then sufficiently strong lane pairs where the path ends. A near centered box is a weaker cue if neither is available. Repeated paired white lights can help reject an oncoming vehicle when one headlight goes missing. Ambiguous ties have no candidate.
- The new comparison uses the latest road sample at or before the frame, up to 150 ms old. The existing scene drawing uses the nearest sample. For a positive comparison, the estimated rear contact must be within 1 m laterally and within the larger of 1.7 m or 20% of estimated depth longitudinally after the 1.52 m radard camera offset. This is an experimental consistency test. The two estimates can share camera evidence.
- A 20 Hz diagnostic record must match the model frame and timestamp of its own drive. Reject invalid, missing or old publications. Only a valid primary slot absence counts as empty. Model-only and radar-backed targets use separate labels. Walk uses the last uniquely matched 5 Hz positive observation with the same gap, track and lateral coordinate. It cannot establish empty slots. Cross has no matched trace, so its lead status is unknown.
- Ground contact uses the lower center of a box and six pixels of vertical variation. A person can be closer than the vehicle or beyond it, on either side or overlapping the corridor. Uncertain order remains possible. The path band is one metre on each side plus the projected half box width and 20 cm. Beyond a car requires six metres of extra depth after the contact ranges. These are display heuristics. The motion cue describes movement toward a vehicle edge in the image. It gives no world velocity or intent.
- Crops require consecutive detections with scores of at least 0.35 and one of the last four at least 0.50. A standalone projection needs at least three. Near-duplicates share one placement. Narrow detections attached to the car body or wheel area can lack independent contact. Keep the boxes available for review. This can also leave a real, partially hidden person unplaced.

## Measurements

Of 523 distinct road samples at up to 10 mph with a logged primary lead, 465 camera positions agreed, four differed and 54 had no candidate. The turn accounts for 49 of those misses. Another 33 samples had an empty primary slot and 170 had no matching log. Across 6,720 frames at all speeds there were 3,745 agreements, 263 differences, 1,362 logged leads without a candidate, 629 empty slots and 721 unknown samples. Counts include repeated observations of the same targets. No independent collision or braking labels were available.

At walk 391–483, two 3D figures appeared on 43 of 93 frames with extra views, up from 23. There were none in 500–578. In rider, person and bicycle boxes supported a paired figure on 145 frames, up from 48. In the first crop trial a wheel on the left SUV in rain acquired 15 false person placements. The revised ground contact test left zero. At turn 504 a brief oncoming-car candidate disappeared when the lamp check considered earlier paired headlights. Across all frames that was the only change in camera vehicle selection. Full-image detections and original fitted scene data are retained. These checks measure coverage and particular failure cases.

On the Orange Pi 5, a separate loopback run of the normal detector on walk delivered 714 of 720 full-resolution frames within its 250 ms limit, with a median / p95 send-to-result time of 102 / 118 ms. The process tree used 1.16 CPU cores and the SDK recorded 28.87 ms average inference on one NPU core. The offline three-view tool reuses one MPP decode and three independent RKNN contexts. The final one-view and three-view runs on walk processed 17.69 and 17.61 frames/s, respectively. Three views used 2.29 CPU cores, 210 MiB peak worker RSS and reached 43.5 °C. The first three-view implementation managed 12.72 frames/s. All 720 frame results matched across the three-view scheduling changes. Offline runs retain every frame. They exclude the USB stream, live qRoad resolution and display latency. The paired receiver and sender are unchanged.

## People and low-speed stops

Start with walk frame 460 in Split, or play from 305 at half speed. Hide boxes clears the camera. The amber strip counts raw person boxes up to two, and the blue strip marks bicycle boxes. These strips stay independent of Smooth and the two-frame filter. The graph compares measured acceleration in mint to the recorded request in violet where available. Lines join nearby samples. Tap either plot to seek.

In walk the planner was already requesting deceleration as the car approached a stopped sedan. From frame 305 to 513 the car went from 9.77 mph to standstill over 10.4 s. Speed control was active and the brake pedal released at all 53 samples. The planner source changed from cruise to lead targets. The stop flag first appeared with standstill, at a recorded lead gap of 5.03 m. The strongest measured deceleration in this window was 1.11 m/s². This clip does not establish a pedestrian-triggered stop. The Pi analyzed the footage later.

The previous 3D duplicate filter merged two people into one on each of frames 455 through 464. Smooth now keeps separate observed person tracks when their centers are separated by at least half their mean image width. Two figures appeared on all ten frames. The full-frame baseline showed two fitted figures on 23 of 93 frames during frames 391 through 483. The sedan blocks the view, and the track on the other side is new. Reflections can still produce extra raw boxes. The cyclist clip shows one paired figure for frames 204 through 251 when two current boxes line up. The original individual camera classes remain available. The pair is an estimate. Outside that interval the detector often sees only a person. At turn frame 498 the person stands at the open door of the white van on the right at a recorded 9.4 mph.

## Try these frames

Use 3D only, Split or Inset. Full screen keeps playback, stepping, speed and seeking controls. Drag to orbit and tilt, or return to Follow or Top. Tap a car or camera box to inspect the track, estimated facing and its cue. IDs and map branches can be hidden independently. Save offline replay exports the selected clip including its camera footage. URL parameters include clip, frame, view (solo, split, inset) and pose (follow, top, angle).

| Clip | Part and frame offsets, end excluded | Review frames | Frames | Raw entries and exits | Fitted |
| --- | --- | --- | ---: | ---: | ---: |
| walk | 16 from 780 to 1200 then 17 from 0 to 300 | 330 curb, 460 together, 513 stopped, 590 reappearance | 720 | 317 | 79 |
| rider | 273 from 0 to 1200 | 150 waiting, 230 bike, 300 accelerating, 1140 stopped | 1200 | 226 | 54 |
| night | 279 from 720 to 1200 then 280 from 0 to 720 | 557 mixed signals, 655 crossing, 836 change, 1130 streetlamp | 1200 | 422 | 114 |
| queue | 290 from 180 to 900 | 205 rear-window detection | 720 | 44 | 18 |
| traffic | 292 from 0 to 720 | 330 adjacent lanes, 480 oncoming | 720 | 189 | 31 |
| rain | 286 from 480 to 1200 | 117 reflection, 647 queue | 720 | 182 | 34 |
| turn | 294 from 480 to 1200 | 498 at the van, 600 broadside minivan | 720 | 503 | 135 |
| cross | 271 from 0 to 720 | 25 and 45 leftwards, 335 and 431 rightwards | 720 | 20 | 8 |

## What is estimated

Camera placement projects the box bottom center to an assumed flat road with the recorded narrow-camera pose. Clipped boxes, weak observations, flat reflections and a small person box high inside a stronger vehicle box can lack an independent contact. Keep those observations visible in camera review. The rendered dimensions, materials, lamp styling and map widths are illustrative. Positions, facing, map alignment and pedestrian detections can be wrong. Do not infer clearance.

Broadside vehicles can span more than the previous 4.2 m limit. For sufficiently wide, tall profiles the cap is 8.8 m. Width and aspect suggest an axis. Direction requires additional evidence from compensated motion, consistent paired white or red light pixels, or a repeated red bias at one end. A short stationary-camera crossing can resolve from concordant movement of both unclipped edges on five contiguous raw images. Missing or old motion breaks the integration segment. The cross clip lacks a matching motion trace and only uses motion estimates when the recorded speed supports a stopped camera. A chevron indicates estimated facing. Gray vehicles have uncertain facing. Direction estimation uses offline windows of up to 16 frames on either side and a local vote. Raw mode switches the positions to observations while retaining any available offline pose inference.

The blue strip follows the recorded model path. Outer lanes and road edges use their own confidence. Previous line origins can extend behind the car by up to six metres with continuous measured motion. Map draws approximate junctions from recorded street bearings and lane counts. The limit badge shows the recorded street limit. Amber marks the recorded lead and violet diamonds mark additional recorded radar contacts. These are separate from camera estimates and use different reference points. Road samples may be up to 150 ms from the displayed frame. Signals are in camera order without a lane or depth assignment. A green arrow can coexist with red through signals. The two-frame option can delay changes and still accept a bright streetlamp.

## Full-frame baseline

For the same 720 crossing frames the v2 mapper produced eight raw placements and no fitted tracks. Version 3 produced 64 raw placements and 63 fitted positions on four tracks. Frame checks against the video matched the crossing direction for IDs 4, 8, 22 and 26. Track 26 resolves for frames 429 through 433, then has no signed facing at the gap. This is a small spot check. A synthetic turn test also shows that uncompensated rotation produces a false crossing while compensated motion keeps the axis unsigned.

With Pi detail disabled, across 6,720 frames, 12,337 raw placements became 11,878 fitted positions including 492 interpolations. Smooth mode uses robust local fits up to ten frames on each side. Short gaps of at most four frames get a dotted ring. On 10,461 matched triples, the mean absolute longitudinal second difference was 0.833 m raw and 0.042 m fitted. Entries and exits fell from 1,903 to 473. These are display stability measures. Seven clips are at night and rider is in daylight and the maximum recorded speed was 48.5 mph. Accuracy, future-free tracking and braking performance remain unmeasured.

## Rebuild privately

1. Use one recording run per clip. The original six clips came from drive-0721ke9n-road. Walk is from review-f51eb244/dashcam and rider is from drive-0wih9574/footage. Use the .idx offsets at keyframes and exclude the end keyframe. Require the same run across a join. Select the matching .scene rows and shift their indices. Confirm the difference between model frame ID and clip index is constant.
2. On the Pi, use the approved release as the working directory for extract.py. Pass the private clip directory containing approach.hevc. Use the matching request count in the Clip constructor, 1200 or 720. This extracts JPEGs and objects.json through the replay sandbox. Run colors.py inside each clip directory and lamp_features.py with clip directories as arguments. Keep lights.json, lamps.json and the matching scene.json together per clip.
   For Pi detail, run zoom.py from the pinned Pi release against those same original clip folders. It uses the installed replay sandbox, checks the full-frame output against objects.json, and prints JSON. Redirect it to the corresponding private clip folder. Example for walk with the original v4 media on the Pi follows.

~~~bash
lab="$HOME/apex-road-lab/lab-v5"
cd "$HOME/.local/share/ragepilot-apex/versions/7a12a010ac518c21fd98"
umask 077
nice -n 12 /usr/bin/python3 -EsB "$lab/zoom.py" "$HOME/apex-road-lab/lab-v4/walk" > "$lab/walk/zoom.tmp" && mv "$lab/walk/zoom.tmp" "$lab/walk/zoom.json"
~~~

   Rider also uses lab-v4. Night uses ~/apex-road-lab and the remaining clips use their own folders directly under it. For detector timing, use --passes 1 with a separate output file.

3. Convert each clip with ffmpeg using input rate 20, scale 964 by 604, libx264, yuv420p, no B frames, GOP 20 and faststart. Confirm frame count, playback duration and 20 fps before pairing by presentation index. Name the output view.mp4. Use eight sibling folders named night, turn, traffic, queue, rain, cross, walk and rider. Put a private copy of the code alongside them in code.
4. From their parent, run the following. The sample extractor needs zstandard and a single matching log per call. Use only per-clip motions.json files. Different drives reuse frame numbers. Walk has no matching yaw trace. Its 5 Hz diagnostic samples were uniquely matched to all 180 scene rows by time within 100 ms and identical speed, acceleration, brake and longitudinal status. Time differences ranged from 39 to 70 ms. Without plan.json the request and stop flag remain unavailable.

~~~bash
clips="night turn traffic queue rain cross"
python -B code/motion_samples.py /data/toadpilot/drive-0721ke9n/samples.zst $clips
python -B code/motion_samples.py /data/toadpilot/drive-0wih9574/samples.zst rider
python -B code/lead_samples.py /data/toadpilot/drive-0721ke9n/samples.zst $clips
python -B code/lead_samples.py /data/toadpilot/drive-0wih9574/samples.zst rider
(cd walk && python -B ../code/match_plan.py /data/toadpilot/review-f51eb244/*011.jsonl 1798606466.1175253)
clips="$clips walk rider"
for clip in $clips
do
  (cd "$clip" && python -B ../code/map_scene.py)
done
python -B code/compare.py
python -B code/report.py
cd code
python -B -m unittest test_lab
python -B package.py $clips
~~~

5. For the Pi build, transfer only the private per-clip inputs and lab code. Run map_scene.py in each clip on the Pi, then transfer the resulting drive.json back for packaging. The script also runs locally. Run verify.py beside the standalone files on the Pi with its Playwright environment. It tests all eight downloads, inspection, seeking, cue samples, full screen, rotation, portrait and landscape sizing. For the temporary network preview use serve.py COMMA_IP VIEWER_IP with the existing dashboard server certificate and the authorized laptop address. Serve only the fixed allowlist.
