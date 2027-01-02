# Apex Vision measurements and limits

All results here come from the owner's Orange Pi 5, RK3588S, 8 logical CPUs, 3,922 MiB usable RAM and the vendor 5.10 kernel. Use the [development guide](DEVELOPMENT.md) to reproduce the measurements. This build is a local, display-only prototype.

## Owner recording

One raw road-camera recording contained 1,200 ordered HEVC access units, 40 independent keyframes with in-band headers, no B frames and a 1928 × 1208 visible area. MPP returned NV12 with 2,304-byte strides and offsets 0 and 2,801,664. GStreamer reported BT.709 and no explicit colorimetry field on that output. The test assigned the nominal 20 fps timestamps. Timing, publication delay, packet loss and phone performance in a moving vehicle are unknown.

The isolated daemon ingested the same 10.162 Mbps clip through disposable mutually authenticated loopback peers. Its result subscriber matched the original camera, session, stream, frame, sequence, timestamp and size. The display rejected results older than 250 ms. For consistency the same frames were used as each optimization was introduced.

| Test on this board | Decoded | Fresh returns | Per second | Median / p95 / p99 send to result, ms | CPU cores | Peak sampled RSS |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Serial INT8 | 1,200 | 614 | 10.24 | 137 / 159 / 177 | 0.85 | 139 MiB |
| One upcoming tensor while the NPU runs | 1,200 | 1,060 | 17.68 | 132 / 171 / 186 | 1.29 | 140 MiB |
| Shared RGBX input and reduced box arithmetic | 1,200 | 1,192 | 19.88 | 113 / 130 / 142 | 1.15 | 147 MiB |
| Same build, repeat | 1,200 | 1,193 | 19.90 | 110 / 130 / 142 | 1.16 | 147 MiB |
| Absolute pacing with bounded scheduling correction | 1,200 | 1,194 | 19.92 | 99 / 106 / 110 | 1.16 | 147 MiB |

The last three tests used 14.4–14.5% of eight logical CPU cores by CPU time. A Cortex-A76 core and a Cortex-A55 core have different performance, so this share cannot predict another workload's throughput. Whole-board CPU use including the test sender averaged 18.5–18.6%. Minimum available RAM was 2,831 MiB with the temporary player open. No process swap was observed. Peak sampled temperature was 39.8 °C. Hot, enclosed or sustained vehicle use needs independent testing.

The RKNN runtime reported mean device time of 28.7 ms per invocation. Across each nominal minute that was 57.0–57.1% of one assigned NPU core. Driver interrupt deltas were 1,193, 1,194 and 1,195 on that core and zero on the other two. This metric divides summed RKNN run time by the source duration. It excludes input preparation, decoding and tracking. It does not measure peak operations per second or predict linear scaling across cores. The detector uses MPP for decoding and the NPU for convolution. The Mali GPU has no inference role.

Ethernet negotiated 1 Gbps. The connected USB NCM device enumerated at 480 Mbps. The recorded payload averages 2.1% of the raw USB signaling rate. The nominal 256 kbps preview is about 0.05%. Protocol overhead and usable throughput must be measured separately. On the original paired transport the historical receipt-only tests passed 200 packets at each rate. Receipt RTT p50/p95/p99 was 4.97/5.89/6.74 ms at preview rate and 8.38/14.24/30.36 ms at full rate. The current receiver still acknowledges and discards payloads. No result bytes were added to its receipts.

## Offline playback and alignment

A separate offline player processes every image in order, buffering only a limited viewing window in RAM. It uses the exact frame for overlays. All 1,200 JPEG payloads and all 1,200 sets of metadata matched byte-for-byte or value-for-value between the original serial replay and the optimized replay. Analysis time fell from 151.2 to 61.8 seconds and the compressed window occupied 70.4 MiB. Streaming preparation permits viewing before completion. The browser regression exercises start, pause, seek, stepping, speed, fullscreen, narrow viewports, replay and changed overlay pixels. The traffic filter revealed five short intervals at 0, 16, 21, 49 and 59 seconds. Image differences over the minute confirm a mostly stationary scene. A longer moving clip is needed. With GDM inactive, the installed CLI completed two direct HDMI runs of 200 and 180 frames. The second run confirmed mpv opened /dev/dri/card0 with HDMI-A-1 connected, enabled and powered on. Physical screen appearance still needs an observer.

The recording produced 2,971 traffic light boxes, 201 car boxes and 3 stop sign boxes when counted over all frames. A single physical object can generate many boxes. The clip has no ground truth. The three stop sign observations were weak and isolated. There is no claim about the number of objects, signal color, range, relative speed or driving safety.

## Independent public-image check

The fixed set contains 137 landscape [COCO val2017](https://cocodataset.org/#termsofuse) images under the dataset's license ID 4, [CC BY 2.0](https://creativecommons.org/licenses/by/2.0/). Evaluation selected 121 with at least one non-person target category and the first 16 sorted negatives with no target labels. The manifest includes source URLs to the original Flickr images. It is stored with the optional local images under `baseline/validation/` and has SHA-256 `28b2a14248e0d2a577f402327322d6d47561bac46977efad02de41da9d58d18c`. Images matching the calibration set or public demo were excluded. The installer includes no evaluation images.

There were 948 non-crowd labels across the eight displayed categories. Of these 428 had original bounding box area below 32 × 32 pixels. Predictions needed score at least 0.25. Matching used descending score, class equality and at least 0.5 intersection over union, one detection per label. Crowd overlap was ignored using intersection over prediction area. A preview proxy first fits and pads the source into 526 × 330. Each path then letterboxes to 640 × 640. The original stills are at most 640 pixels on their long side. These are fixed-threshold image metrics. Neither the original nor the proxy measures the effects of an actual full-resolution camera, video compression or dashboard timing. The table records the original full-output evaluation timings before the faster native INT8 postprocessing.

| Input | Backend | Matched | Extra | Precision | Recall | Small recall | Median ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 526 × 330 proxy | ONNX CPU | 497 | 135 | 78.6% | 52.4% | 23.1% | 405.3 |
| 526 × 330 proxy | RKNN FP16 | 497 | 135 | 78.6% | 52.4% | 23.1% | 125.5 |
| 526 × 330 proxy | RKNN INT8 | 502 | 148 | 77.2% | 52.9% | 23.8% | 63.5 |
| Original | ONNX CPU | 547 | 156 | 77.8% | 57.7% | 31.8% | 404.1 |
| Original | RKNN FP16 | 549 | 155 | 78.0% | 57.9% | 32.2% | 117.6 |
| Original | RKNN INT8 | 553 | 165 | 77.0% | 58.3% | 32.7% | 61.5 |

### INT8 on the preview proxy

| Class | Labeled | Matched | Extra | Precision | Recall |
| --- | ---: | ---: | ---: | ---: | ---: |
| traffic light | 82 | 28 | 12 | 70.0% | 34.2% |
| car | 244 | 107 | 51 | 67.7% | 43.9% |
| bicycle | 27 | 13 | 7 | 65.0% | 48.1% |
| motorcycle | 46 | 30 | 11 | 73.2% | 65.2% |
| person | 419 | 249 | 44 | 85.0% | 59.4% |
| truck | 66 | 32 | 15 | 68.1% | 48.5% |
| bus | 57 | 38 | 7 | 84.4% | 66.7% |
| stop sign | 7 | 5 | 1 | 83.3% | 71.4% |

Small and distant objects remain a weak point. Seven stop-sign labels are too few to characterize reliability. Evaluate a labeled set of local road sequences with lighting, motion, occlusion, glare, cyclists, pedestrians, signs and nearby vehicles before drawing conclusions. Validate tracking identity and stale clearing separately from box detection.

The 20-image calibration was only a converter check. Both NPU exports matched 34/34 ONNX detections on seven variations of a single public fixture. The independent raw INT8 postprocessor matched the SDK's float-output path on 281 inputs and 3,192 boxes. The maximum absolute score difference was 1.2 × 10⁻⁷ and the largest coordinate difference was below 0.00006 pixel. This verifies equivalence of implementation on the tested set. It cannot establish road accuracy.

## Remaining qualification

* Perform a controlled headless boot on a recovery image. Qualify connected and disconnected idle operation separately. Resolve the unexplained previous restart and the reported comma cable-at-boot problem before unattended use.
* Test a supported Wi-Fi adapter and recovery with a physical second client. The live development page cannot write connection profiles.
* Coordinate paired result negotiation, actual camera identity, clock domains, exact dashboard rendering and disconnect clearing on the comma side. Verify the unmodified dashboard continues normally with the accessory absent. Preserve existing pairing and controls.
* Measure real USB, camera-to-phone delay, comma resource use, loss and recovery under realistic conditions. The local replay does not modify the comma, driving software, Panda or vehicle networks.
