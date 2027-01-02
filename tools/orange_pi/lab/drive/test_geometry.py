"""Geometry regressions with synthetic ground truth and optional camera holdouts."""

import math
import unittest
from collections import defaultdict
from itertools import combinations

import numpy as np

from pack_drive import CLIPS, ROOT, SOURCE, read
from parking import fit_row, footprint
from place import corners, local, project, sat, world, wrap
from trajectories import refine

POSE = [0, 0.015, -0.01, 1.22]


def observation(x, y, yaw, kind=2):
    return [7, kind, x, y, yaw, 1, 1, 1.0, 0]


def rows_for(x, y, angles):
    frames, raw = [], []
    for j, (p, q, a) in enumerate(zip(x, y, angles, strict=True)):
        frames.append({"i": 2 * j, "a": [observation(p, q, a)], "e": [0, 0, 0]})
        raw.append({"i": 2 * j, "t": [], "pose": POSE, "ok": True})
    return frames, {"rows": raw}


def survey(side):
    ego = np.column_stack([np.arange(20.0), np.zeros((20, 2))])
    poses = {i: POSE for i in range(20)}
    cars = []
    for j in range(4):
        x, y = 28 + j * 2.66, side * 3.0
        marks = [[i, float(project(POSE, x - i, y, 0.75)[0]) * 964] for i in range(0, 18, 2)]
        cars.append({"marks": marks, "front": False, "profile": "suv", "paint": "silver"})
    return cars, poses, ego, 0, side


class Geometry(unittest.TestCase):
    def test_constant_speed_preserved_at_road_speed(self):
        x = np.linspace(12, 52, 21)
        frames, raw = rows_for(x, -3 * np.ones(21), np.zeros(21))
        refine(frames, raw)
        np.testing.assert_allclose([r["a"][0][2] for r in frames], x, atol=0.01)

    def test_temporal_outlier_and_half_turn(self):
        x = np.linspace(12, 22, 21)
        yaw = np.zeros(21)
        yaw[5:7] = np.pi
        raw_x = x.copy()
        raw_x[5] += 8.0
        frames, obs = rows_for(raw_x, 3 * np.ones(21), yaw)
        refine(frames, obs)
        self.assertLess(max(abs(r["a"][0][4]) for r in frames), 0.02)
        self.assertLess(max(abs(r["a"][0][2] - p) for r, p in zip(frames, x, strict=True)), 0.5)

    def test_never_bridge_missing_frame(self):
        frames, obs = rows_for([12.0] * 4 + [65.0] * 4, [4.0] * 8, [0.0] * 8)
        for group in (frames, obs["rows"]):
            for r in group[4:]:
                r["i"] += 2
        refine(frames, obs)
        self.assertEqual([r["a"][0][2] for r in frames], [12.0] * 4 + [65.0] * 4)

    def test_nonintersection_is_a_trajectory_constraint(self):
        frames, obs = rows_for([12.0] * 12, [4.0] * 12, [0.0] * 12)
        for r in frames:
            a = observation(12, 5.55, 0)
            a[0] = 8
            r["a"].append(a)
        refine(frames, obs)
        for r in frames:
            self.assertLess(sat(*map(footprint, r["a"]))[0], 0.01)
        self.assertLess(np.max(abs(np.diff([r["a"][0][3] for r in frames]))), 0.1)

    def test_survey_on_both_sides(self):
        for side in (-1, 1):
            row = fit_row(*survey(side))
            for j, stall in enumerate(row):
                np.testing.assert_allclose(stall.near, [28 + j * 2.66, side * 3], atol=0.13)
                self.assertAlmostEqual(stall.facing, side * math.pi / 2)
                self.assertGreater(stall.center[1] * side, 5.0)

    def test_bad_survey_fails_closed(self):
        for cause in ("missing", "repeat", "parallax", "moved"):
            cars, poses, ego, angle, side = survey(1)
            if cause == "missing":
                del poses[0]
            if cause == "repeat":
                cars[0]["marks"][1][0] = 0
            if cause == "parallax":
                ego[:] = 0
            if cause == "moved":
                cars[0]["marks"][3][1] -= 260
            with self.assertRaises(ValueError, msg=cause):
                fit_row(cars, poses, ego, angle, side)


@unittest.skipUnless((ROOT / "turn.json").is_file(), "Private recordings required")
class RecordedGeometry(unittest.TestCase):
    def test_held_out_bumper_pixels(self):
        obs = read(SOURCE / "obs-turn.json")
        poses = {r["i"]: r["pose"] for r in obs["rows"]}
        frames = {r["i"]: r for r in read(ROOT / "turn.json")}
        holdout = read(ROOT / "turn-input/holdout.json")
        survey_data = read(ROOT / "turn-input/aisle.json")
        fitted = {i for group in survey_data["rows"] for car in group for i, _ in car["marks"]}
        errors = []
        for ordinal, marks in holdout.items():
            for i, u in marks:
                self.assertNotIn(i, fitted)
                r = frames[i]
                a = next((a for a in r["a"] if a[0] == -1 - int(ordinal)), None)
                if a is None:
                    continue
                xy = local(np.asarray(r["e"]), footprint(a))
                pixel = min(project(poses[i], *xy.T, 0.75)[0]) * 964
                errors.append(abs(pixel - u))
        self.assertGreaterEqual(len(errors), 37)
        self.assertLess(np.median(errors), 5.0)
        self.assertLess(np.percentile(errors, 90), 10.0)

    def test_all_footprints_and_track_continuity(self):
        for clip in CLIPS:
            tracks = defaultdict(list)
            for r in read(ROOT / f"{clip}.json"):
                e = np.asarray(r["e"])
                self.assertEqual(len(r["camera"]), 4)
                self.assertEqual(len({a[0] for a in r["a"]}), len(r["a"]))
                cars = [(a[0], footprint(a)) for a in r["a"] if a[1] in (2, 5, 7)]
                cars.append(("ego", corners(*world(e, [-0.75, 0]), e[2], 4.6, 1.85)))
                for (u, p), (v, q) in combinations(cars, 2):
                    if np.linalg.norm(p[0] - q[0]) < 24:
                        self.assertLess(sat(p, q)[0], 0.1, (clip, r["i"], u, v))
                for a in r["a"]:
                    tracks[a[0]].append((r["i"], *a[2:5]))
            for uid, seq in tracks.items():
                v = np.array(seq)
                together = np.diff(v[:, 0]) == 2
                dyaw = abs(wrap(np.diff(v[:, 3])))
                self.assertTrue(np.all(dyaw[together] < math.pi / 2), (clip, uid))
                xy = v[:, 1:3]
                step = np.linalg.norm(np.diff(xy, axis=0), axis=1)
                limit = 1.5 if clip == "turn" else 2.5
                self.assertTrue(np.all(step[together] < limit), (clip, uid))
                accel = np.linalg.norm(np.diff(xy, n=2, axis=0), axis=1)
                self.assertTrue(np.all(accel[together[:-1] & together[1:]] < 0.55), (clip, uid))

    def test_shoulder_truck_one_body(self):
        truck = [a for r in read(ROOT / "rider.json") for a in r["a"] if a[0] == 7]
        self.assertGreaterEqual(len(truck), 90)
        self.assertEqual({a[1] for a in truck}, {7})
        self.assertLess(np.ptp([a[2:4] for a in truck], axis=0).max(), 0.2)


if __name__ == "__main__":
    unittest.main()
