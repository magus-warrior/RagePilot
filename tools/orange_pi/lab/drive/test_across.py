import unittest
import math
from across import cues
from pack_drive import SOURCE, read, ROOT
from scene_fit import rebuild


def trajectory(rate, rotation=0.0, du=0.0):
    ego = [[i * 0.18, 0.0, rotation * i] for i in range(24)]
    rows = []
    for i in range(2, 24, 2):
        # Synthetic horizontal vehicle at 27 m, correct optical rotation.
        u = [
            0.5
            + math.tan(math.atan((dy + rate * i / 20) / (27 - i * 0.18)) - rotation * i)
            * 2648
            / 1928
            for dy in (du - 2.5, du + 2.5)
        ]
        q = dict(
            u=1, det=18, k=2, seen=1, age=0, cut=0, hid=0, box=[u[0], 0.48, u[1], 0.61]
        )
        rows.append(dict(i=i, ok=True, pose=[0.0, 0.0, 0.0, 1.2], t=[q]))
    return dict(rows=rows, ego=ego)


class TestAcross(unittest.TestCase):
    def test_translate_and_ego_rotation(self):
        for direction in (-1, 1):
            track = trajectory(direction * 1.35, rotation=0.001 * direction)
            self.assertEqual([i for i, v in cues(track).items() if v][0], 6)
            self.assertFalse(
                any(cues(trajectory(0, rotation=0.006 * direction)).values())
            )
            self.assertFalse(any(cues(trajectory(direction * 0.09)).values()))
            self.assertFalse(
                any(cues(trajectory(direction * 1.5, du=direction * 6)).values())
            )

    def test_missing_clipped_occluded_and_id(self):
        for key, value in [
            ("hid", 1),
            ("cut", 1),
            ("seen", 0),
            ("age", 0.1),
            ("det", 3),
            ("k", 0),
        ]:
            obs = trajectory(1.5)
            obs["rows"][3]["t"][0][key] = value
            out = cues(obs)
            self.assertTrue(out[6])
            self.assertFalse(out[8] or out[10] or out[12])
        obs = trajectory(1.5)
        obs["rows"][3]["i"] = 6
        self.assertRaises(ValueError, cues, obs)

    def test_reject_oncoming_expansion(self):
        obs = trajectory(0)
        for j, r in enumerate(obs["rows"]):
            q = r["t"][0]
            q["box"][0] -= j * 0.002
            q["box"][2] += j * 0.002
        self.assertFalse(any(cues(obs).values()))

    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_labelled_clips_and_prefix(self):
        for clip in ["turn", "rain", "queue", "rider"]:
            obs = read(SOURCE / f"obs-{clip}.json")
            hits = cues(obs)
            for i, v in hits.items():
                expected = clip == "turn" and (546 <= i <= 634 or 646 <= i <= 718)
                self.assertEqual(v, [28] if expected else [])
            if clip != "turn":
                continue
            for i in (418, 422, 540, 544, 546, 584, 636, 642, 646, 716):
                short = dict(
                    ego=obs["ego"][: i + 1],
                    rows=[r for r in obs["rows"] if r["i"] <= i],
                )
                self.assertEqual(cues(short), {j: v for j, v in hits.items() if j <= i})

    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_pose_and_reference_pedals(self):
        before = read(SOURCE.parent / "before/turn.json")
        after = read(ROOT / "turn.json")
        self.assertEqual([x["e"] for x in before], [x["e"] for x in after])
        self.assertEqual(sum(a[5] for row in before for a in row["a"] if a[0] == 28), 0)
        poses = [a for row in after for a in row["a"] if a[0] == 28]
        self.assertEqual(len(poses), 106)
        self.assertTrue(all(a[9] == "van" and a[5] for a in poses))
        self.assertTrue(
            all(
                a[9] == "van" and not a[5]
                for row in after
                for a in row["a"]
                if a[0] == 8
            )
        )
        self.assertEqual(sum(bool(r.get("across")) for r in after), 82)
        by = {r["i"]: r for r in after}
        self.assertEqual(by[546]["pedal"], ["gas", "off"])
        self.assertEqual(by[566]["pedal"], ["off", "brake"])
        self.assertEqual(by[700]["pedal"], ["brake", "brake"])
        self.assertNotIn("across", by[640])

    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_visual_reconstruction(self):
        base = read(SOURCE.parent / "before/turn.json")
        folder = ROOT / "turn-input"
        rows = rebuild(
            base,
            read(SOURCE / "obs-turn.json"),
            read(folder / "features.json"),
            read(SOURCE / "face-turn.json"),
            read(folder / "landmarks.json"),
            read(folder / "observed.json"),
            read(folder / "aisle.json"),
        )
        from trajectories import refine, annotate
        source=read(SOURCE / "obs-turn.json")
        refine(rows,source)
        annotate(rows,source,read(folder/"features.json"))
        published=read(ROOT / "turn.json")
        for row in published:
            self.assertTrue(row.pop("s"))
            if 'across' in row:
                self.assertEqual(set(row.pop('evidence')),set(row['across']))
                row.pop('forecast',None)
        self.assertEqual(rows,published)


if __name__ == "__main__":
    unittest.main()
