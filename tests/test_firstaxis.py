"""First axis: devices and neighbours, traffic counts, episode data (issue #119). Written by an AI assistant (Claude Code)."""

import unittest
from pathlib import Path

import numpy as np

from phot.firstaxis import traffic as T
from phot.firstaxis.devices import device_positions, split

ROOT = Path(__file__).resolve().parent.parent
ROOM = ROOT / "third_party" / "dyne" / "crates" / "dyne-sim2d" / "scenes" / "room6.txt"
SHAPE = ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti"
SQUARE = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]


class SplitTest(unittest.TestCase):
    def test_two_devices(self):
        sp = split(np.array([[0.25, 0.5], [0.75, 0.5]]), SQUARE, step=0.1)
        self.assertEqual(sp.edges, ((0, 1),))
        self.assertTrue((sp.owner[:, :5] == 0).all() and (sp.owner[:, 5:] == 1).all())

    def test_row_of_three_and_a_failure(self):
        # Hand-worked: three devices in a row share borders 0|1 and 1|2 only; when the middle one fails, the two ends
        # become neighbours and take over its cells (the split is recomputed, condition 3).
        pos = np.array([[0.15, 0.5], [0.5, 0.5], [0.85, 0.5]])
        sp = split(pos, SQUARE, step=0.1)
        self.assertEqual(sp.edges, ((0, 1), (1, 2)))
        after = split(pos, SQUARE, alive=[0, 2], step=0.1)
        self.assertEqual(after.edges, ((0, 2),))
        self.assertFalse((after.owner == 1).any())
        self.assertEqual(after.neighbours(0), [2])

    def test_tie_goes_to_lower_index(self):
        sp = split(np.array([[0.5, 0.25], [0.5, 0.75]]), SQUARE, step=0.5)
        # cells centred at y = 0.25 and 0.75: no ties; a point on the border line is owned by the lower index
        self.assertEqual(sp.owner_at(np.array([[0.5, 0.5]]))[0], 1)  # y = 0.5 falls in the upper row of cells
        sq = split(np.array([[0.25, 0.5], [0.75, 0.5]]), SQUARE, step=1.0)
        self.assertEqual(int(sq.owner[0, 0]), 0)  # one cell, equidistant: device 0

    def test_tutorial_room(self):
        from phot.scene import load_scene

        sc = load_scene(ROOM)
        pos = device_positions(sc)
        self.assertEqual(pos.shape, (9, 2))
        sp = split(pos, sc.room)
        self.assertEqual(len(sp.edges), 15)  # E, fixed before training (design record, section 5)
        self.assertEqual(set(np.unique(sp.owner)) - {-1}, set(range(9)))
        for k in range(9):
            after = split(pos, sc.room, alive=[i for i in range(9) if i != k])
            self.assertFalse((after.owner == k).any())
            self.assertTrue(all(k not in e for e in after.edges))


class TrafficTest(unittest.TestCase):
    def test_record_figures(self):
        # The counts in the design record, section 5 (outputs excluded)
        out = T.output_bytes(0)
        self.assertEqual(T.central(9, 6, 64, 0).divided - out, 7_128)
        self.assertEqual(T.central(9, 6, 16, 0).divided - out, 1_944)
        self.assertEqual(T.structure_native(15, 2, 32, 16, 16, 9, 0).divided - out, 10_704)
        self.assertEqual(T.structure_native(21, 2, 32, 16, 16, 9, 0).divided - out, 14_352)
        self.assertEqual(T.structure_native(15, 2, 16, 16, 16, 9, 0).divided - out, 6_864)
        self.assertEqual(T.structure_native(15, 2, 8, 16, 16, 9, 0).divided - out, 4_944)

    def test_raw_sensor_zero_for_snm_and_gathered(self):
        t = T.structure_native(15, 2, 32, 16, 16, 9, 2)
        self.assertEqual(t.raw_sensor, 0)
        self.assertEqual(T.gathered(9, 6, 64, 2), T.central(9, 6, 64, 2).divided)

    def test_change_rule(self):
        t = T.central_changed([0] * 9, 0)
        self.assertEqual(t.raw_sensor, 9 * (24 + 6))
        self.assertEqual(T.central_changed([10, 0], 0).raw_sensor, (24 + 6 + 30) + (24 + 6))


@unittest.skipUnless(SHAPE.exists(), "needs scripts/dyne_room.sh (target/dyne-room)")
class DataTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from phot.firstaxis.data import Generator

        cls.gen = Generator()

    def test_deterministic(self):
        a, b = self.gen.episode(1003), self.gen.episode(1003)
        self.assertTrue(np.array_equal(a.readings, b.readings))
        self.assertTrue(np.array_equal(a.discs, b.discs))
        self.assertTrue(np.array_equal(a.occupancy, b.occupancy))

    def test_test_episode_matches_s2_readings(self):
        # Seed 0 on P1 gets the same frames as scripts/run_s2.py (same scene, circles, generator and order)
        from phot.paths import positions
        from phot.scenarios import disc_trajectories
        from phot.sensors import read_many

        g = self.gen
        ep = g.episode(0, "P1")
        robot = positions(g.cfgp["paths"]["P1"], g.cfgp["speed_m_per_s"], g.cfgp["step_s"])
        discs = disc_trajectories(g.scene, g.cfgp["devices"], g.cfgo, 0)
        rng = np.random.default_rng(10_000)
        for k in range(3):
            circles = [(t[k][0], t[k][1], 0.2) for t in discs] + [(robot[k][0], robot[k][1], 0.15)]
            frames = read_many(g.scene.with_circles(circles), g.model, g.poses, rng)
            mm = np.stack([np.where(np.isnan(f), 0, np.rint(f * 1000)) for f in frames]).astype(np.uint16)
            self.assertTrue(np.array_equal(ep.readings[k], mm))

    def test_expected_close_to_static_scene(self):
        # The map-based expectation is within a few grid spacings of the exact static ray, where both hit
        from phot.sensors import read_many

        g = self.gen
        exact = np.stack(read_many(g.scene, g.model, g.poses, None))
        both = (g.expected > 0) & ~np.isnan(exact)
        err = np.abs(g.expected[both] / 1000.0 - exact[both])
        self.assertGreater(both.mean(), 0.9)
        self.assertLess(float(np.median(err)), 0.03)

    def test_occupancy_label(self):
        ep = self.gen.episode(1005)
        self.assertEqual(ep.occupancy.shape, (len(ep.robot), 21, 21))
        self.assertEqual(ep.discs.shape[:2], (2, len(ep.robot)))


class OpsTest(unittest.TestCase):
    def test_dense_is_2nm(self):
        from phot.firstaxis.ops import dense

        self.assertEqual(dense(1, 3, 2), 12)  # 6 multiplies, 4 adds, 2 bias adds
        self.assertEqual(dense(5, 64, 32), 5 * 2 * 64 * 32)
        self.assertEqual(dense(1, 3, 2, bias=False), 10)

    def test_softmax_and_attention_by_hand(self):
        from phot.firstaxis.ops import attention, softmax

        self.assertEqual(softmax(1, 3), 13)  # 2 compares, 3 subtracts, 3 exps, 2 adds, 3 divides
        # one head, 2 queries, 3 keys, d = 4: scores 2*3*(4 mults + 3 adds + 1 scale) = 48; softmax 2*13 = 26;
        # weighted sum 2 queries * 4 dims * (3 mults + 2 adds) = 40
        self.assertEqual(attention(2, 3, 4, 1), 48 + 26 + 40)

    def test_columns(self):
        from phot.firstaxis.ops import Counter

        c = Counter()
        c.add(0, 10)
        c.add(4, 30)
        c.add(2, 5)
        self.assertEqual(c.columns(central=4), {"total": 45, "central": 30, "largest_edge": 10})


class VariantsTest(unittest.TestCase):
    def test_change_rule_by_hand(self):
        from phot.firstaxis.variants import change_rule

        a = np.array([[[100, 0, 200, 203]]], dtype=np.uint16).repeat(3, 0)
        a[1, 0, 0] = 104  # 4 mm: not sent, held at 100
        a[2, 0, 0] = 107  # 7 mm from the value held: sent
        a[2, 0, 1] = 50  # gained a target: sent
        held, counts = change_rule(a, devices=1, per_device=1)
        self.assertEqual(held[1, 0].tolist(), [100, 0, 200, 203])
        self.assertEqual(held[2, 0].tolist(), [107, 50, 200, 203])
        self.assertEqual(counts[:, 0].tolist(), [4, 0, 2])

    def test_min_valid_groups(self):
        from phot.firstaxis.variants import min_valid_groups

        self.assertEqual(min_valid_groups(np.array([[0, 0, 0, 0, 5, 0, 3, 9]], dtype=np.uint16)).tolist(), [[0, 3]])


if __name__ == "__main__":
    unittest.main()
