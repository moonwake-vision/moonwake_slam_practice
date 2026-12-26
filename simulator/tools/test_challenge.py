import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from moonwake_challenge.course import Course, overlay
from moonwake_challenge.referee import Referee

SOURCE = Path(__file__).resolve().parents[1] / 'worlds/corridor_a.world.xml'


class ChallengeTest(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(SOURCE).getroot()
        self.course = Course(self.root, 123, True)
        self.game = Referee(self.course, 0.5, 2.)

    def test_sampling(self):
        other = Course(self.root, 123, True)
        self.assertEqual(other.start(), (self.game.spawn, self.game.yaw, self.game.goals))
        for _ in range(200):
            xy, yaw, goals = self.course.start()
            self.assertTrue(-math.pi <= yaw <= math.pi)
            self.assertGreaterEqual(math.dist(xy, goals[0]), 2)
            b, c = self.course.pair(goals[0], .5).values()
            self.assertGreaterEqual(math.dist(b, c), 2)
            for point in (b, c):
                self.assertGreaterEqual(math.dist(point, goals[0]), 2.5)
        self.assertNotIn((4.7, 3.5), self.course.points)
        self.assertNotIn((1.2, -.9), self.course.points)
        self.assertNotIn((4.5, 0.), self.course.points)

    def test_original_fixtures_and_fixed_spawn(self):
        start = Course(self.root, 165, False).start()
        self.assertEqual(start, ((0., 0.), 0., {0: (2.8, 0.)}))
        with tempfile.TemporaryDirectory() as folder:
            root = ET.parse(overlay(SOURCE, Path(folder), start)).getroot()
            blocks = root.findall('block')
            original = self.root.findall('block')
            self.assertEqual(len(blocks), len(original) + 2)
            for a, b in zip(original, blocks):
                self.assertEqual(ET.tostring(a), ET.tostring(b))
            self.assertTrue(all(b.findtext('static') == 'true' for b in blocks[-2:]))

    def test_continuous_stop_and_reset(self):
        game = self.game
        for state in [True, True, False, True]:
            game.collision(state)
        self.assertEqual(game.contacts, 2)
        a = game.goals[0]
        for i in range(7):
            self.assertFalse(game.update(i * .25, a, 0., 0.))
        self.assertFalse(game.update(1.75, a, 0., .1))
        self.assertFalse(game.update(2., a, .1, 0.))
        self.assertFalse(game.update(2.25, game.spawn, 0., 0.))
        self.assertFalse(game.update(2.5, a, 0., 0.))
        for t, slot in [(4, 0), (7, 1), (10, 0)]:
            goal = game.goals[slot]
            for i in range(8):
                self.assertFalse(game.update(t+i*.25, goal, 0., 0.))
            self.assertTrue(game.update(t+2, goal, 0., 0.))
            self.assertEqual(game.stage, 2)
        self.assertFalse(game.goals)
        self.assertFalse(game.update(20, a, 0., 0.))
        game.reset()
        self.assertEqual((game.stage, game.round, len(game.goals)), (1, 2, 1))
        self.assertEqual((game.travel, game.contacts), (0., 0))


if __name__ == '__main__':
    unittest.main()
