"""Checks that the design's promises still follow from the numbers: run `python -m unittest` in this folder."""

import unittest

from budget import ACTIONS_PER_SECOND, SKILL_ACTIONS, SKILL_PLAN, fits, graphics_share

SMALL, LARGE = "8 GB (Orin Nano Super)", "16 GB (Orin NX)"


class Offline(unittest.TestCase):
    def test_talking_and_a_skill_fit_together(self):
        self.assertTrue(fits(SMALL, "2B", "SmolVLA"))

    def test_too_large_for_the_robot(self):
        self.assertFalse(fits(SMALL, "4B", "SmolVLA"))
        self.assertFalse(fits(SMALL, None, "GR00T N1.7"))

    def test_the_upgrade_makes_room_for_both(self):
        self.assertTrue(fits(LARGE, "4B", "GR00T N1.7"))

    def test_a_skill_leaves_time_for_an_answer(self):
        self.assertLess(graphics_share(), 0.6)
        # Even if an answer makes a plan take three times as long, the next one is ready before the old one ends
        self.assertLess(3 * SKILL_PLAN, SKILL_ACTIONS / ACTIONS_PER_SECOND)


if __name__ == "__main__":
    unittest.main()
