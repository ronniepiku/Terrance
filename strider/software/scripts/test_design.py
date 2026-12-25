"""Quick checks of the design scripts: run `python -m unittest` in this folder. Takes about half a minute."""

import unittest

import bom
import mujoco
import numpy as np
import robots
from climb import climber
from stops import KNEEL, caught

SPECS = {"strider": robots.StriderSpec(), "centaur": robots.CentaurSpec()}
BUILDERS = {"strider": robots.strider, "centaur": robots.centaur}


class Models(unittest.TestCase):
    def test_model_weighs_as_much_as_its_parts(self):
        for name, build in BUILDERS.items():
            xml, builder = build(SPECS[name])
            model = mujoco.MjModel.from_xml_string(xml)
            parts = sum(part.mass for body in builder.parts.values() for part in body)
            self.assertAlmostEqual(model.body_mass.sum(), parts, places=3, msg=name)

    def test_left_and_right_are_mirror_images(self):
        for name, build in BUILDERS.items():
            model = mujoco.MjModel.from_xml_string(build(SPECS[name])[0])
            for joint in range(1, model.njnt):
                left = model.joint(joint)
                if left.name.split("_")[0] not in ("l", "fl", "rl"):
                    continue
                right = model.joint(left.name.replace("l_", "r_", 1))
                sideways = abs(left.axis[1]) < 0.5
                expected = -left.range[::-1] if sideways else left.range
                np.testing.assert_allclose(right.range, expected, atol=1e-9, err_msg=f"{name} {left.name}")

    def test_ankle_has_less_sideways_tilt_when_it_points_up_or_down(self):
        spec = SPECS["strider"]
        level, up, down = robots.ankle_tilt(spec, np.radians([-spec.level, -48.0, 32.0]))
        self.assertAlmostEqual(np.degrees(level), robots.TILT)
        self.assertLess(np.degrees(max(up, down)), 1.5)


class Money(unittest.TestCase):
    def test_each_robot_costs_no_more_than_the_limit(self):
        for name in SPECS:
            self.assertLessEqual(sum(bom.lines(name).values()), bom.LIMIT, name)


class Motion(unittest.TestCase):
    def test_both_climb_and_descend_four_steps(self):
        for name in SPECS:
            for down in (False, True):
                result = climber(name, "standard", steps=4).run(down=down)
                self.assertTrue(result["ok"], (name, down, result["fell"]))

    def test_there_is_a_controlled_kneel_for_each_robot(self):
        for name in SPECS:
            self.assertIn(name, KNEEL)
            self.assertTrue(caught(name, 1))


if __name__ == "__main__":
    unittest.main()
