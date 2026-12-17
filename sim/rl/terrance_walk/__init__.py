"""Terrance legs-only walking task for the legacy (0.2.0) MuJoCo Playground."""
from mujoco_playground._src import locomotion
from . import joystick

ENV_NAME = "TerranceJoystick"


def register():
    locomotion.register_environment(ENV_NAME, joystick.Joystick, joystick.default_config)


register()
