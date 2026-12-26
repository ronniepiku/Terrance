"""Registers the tasks with Isaac Lab.

Companion-Strider-Flat        Companion-Centaur-Flat         a quick first run on a plain floor
Companion-Strider-Stairs      Companion-Centaur-Stairs       the real training
Companion-Strider-Exam-*      Companion-Centaur-Exam-*       scores a trained policy on one staircase
"""

import gymnasium as gym

from .terrains import EXAM_STAIRS


def _register(name, env, agent):
    gym.register(
        id=name,
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": env,
            "rsl_rl_cfg_entry_point": f"{__name__}.agents:{agent}",
            "default_agent": "rsl_rl",
        },
    )


# Every staircase up and down. A ring of winders goes both ways, so it needs only one exam.
EXAMS = {f"{kind}-{way}": (kind, way == "Up") for kind in EXAM_STAIRS for way in ("Up", "Down")}
EXAMS["Winders"] = ("Winders", True)


def class_name(robot, exam):
    return f"{robot}{exam.replace('-', '')}ExamEnvCfg"


for _robot in ("Strider", "Centaur"):
    _module = f"{__name__}.{_robot.lower()}"
    _register(f"Companion-{_robot}-Flat", f"{_module}:{_robot}FlatEnvCfg", f"{_robot}FlatPPOCfg")
    _register(f"Companion-{_robot}-Stairs", f"{_module}:{_robot}StairsEnvCfg", f"{_robot}StairsPPOCfg")
    for _exam in EXAMS:
        _register(
            f"Companion-{_robot}-Exam-{_exam}",
            f"{__name__}.exams:{class_name(_robot, _exam)}",
            f"{_robot}StairsPPOCfg",
        )
