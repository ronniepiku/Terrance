"""One exam for each robot and staircase, made in a loop so that all of them ask for the same."""

from isaaclab.utils import configclass

from . import EXAMS, class_name
from .base import make_exam
from .centaur import CentaurStairsEnvCfg
from .strider import StriderStairsEnvCfg


def _exam(parent, kind, up):
    @configclass
    class ExamEnvCfg(parent):
        def __post_init__(self):
            super().__post_init__()
            make_exam(self, kind, up)

    return ExamEnvCfg


for _parent, _robot in ((StriderStairsEnvCfg, "Strider"), (CentaurStairsEnvCfg, "Centaur")):
    for _exam_name, (_kind, _up) in EXAMS.items():
        globals()[class_name(_robot, _exam_name)] = _exam(_parent, _kind, _up)
