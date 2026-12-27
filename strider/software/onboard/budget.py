"""Checks what Strider's own computer can hold and run with no internet and no desktop in reach.

    python budget.py

Memory is in MiB, time in seconds. "Measured" means that somebody measured it on the same 8 GB computer, a Jetson Orin
Nano Super, and published it. Nobody has run the whole set together yet. "Assumed" has no measurement behind it.
"""

from dataclasses import dataclass

VLA = "https://github.com/eetmie/jetson-orin-nano-vla"
QWEN = "https://github.com/fagonzalezo/jetson-nano-qwen-eval"
JARVIS = "https://github.com/itsMustafamr/Jarvis-home"
HEADLESS = "https://dev.to/shaifurcodes/squeezing-every-megabyte-optimizing-an-8gb-nvidia-jetson-orin-nano-for-headless-ros-2-and-edge-ai-3cch"
ASSUMED = "assumed"

GB = 1e9 / 2**20  # the language models' pages count in GB, everything else in MiB


@dataclass(frozen=True)
class Load:
    name: str
    memory: float
    source: str


ALWAYS = [
    Load("Linux without a desktop", 607, HEADLESS),
    Load("Walking, joints and the link to the safety controller", 150, ASSUMED),
    Load("Cameras and the map of the ground", 600, ASSUMED),
    Load("Finding people and things (YOLO11n)", 150, JARVIS),
    Load("Listening (whisper base.en, voice detection)", 350, JARVIS),
    Load("Speaking (Piper)", 60, JARVIS),
    Load("Skill manager, phone app and logs", 250, ASSUMED),
]
TALKERS = {
    "0.8B": Load("Qwen3.5 0.8B", 0.75 * GB, QWEN),
    "2B": Load("Qwen3.5 2B", 1.67 * GB, QWEN),
    "4B": Load("Qwen3.5 4B", 3.28 * GB, QWEN),
}
# Memory of the whole program once the model is loaded
SKILLS = {
    "SmolVLA": Load("SmolVLA, 0.45B", 1446, VLA),
    "Evo-1": Load("Evo-1, 0.77B", 2293, VLA),
    "X-VLA": Load("X-VLA, 0.9B", 2570, VLA),
    "GR00T N1.7": Load("GR00T N1.7, 3B", 5262, VLA),
}
COMPUTERS = {
    "8 GB (Orin Nano Super)": 7546,  # measured, what Linux sees
    "16 GB (Orin NX)": 15500,  # assumed: 16 GiB less the same share that the 8 GB computer keeps back
}
RESERVE = 1000  # kept free, because a full memory can stop any program, the walking included

# Time on the graphics part of the computer, measured one job at a time
SKILL_PLAN, SKILL_ACTIONS, ACTIONS_PER_SECOND = 0.108, 50, 30  # SmolVLA: one plan of 50 actions. The rate is assumed
PLANS_PER_SECOND = 2  # a new plan long before the old one runs out
DETECTION, DETECTIONS_PER_SECOND = 0.045, 5  # Jarvis: 45 ms a picture. The rate is assumed
SILENCE, HEAR, READ, WRITE, SPEAK = 0.8, 0.3, 1168, 48.9, 0.5  # Jarvis, and the 2B model's tokens a second
PROMPT, FIRST_SENTENCE = 600, 15  # tokens. Assumed: his character, the last few turns and the state of the robot

SSD_GB, SYSTEM_GB, MODELS_GB, LOGS_GB = 500, 60, 15, 100  # assumed, except for the SSD
OWN_MODEL_GB = 2.0  # assumed: 0.45B numbers of 2 bytes, stored once as a model and once built for this computer


def used(talker, skill):
    """Memory of everything that runs together."""
    extra = [TALKERS[talker]] if talker else []
    extra += [SKILLS[skill]] if skill else []
    return sum(load.memory for load in ALWAYS + extra)


def fits(computer, talker, skill):
    return COMPUTERS[computer] - used(talker, skill) >= RESERVE


def graphics_share():
    """Share of the time that the graphics part is busy while Strider uses a skill and says nothing."""
    return SKILL_PLAN * PLANS_PER_SECOND + DETECTION * DETECTIONS_PER_SECOND


def answer_seconds():
    """From the end of a question to the first word of the answer, with nothing else running."""
    return SILENCE + HEAR + PROMPT / READ + FIRST_SENTENCE / WRITE + SPEAK


def main():
    print(f"Always on: {used(None, None):.0f} MiB")
    for load in ALWAYS + list(TALKERS.values()) + list(SKILLS.values()):
        print(f"  {load.memory:5.0f}  {load.name}  ({load.source})")
    for computer, total in COMPUTERS.items():
        print(f"\n{computer}: {total} MiB, of which {RESERVE} stay free. Left over after that:")
        print(" " * 14 + "".join(f"{'talks: ' + str(talker):>14s}" for talker in [None, *TALKERS]))
        for skill in [None, *SKILLS]:
            left = [total - RESERVE - used(talker, skill) for talker in [None, *TALKERS]]
            print(f"  {skill or 'no skill':12s}" + "".join(f"{f'{x:.0f}' if x >= 0 else 'no':>14s}" for x in left))
    print(f"\nGraphics part during a skill: {graphics_share():.0%} busy")
    print(f"One plan lasts {SKILL_ACTIONS / ACTIONS_PER_SECOND:.1f} s and takes {SKILL_PLAN * 1000:.0f} ms to make")
    print(f"First word of an answer after about {answer_seconds():.1f} s")
    room = SSD_GB - SYSTEM_GB - MODELS_GB - LOGS_GB
    print(f"SSD: {room} GB for skills, or about {room / OWN_MODEL_GB:.0f} skills that each bring their own model")


if __name__ == "__main__":
    main()
