"""What Strider 3 and Centaur 2 do on the stairs when their motors have to stop, with 2 kg in their hands.

The robot is caught at a random moment of a climb from climb.py. Then one of three things happens:

    kneel    a stop button or a fault: the motors move the robot into its resting posture, then switch off
    dead     one leg motor stops working, chosen at random. 0.1 s later the robot kneels with the others
    limp     all power is lost at once, so that only gearbox drag is left

Gearbox drag is an assumption, and the parts of the robot pass through each other, so compare the cases and do not
trust the last digit.

    python stops.py [falls per case]
"""

import multiprocessing as mp
import sys
from dataclasses import dataclass

import mujoco
import numpy as np
from climb import Key, build, climber, smooth

LONGEST = 6.0  # seconds
NOTICE = 0.1  # seconds until the robot knows that a motor is dead


@dataclass(frozen=True)
class Kneel:
    """How the robot settles onto the steps ahead of it before its motors switch off."""

    ahead: float  # metres from the middle of the feet to the centre of mass
    height: float  # hips above the lower foot
    pitch: float  # trunk, radians
    shoulder: float
    elbow: float
    seconds: float
    hold: float = 0.6  # seconds the posture is held before the motors switch off


KNEEL = {
    "strider": Kneel(ahead=0.281, height=0.38, pitch=0.666, shoulder=-2.22, elbow=-0.87, seconds=0.92, hold=0.55),
    "centaur": Kneel(ahead=0.079, height=0.436, pitch=-0.887, shoulder=-0.997, elbow=-1.491, seconds=0.71, hold=0.8),
}


def caught(name, count, kneel=None, seed=0, **options):
    """Joint angles at random moments between 30 % and 75 % of a climb, and those of the resting posture."""
    robot, rng = climber(name, "standard", walls=True, **options), np.random.default_rng(seed)
    kneel, phases = kneel or KNEEL[name], robot.plan()
    ends, found = np.cumsum([phase.duration for phase in phases]), []
    for clock in np.sort(rng.uniform(0.30, 0.75, count)) * ends[-1]:
        index = int(np.searchsorted(ends, clock))
        phase = phases[index]
        passed = 1 - (ends[index] - clock) / phase.duration
        robot.base[:2] = phase.start.com
        now = robot.posture(phase, passed)[0]
        feet = dict(phase.feet)
        if phase.kind == "swing" and passed > 0.4:
            feet[phase.mover] = phase.target
        places = np.array([robot.place(spot) for spot in feet.values()])
        heading = np.array([np.cos(phase.end.yaw), np.sin(phase.end.yaw)])
        key = Key(
            places[:, :2].mean(0) + kneel.ahead * heading, places[:, 2].min() + kneel.height, phase.end.yaw, kneel.pitch
        )
        rest = robot.solve(key, robot.flat(feet))[0]
        for side in "lr":
            rest[robot.address[f"{side}_shoulder_pitch"]] = kneel.shoulder
            rest[robot.address[f"{side}_elbow"]] = kneel.elbow
        found.append((now, rest))
    return found


def fall(job, frames=None):
    """Hardest knock to the head (m/s), the drop of the centre of mass (m) and whether it ends on the floor."""
    name, case, (now, rest), seed, kneel, options = job
    rng, robot = np.random.default_rng(seed), climber(name, "standard", walls=True, **options)
    model = robot.prepare(build(robot.xml, robot.stairs))
    model.dof_frictionloss[robot.dofs] = [drive.drag * rng.uniform(0.5, 2) for drive in robot.drives.values()]
    data = mujoco.MjData(model)
    data.qpos[:] = now
    data.qvel[:6] = rng.normal(0, (0.05, 0.05, 0.05, 0.15, 0.15, 0.15))
    mujoco.mj_forward(model, data)
    before, rest = now[robot.addresses], rest[robot.addresses]
    begin, powered = 0.0, np.ones(len(rest))
    if case == "dead":
        powered[rng.choice([i for leg in robot.legs.values() for i in leg])], begin = 0, NOTICE
    finish = begin + kneel.seconds + kneel.hold if case != "limp" else 0.0
    start, head = data.subtree_com[1].copy(), model.body("head").id
    knock, speed, touching, velocity = 0.0, 0.0, False, np.zeros(6)
    for _ in range(int(LONGEST / model.opt.timestep)):
        if frames is not None:
            frames.append(data.qpos.copy())
        if data.time < finish:
            target = before + (rest - before) * smooth((data.time - begin) / kneel.seconds)
            model.actuator_biasprm[:, 1] = -robot.stiffness * powered
            model.actuator_biasprm[:, 2] = -robot.damping * powered
            data.ctrl[:] = robot.stiffness * target * powered
        else:
            model.actuator_biasprm[:, 1:3] = 0
            data.ctrl[:] = 0
        mujoco.mj_step(model, data)
        touched = any(head in model.geom_bodyid[contact.geom] for contact in data.contact[: data.ncon])
        if touched and not touching:
            knock = max(knock, speed)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, head, velocity, 0)
        touching, speed = touched, float(np.linalg.norm(velocity[3:]))
        if data.time > finish + 1 and np.abs(data.qvel[:6]).max() < 0.02:
            break
    end = data.subtree_com[1]
    return knock, start[2] - end[2], end[0] < 0.10


def summary(results):
    """Share of falls with a knock to the head, typical and worst speed, typical and worst drop, share on the floor."""
    knock, drop, floor = np.array(results).T
    hits = knock[knock > 0]
    speeds = (np.median(hits), hits.max()) if len(hits) else (0, 0)
    return np.mean(knock > 0), *speeds, np.median(drop), drop.max(), np.mean(floor)


def main():
    count = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    print("robot    case   head knocked, typical and worst speed (m/s), drop (m), ends on the floor")
    with mp.Pool() as pool:
        for name in ("strider", "centaur"):
            moments = caught(name, count)
            for case in ("kneel", "dead", "limp"):
                jobs = [(name, case, moment, seed, KNEEL[name], {}) for seed, moment in enumerate(moments)]
                result = summary(pool.map(fall, jobs, chunksize=1))
                print(
                    "{:8s} {:5s}  {:4.0%}  {:.1f} {:.1f}  {:.2f} {:.2f}  {:.0%}".format(name, case, *result), flush=True
                )


if __name__ == "__main__":
    main()
