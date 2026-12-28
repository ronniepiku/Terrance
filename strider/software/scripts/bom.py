"""Bill of materials for Strider 3 and Centaur 2 in pounds, including VAT.

It follows the first round's method, so that the totals compare: every line is rounded to 10 pounds and tooling is
included. Prices with a source were checked on 24 and 25 December 2026. Lines marked "estimate" have no quote behind
them.
"""

from collections import Counter

from parts import MOTORS
from robots import centaur, strider

USD_TO_GBP = 0.7851
VAT = 1.20
LIMIT = 6000

JETSON = 384  # Orin Nano Super kit, RS UK
DEPTH_CAMERA = 264 * USD_TO_GBP * VAT + 12  # Orbbec Gemini 335, plus postage
EUR_TO_GBP = 0.837
CELL = 2.69 / 1.21 * EUR_TO_GBP * VAT  # Samsung 30Q from NKON, price for ten or more, Dutch VAT swapped for UK VAT
CELLS = 24  # two packs of twelve in series
PA12_CF, PETG, TPU = 57.75, 16, 25  # per kg: SUNLU PA12-CF at its regular price, then estimates
WASTE = 1.35  # failed prints, supports and purge
BIG_BEARING = 60.95  # 3810-2RS double row, Rubix, one for each of Strider's yaw axes
PRINTER = 309  # Elegoo Centauri Carbon at its list price
DRY_BOX, HAND_TOOLS = 45, 110  # estimates
QUOTED, ESTIMATED = 0.05, 0.10  # contingency on lines with and without a price behind them

# kg of plastic as printed, from the CAD: PA12-CF, PETG, TPU
PLASTIC = {"strider": (2.84, 0.90, 0.17), "centaur": (3.96, 0.63, 0.16)}
# estimates: flat plates cut to order, small bearings, tubes and fixings, push-rods and soles or feet
OTHER_STRUCTURE = {"strider": (130, 95, 60), "centaur": (110, 105, 20)}
MOTOR_DELIVERY = 90  # estimate
ELECTRONICS = 55 + 80 + 45 + 70 + 25  # estimates: storage, CAN interface, converters, audio, lights
STOP_BUTTON = 13.13 * VAT  # 16 mm hole, twist to release, Maplin, whose page doesn't say whether VAT is included
SAFETY = 55  # estimate: ideal diodes, brake chopper, safety controller, a fuse for each limb
WIRING = 125  # estimate
PACK_PARTS = 45 + 45 + 45 + 20  # estimates: two battery management boards, charger, cases and nickel, delivery of cells
OTHER_SENSORS = 95  # estimate: motion sensor, gripper cameras, foot contacts
# estimates: what the full electrical design and the weather protection need beyond the lines above, see electrical/parts.csv.
# Centaur has no such design yet, so its total is too low.
FULL_DESIGN = {"strider": 218, "centaur": 0}


def motor_count(name):
    _, builder = {"strider": strider, "centaur": centaur}[name]()
    count = Counter(STS3215=3)  # both grippers and the neck's second servo, which are not joints of the model
    for joint, drive in builder.drives.items():
        if not joint.endswith("ankle_roll"):  # moved by the same two motors as the ankle
            count[drive.motor] += drive.count
    return count


def lines(name):
    motors = sum(MOTORS[kind].price * count for kind, count in motor_count(name).items())
    pa, petg, tpu = PLASTIC[name]
    plates, fixings, feet = OTHER_STRUCTURE[name]
    bearings = 2 * BIG_BEARING if name == "strider" else 0
    quoted = {
        "Motors": motors,
        "Structure": WASTE * pa * PA12_CF + bearings,
        "Computer": JETSON + STOP_BUTTON,
        "Power": CELLS * CELL,
        "Sensors": DEPTH_CAMERA,
    }
    estimated = {
        "Motors": MOTOR_DELIVERY,
        "Structure": WASTE * (petg * PETG + tpu * TPU) + plates + fixings + feet,
        "Computer": ELECTRONICS + SAFETY + WIRING + FULL_DESIGN[name],
        "Power": PACK_PARTS,
        "Sensors": OTHER_SENSORS,
    }
    cost = {line: quoted[line] + estimated[line] for line in quoted}
    cost["Contingency"] = QUOTED * sum(quoted.values()) + ESTIMATED * sum(estimated.values())
    cost["Printer and tools"] = PRINTER + DRY_BOX + HAND_TOOLS
    return {line: 10 * round(pounds / 10) for line, pounds in cost.items()}


def main():
    tables = {name: lines(name) for name in ("strider", "centaur")}
    for name in tables:
        count = motor_count(name)
        print(
            f"{name.title()}: {count.total()} motors, " + ", ".join(f"{n} {kind}" for kind, n in sorted(count.items()))
        )
    print(f"{'':20s}" + "".join(f"{name.title():>10s}" for name in tables))
    for line in tables["strider"]:
        print(f"{line:20s}" + "".join(f"{table[line]:10,d}" for table in tables.values()))
    totals = [sum(table.values()) for table in tables.values()]
    print(f"{'Total':20s}" + "".join(f"{total:10,d}" for total in totals))
    print(f"{'Left of ' + format(LIMIT, ','):20s}" + "".join(f"{LIMIT - total:10,d}" for total in totals))


if __name__ == "__main__":
    main()
