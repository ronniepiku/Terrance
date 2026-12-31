# Strider's electrical design

The design with its circuit diagrams: https://claude.ai/artifact/8GbsQNXaZfz8XY1UzyAj29

| File | What it is |
| --- | --- |
| `parts.csv` | Every electrical part with its size, weight and price. "Assumed" and "estimate" mark what has no source |
| `cables.csv` | All 47 cables: number, length, outside diameter and wires. Add 10 mm at each end for the crimps |
| `circuit.py` | The calculations: supply, cables, short circuits, switching on, braking, data and heat. Run it with `python circuit.py` |
| `motor_power.csv` | Electrical power of the motors in 103 simulated stair flights and falls |

The CAD shows all of it: `../cad/freecad/strider.FCStd` for the places, `../cad/screws.csv` for the screws.

Nothing here has been built or measured. Three points matter most for safety:

- Have someone who does this for a living build or check the two battery packs, and someone qualified check the circuit.
- A short circuit in a limb switches both packs off, and the robot falls. It can also weld the contactor shut. Before every
  session, press the stop button and make sure that the motors go dead.
- The chest needs its fan. When the fan stops, or the chest passes 60 °C, the robot has to kneel and switch off.
