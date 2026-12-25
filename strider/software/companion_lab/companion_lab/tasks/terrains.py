"""The stairs the robots train on: straight flights of three depths, winders, thresholds and rough ground."""

from __future__ import annotations

import math

import isaaclab.terrains as terrain_gen
import numpy as np
import trimesh
from isaaclab.terrains import SubTerrainBaseCfg, TerrainGeneratorCfg
from isaaclab.utils import configclass

# Level of each 30 degree wedge of the winding stairs: up one half of the ring and down the other.
RING_LEVELS = (0, 0, 1, 2, 3, 4, 5, 5, 4, 3, 2, 1)


def winding_stairs(difficulty: float, cfg: WindingStairsCfg):
    """Winders in a closed ring, so that a robot can climb and descend them for a whole episode.

    Each step turns by 30 degrees, like the three winders that take a house's stairs round a corner. The origin is
    on the walking line, in the middle of the two wedges at floor level.
    """
    low, high = cfg.step_height_range
    rise = low + difficulty * (high - low)
    centre = np.array([cfg.size[0] / 2, cfg.size[1] / 2])
    floor = trimesh.creation.box((*cfg.size, 1.0), trimesh.transformations.translation_matrix((*centre, -0.5)))
    meshes = [floor]
    wedge = 2 * math.pi / len(RING_LEVELS)
    for k, level in enumerate(RING_LEVELS):
        if level:
            meshes.append(_wedge(centre, cfg.inner_radius, cfg.outer_radius, k * wedge, (k + 1) * wedge, level * rise))
    origin = (centre[0] + cfg.walking_radius * math.cos(wedge), centre[1] + cfg.walking_radius * math.sin(wedge), 0.0)
    return meshes, np.array(origin)


def _wedge(centre, inner, outer, start, end, height):
    """A block with a wedge-shaped plan, from just below the floor to a height."""
    corners = [(r, a) for a in (start, end) for r in (inner, outer)]
    plan = [centre + r * np.array([math.cos(a), math.sin(a)]) for r, a in corners]
    points = [(*p, z) for z in (-0.02, height) for p in plan]
    return trimesh.convex.convex_hull(np.array(points))


@configclass
class WindingStairsCfg(SubTerrainBaseCfg):
    function = winding_stairs
    step_height_range: tuple[float, float] = (0.05, 0.20)
    inner_radius: float = 0.25
    outer_radius: float = 1.60
    walking_radius: float = 0.75  # a tread is 39 cm deep here


def straight(share, rises, going, up):
    """A pyramid of steps. The robot starts in its middle: at the foot of the steps, or at their top."""
    shape = terrain_gen.MeshInvertedPyramidStairsTerrainCfg if up else terrain_gen.MeshPyramidStairsTerrainCfg
    return shape(proportion=share, step_height_range=rises, step_width=going, platform_width=1.6, border_width=0.4)


STAIR_TERRAINS = TerrainGeneratorCfg(
    size=(8.0, 8.0),
    border_width=10.0,
    num_rows=10,
    num_cols=20,
    curriculum=True,
    sub_terrains={
        "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.05),
        "rough": terrain_gen.HfRandomUniformTerrainCfg(
            proportion=0.05, noise_range=(0.0, 0.05), noise_step=0.01, border_width=0.25
        ),
        "thresholds": terrain_gen.MeshRandomGridTerrainCfg(
            proportion=0.10, grid_width=0.45, grid_height_range=(0.01, 0.08), platform_width=1.6
        ),
        "up": straight(0.15, (0.05, 0.22), 0.25, up=True),
        "down": straight(0.15, (0.05, 0.22), 0.25, up=False),
        "steep_up": straight(0.10, (0.05, 0.23), 0.21, up=True),
        "steep_down": straight(0.10, (0.05, 0.23), 0.21, up=False),
        "shallow_up": straight(0.05, (0.04, 0.17), 0.30, up=True),
        "shallow_down": straight(0.05, (0.04, 0.17), 0.30, up=False),
        "winders": WindingStairsCfg(proportion=0.20),
    },
)

# Isaac Lab's own ground plane has to be downloaded. This one doesn't.
FLAT_TERRAIN = TerrainGeneratorCfg(
    size=(8.0, 8.0),
    border_width=10.0,
    num_rows=8,
    num_cols=8,
    curriculum=False,
    sub_terrains={"flat": terrain_gen.MeshPlaneTerrainCfg()},
)

# The five staircases both designs were judged on: rise and going in metres.
EXAM_STAIRS = {
    "Standard": (0.200, 0.240),
    "Tall": (0.220, 0.245),
    "Steep": (0.230, 0.210),
    "Shallow": (0.150, 0.300),
}


def exam_terrain(kind, up):
    """One kind of staircase at full height on every tile."""
    if kind == "Winders":
        stairs = WindingStairsCfg(step_height_range=(0.20, 0.20))
    else:
        rise, going = EXAM_STAIRS[kind]
        stairs = straight(1.0, (rise, rise), going, up)
    return TerrainGeneratorCfg(
        size=(8.0, 8.0), border_width=10.0, num_rows=4, num_cols=4, curriculum=True, sub_terrains={"exam": stairs}
    )


def columns_of(generator, names):
    """Which columns of a generated terrain hold the named kinds. Isaac Lab deals out columns by share."""
    shares = np.array([part.proportion for part in generator.sub_terrains.values()], dtype=float)
    ends = np.cumsum(shares / shares.sum())
    kinds = list(generator.sub_terrains)
    return [kinds[np.flatnonzero(k / generator.num_cols + 0.001 < ends)[0]] in names for k in range(generator.num_cols)]


def winding_names(generator):
    return [name for name, part in generator.sub_terrains.items() if isinstance(part, WindingStairsCfg)]
