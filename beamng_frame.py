"""beamng_frame.py - where BeamNG says the car and the obstacles are, and where they really are (Log/78).

The MPPI's state point is the middle of the car's body: its footprint box, its wheels and its
underside are laid out around it. BeamNG gives and takes two things differently. The bridge
(beamng_bridge.py) and the RL environment (beamng_cars.py) both go through this file:
  * The "state" sensor gives the position and the velocity of one node of the etk800 (f2r),
    0.28 m ahead and 0.33 m to the right of the body's middle (measured with the parked car).
  * ProceduralCylinder(radius=R) builds a cylinder of radius R / 2: BeamNG's
    util/trackBuilder/proceduralPrimitives.lua halves it.
Until Log/78 neither was known: the car was taken to be centred on that node, and the obstacles
in BeamNG had half the radius the MPPI avoided.
"""
import json
import math
import os

from beamngpy import ProceduralCylinder

with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json"),
          encoding="utf-8") as f:
    _CFG = json.load(f)
AHEAD, LEFT = _CFG["CAR_ON_GROUND"]["reported_point"]    # the reported node, from the middle [m]
ARM = _CFG["rear_axle_to_ref_point"] + AHEAD             # from the no-slip point to that node [m]


def middle_state(x, y, yaw, v_ahead, v_left):
    """(x, y, yaw, v) of the car's middle, from the reported node's position and its velocity
    along the heading and to its left. MPPI frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    yaw_rate = v_left / ARM              # the node swings sideways as the car turns (Log/33)
    return x - AHEAD * c + LEFT * s, y - AHEAD * s - LEFT * c, yaw, v_ahead + LEFT * yaw_rate


def reported_node(x, y, yaw):
    """Where the reported node is when the car's middle stands at (x, y) with heading yaw: the
    position to give BeamNG when it places the car. MPPI frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x + AHEAD * c - LEFT * s, y + AHEAD * s + LEFT * c


def cylinder(wx, wy, r, name, height=2.0):
    """An obstacle of radius r [m] standing on the ground at (wx, wy). World frame."""
    return ProceduralCylinder(pos=(wx, wy, 0.5 * height), radius=2.0 * float(r), height=height,
                              name=name)
