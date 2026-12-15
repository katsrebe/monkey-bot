#!/usr/bin/env python3
"""Write worlds/banana_field.sdf: Banana Bot V2's playground.

An open 10 x 10 m field with a low fence, a few rocks, crates and tree trunks,
6 bananas lying flat at random spots, and a yellow "banana zone" in the
back-left corner where the robot drops them. The robot starts at the origin
facing +x, with clear space around it.

Edit the lists below and run this again (--seed N shuffles the bananas):
    python3 scripts/make_banana_field.py [--seed N]
"""
import argparse
import math
import os
import random

FIELD = 10.0          # inside size of the fenced area (m), centred on the origin
FENCE_H = 0.4         # fence height; the lidar (at ~0.18 m) sees it
FENCE_T = 0.1         # fence thickness

# Obstacles. The lidar is about 0.18 m above the ground,
# so everything must be taller than that to show up on the map.
# box:      (name, x, y, yaw, size_x, size_y, size_z, colour)
# cylinder: (name, x, y, radius, height, colour)
# sphere:   (name, x, y, radius, colour)   (a boulder sitting on the ground)
WOOD = '0.6 0.42 0.25'
DARK_WOOD = '0.4 0.27 0.15'
BARK = '0.33 0.22 0.13'
ROCK = '0.5 0.46 0.4'
BOXES = [
    ('crate_1', 2.5, 2.0, 0.3, 0.6, 0.6, 0.5, WOOD),
    ('crate_2', -0.6, -2.7, -0.5, 0.5, 0.8, 0.4, DARK_WOOD),
]
CYLINDERS = [
    ('trunk_1', 3.0, -2.5, 0.25, 0.8, BARK),
    ('trunk_2', -3.0, 2.8, 0.2, 0.7, BARK),
    ('rock_1', 0.5, 3.5, 0.4, 0.35, ROCK),
]
SPHERES = [
    ('rock_2', 4.0, 0.8, 0.35, ROCK),
]

# Banana zone: a flat yellow square in the back-left corner of the field
# (visual only, no collision, so the robot just drives onto it).
ZONE_X, ZONE_Y, ZONE_SIZE = -3.9, -3.9, 1.6

# Bananas: real size (~20 cm), lying flat, loose and light, so the robot can
# pick them up later. Their spots are random but repeatable: the same SEED
# always gives the same field. New layout: python3 make_banana_field.py --seed 42
N_BANANAS = 6
SEED = 20            # picked because it spreads bananas over the whole field
BANANA_MASS = 0.12
SPAWN_CLEAR = 1.3     # keep this much free space around the robot's start
BANANA_GAP = 1.2      # min distance between two bananas
OBSTACLE_GAP = 0.6    # min free space between a banana and an obstacle's edge
WALL_GAP = 0.6        # min distance from the fence


def random_bananas(seed, n=N_BANANAS):
    """Pick n (x, y, yaw) spots that keep the start, the zone and paths clear."""
    rng = random.Random(seed)
    obstacles = ([(b[1], b[2], math.hypot(b[4], b[5]) / 2) for b in BOXES]
                 + [(c[1], c[2], c[3]) for c in CYLINDERS]
                 + [(s[1], s[2], s[3]) for s in SPHERES])
    lim = FIELD / 2 - WALL_GAP
    zone_lim = ZONE_SIZE / 2 + 0.5
    picked = []
    for _ in range(10000):
        x, y = rng.uniform(-lim, lim), rng.uniform(-lim, lim)
        if math.hypot(x, y) < SPAWN_CLEAR:
            continue
        if abs(x - ZONE_X) < zone_lim and abs(y - ZONE_Y) < zone_lim:
            continue
        if any(math.hypot(x - ox, y - oy) < r + OBSTACLE_GAP for ox, oy, r in obstacles):
            continue
        if any(math.hypot(x - bx, y - by) < BANANA_GAP for bx, by, _ in picked):
            continue
        picked.append((round(x, 2), round(y, 2), round(rng.uniform(-math.pi, math.pi), 2)))
        if len(picked) == n:
            return picked
    raise SystemExit(f'Could only fit {len(picked)} bananas; loosen the gaps.')


def material(rgb):
    return (f'<material><ambient>{rgb} 1</ambient>'
            f'<diffuse>{rgb} 1</diffuse></material>')


def box_model(name, x, y, yaw, sx, sy, sz, rgb):
    geo = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {sz / 2} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="c">{geo}</collision>
        <visual name="v">{geo}
          {material(rgb)}</visual>
      </link>
    </model>'''


def cylinder_model(name, x, y, r, h, rgb):
    geo = f'<geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>'
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h / 2} 0 0 0</pose>
      <link name="link">
        <collision name="c">{geo}</collision>
        <visual name="v">{geo}
          {material(rgb)}</visual>
      </link>
    </model>'''


def sphere_model(name, x, y, r, rgb):
    geo = f'<geometry><sphere><radius>{r}</radius></sphere></geometry>'
    # Sunk a little into the ground so it looks like a boulder, not a ball
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {r * 0.7:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c">{geo}</collision>
        <visual name="v">{geo}
          {material(rgb)}</visual>
      </link>
    </model>'''


def fence():
    half = FIELD / 2 + FENCE_T / 2
    length = FIELD + 2 * FENCE_T
    parts = []
    for i, (x, y, sx, sy) in enumerate([
            (half, 0, FENCE_T, length), (-half, 0, FENCE_T, length),
            (0, half, length, FENCE_T), (0, -half, length, FENCE_T)]):
        geo = f'<geometry><box><size>{sx} {sy} {FENCE_H}</size></box></geometry>'
        parts.append(
            f'        <collision name="side_{i}_c"><pose>{x} {y} {FENCE_H / 2} 0 0 0</pose>{geo}</collision>\n'
            f'        <visual name="side_{i}_v"><pose>{x} {y} {FENCE_H / 2} 0 0 0</pose>{geo}\n'
            f'          {material(WOOD)}</visual>')
    return '''
    <!-- Low wooden fence around the field -->
    <model name="fence">
      <static>true</static>
      <link name="link">
''' + '\n'.join(parts) + '''
      </link>
    </model>'''


def banana(i, x, y, yaw):
    m = BANANA_MASS
    # Collision box 0.20 x 0.05 x 0.04 m; inertia of a solid box that size
    sx, sy, sz = 0.2, 0.05, 0.04
    ixx = m / 12 * (sy * sy + sz * sz)
    iyy = m / 12 * (sx * sx + sz * sz)
    izz = m / 12 * (sx * sx + sy * sy)
    yellow = material('1 0.85 0.1')
    return f'''
    <model name="banana_{i}">
      <pose>{x} {y} 0.021 0 0 {yaw}</pose>
      <link name="link">
        <inertial>
          <mass>{m}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <visual name="mid"><pose>0 0 0 0 1.5708 0</pose>
          <geometry><capsule><radius>0.02</radius><length>0.07</length></capsule></geometry>
          {yellow}</visual>
        <visual name="left"><pose>-0.06 0.012 0.008 0 1.5708 -0.4</pose>
          <geometry><capsule><radius>0.018</radius><length>0.06</length></capsule></geometry>
          {yellow}</visual>
        <visual name="right"><pose>0.06 0.012 0.008 0 1.5708 0.4</pose>
          <geometry><capsule><radius>0.018</radius><length>0.06</length></capsule></geometry>
          {yellow}</visual>
        <visual name="stem"><pose>0.105 0.03 0.012 0 1.5708 0.6</pose>
          <geometry><cylinder><radius>0.006</radius><length>0.03</length></cylinder></geometry>
          {material('0.35 0.25 0.1')}</visual>
        <collision name="c">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>'''


def banana_zone():
    s = ZONE_SIZE
    rim_w, rim_h = 0.05, 0.02
    rims = []
    for i, (dx, dy, sx, sy) in enumerate([
            (s / 2, 0, rim_w, s + rim_w), (-s / 2, 0, rim_w, s + rim_w),
            (0, s / 2, s + rim_w, rim_w), (0, -s / 2, s + rim_w, rim_w)]):
        rims.append(
            f'        <visual name="rim_{i}"><pose>{dx} {dy} {rim_h / 2} 0 0 0</pose>'
            f'<geometry><box><size>{sx} {sy} {rim_h}</size></box></geometry>\n'
            f'          {material("0.9 0.5 0.05")}</visual>')
    c = s / 2  # flag in the back-left corner
    return f'''
    <!-- Banana zone: drop bananas here. Visual only (no collision), so the
         robot drives straight onto it and the lidar doesn't see it. -->
    <model name="banana_zone">
      <static>true</static>
      <pose>{ZONE_X} {ZONE_Y} 0 0 0 0</pose>
      <link name="link">
        <visual name="pad"><pose>0 0 0.002 0 0 0</pose>
          <geometry><box><size>{s} {s} 0.004</size></box></geometry>
          {material('1 0.88 0.3')}</visual>
''' + '\n'.join(rims) + f'''
        <visual name="pole"><pose>{-c} {-c} 0.45 0 0 0</pose>
          <geometry><cylinder><radius>0.015</radius><length>0.9</length></cylinder></geometry>
          {material('0.3 0.3 0.3')}</visual>
        <visual name="flag"><pose>{-c + 0.11} {-c - 0.11} 0.78 0 0 -0.785</pose>
          <geometry><box><size>0.3 0.006 0.2</size></box></geometry>
          {material('0.9 0.5 0.05')}</visual>
      </link>
    </model>'''


def world(seed):
    bananas = random_bananas(seed)
    models = [fence(), banana_zone()]
    models += [box_model(*b) for b in BOXES]
    models += [cylinder_model(*c) for c in CYLINDERS]
    models += [sphere_model(*s) for s in SPHERES]
    models += [banana(i + 1, *b) for i, b in enumerate(bananas)]
    spots = '\n'.join(f'    banana_{i + 1}: x={x:5.2f}  y={y:5.2f}'
                      for i, (x, y, _) in enumerate(bananas))
    return f'''<?xml version="1.0"?>
<!--
  Banana field for Banana Bot (Monkey Bot V2). A fenced {FIELD:g} x {FIELD:g} m field,
  centred on the origin where the robot starts (facing +x). {len(bananas)} loose bananas
  lie flat at random spots (seed {seed}); the yellow banana zone in the corner at
  ({ZONE_X}, {ZONE_Y}) is where they go.
{spots}
  Generated by scripts/make_banana_field.py; edit the field there, not here.
-->
<sdf version="1.9">
  <world name="banana_field">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <!-- Runs the robot's sensors (the lidar). ogre2 = Gazebo's renderer -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!-- Pale sky, soft fill light, no debug grid over the grass -->
    <scene>
      <ambient>0.55 0.55 0.5 1</ambient>
      <background>0.82 0.88 0.9 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- Grass -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          {material('0.42 0.6 0.3')}
        </visual>
      </link>
    </model>
''' + ''.join(models) + '''
  </world>
</sdf>
'''


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--seed', type=int, default=SEED,
                        help=f'banana layout; same seed = same field (default {SEED})')
    args = parser.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, '..', 'worlds', 'banana_field.sdf')
    with open(out, 'w') as f:
        f.write(world(args.seed))
    print('wrote', os.path.normpath(out), 'with seed', args.seed)
