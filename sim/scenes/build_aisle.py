"""Generates sim/scenes/aisle.xml.  Run:  python -m sim.scenes.build_aisle
Geometry comes from sim/layout.py; edit there (or here), then regenerate."""
import sys
from pathlib import Path
from sim.layout import FLOOR, RACK_Y, SLED_SLOT, U_HEIGHT as U, LED_DY, NUM_U, slot_z as uz
SLED_U = SLED_SLOT[1]
sz = uz(SLED_U)

racks = []
for r, yc in RACK_Y.items():
    g = [f'<!-- rack {r} -->',
         f'<geom name="r{r}_sideL" class="rackframe" pos="1.4 {yc+0.29} 1.03" size="0.4 0.01 0.935"/>',
         f'<geom name="r{r}_sideR" class="rackframe" pos="1.4 {yc-0.29} 1.03" size="0.4 0.01 0.935"/>',
         f'<geom name="r{r}_back" class="rackframe" pos="1.79 {yc} 1.03" size="0.01 0.28 0.935"/>',
         f'<geom name="r{r}_top" class="rackframe" pos="1.4 {yc} 1.975" size="0.4 0.3 0.01"/>',
         f'<geom name="r{r}_bot" class="rackframe" pos="1.4 {yc} 0.09" size="0.4 0.3 0.01"/>']
    for u in range(1, NUM_U + 1):
        if r == 2 and u == SLED_U: continue
        shade = 0.22 + 0.04 * (u % 3)
        g.append(f'<geom name="r{r}_u{u}_face" class="face" pos="0.995 {yc} {uz(u):.4f}" size="0.005 0.23 0.0185" rgba="{shade} {shade} {shade+0.03} 1"/>')
        g.append(f'<geom name="r{r}_u{u}_led" class="led" pos="0.9885 {yc+LED_DY} {uz(u):.4f}" size="0.0025 0.007 0.007"/>')
    # Opaque interior behind the faceplates (otherwise the camera sees through the 1U gaps).
    # The sled bay in rack 2 stays open. Visual only.
    def fill(name, z0, z1):
        return (f'<geom name="r{r}_{name}" type="box" pos="1.39 {yc} {(z0+z1)/2:.4f}" '
                f'size="0.39 0.28 {(z1-z0)/2:.4f}" rgba="0.08 0.08 0.09 1"/>')
    lo, hi = FLOOR + 0.005, FLOOR + NUM_U * U
    if r == SLED_SLOT[0]:
        g.append(fill("fill_lo", lo, uz(SLED_U) - U / 2))
        g.append(fill("fill_hi", uz(SLED_U) + U / 2, hi))
    else:
        g.append(fill("fill", lo, hi))
    racks.append("\n    ".join(g))

xml = f'''<mujoco model="rackdaemon_aisle">
  <!-- Milestone 1 scene. Rack 2 / U{SLED_U} holds an interactive server sled.
       Collision masks (contype/conaffinity bitmasks):
         1  robot geoms (conaff 2: no self-collision)   2  sled handle   4  detent pin
         8  sled body + detent bumps                   16 rack frame
       Robot<->handle, robot<->rack frame, pin<->sled/bumps collide; nothing else.
       Elliptic friction cone: needed for a creep-free finger grip. Do NOT enable noslip: it makes
       the detent pin stick to the sled. -->
  <compiler angle="degree"/>
  <option timestep="0.002" integrator="implicitfast" gravity="0 0 -9.81" cone="elliptic"/>
  <visual><global offwidth="1280" offheight="720"/><headlight ambient="0.5 0.5 0.5" diffuse="0.6 0.6 0.6" specular="0 0 0"/></visual>

  <default>
    <geom contype="0" conaffinity="0"/>
    <default class="rackframe"><geom type="box" contype="16" conaffinity="1" rgba="0.12 0.12 0.14 1"/></default>
    <default class="face"><geom type="box"/></default>
    <default class="led"><geom type="box" rgba="0 1 0 1"/></default>
    <default class="robot"><geom contype="1" conaffinity="2" rgba="0.85 0.85 0.9 1"/></default>
    <default class="finger"><geom type="box" contype="1" conaffinity="2" friction="1.5 0.01 0.001" rgba="0.2 0.2 0.25 1"/></default>
  </default>

  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" diffuse="0.8 0.8 0.8"/>
    <light pos="-1 0 2" dir="0.5 0 -1" diffuse="0.4 0.4 0.4"/>
    <geom name="floor" type="plane" size="4 4 0.1" rgba="0.55 0.55 0.58 1"/>

    {chr(10).join("    "+r if i else r for i, r in enumerate(racks))}

    <!-- Detent pin: spring-loaded plunger fixed to the rack, rides on the sled top.
         The sled's bump (45-degree ridge) must be forced past it: a snap latch
         that yields at ~30-35 N. Pulling below that cannot extract the sled. -->
    <body name="pin" pos="1.05 0 {sz + 0.018 + 0.004:.4f}">
      <joint name="pin_z" type="slide" axis="0 0 1" range="-0.01 0.03" stiffness="1000" springref="-0.012" damping="2"/>
      <geom name="pin_tip" type="sphere" size="0.004" mass="0.05" contype="4" conaffinity="8" friction="0.02 0.001 0.0001" rgba="0.9 0.7 0.1 1"/>
      <geom type="capsule" fromto="0 0 0 0 0 0.05" size="0.002" rgba="0.9 0.7 0.1 1"/>
    </body>

    <!-- Server sled: slides out toward the aisle (-x). qpos = extension in metres. -->
    <body name="sled" pos="1.25 0 {sz:.4f}">
      <joint name="sled_slide" type="slide" axis="-1 0 0" range="0 0.40" damping="5" frictionloss="2"/>
      <geom name="sled_body" type="box" size="0.25 0.21 0.018" mass="3" contype="8" conaffinity="4" rgba="0.3 0.32 0.36 1"/>
      <geom name="sled_bump" type="box" size="0.0085 0.06 0.0085" pos="-0.175 0 0.018" euler="0 45 0" contype="8" conaffinity="4" rgba="0.9 0.7 0.1 1"/>
      <geom name="sled_handle" type="box" size="0.02 0.02 0.012" pos="-0.27 0 0" mass="0.1" contype="2" conaffinity="1" friction="1.5 0.01 0.001" rgba="0.9 0.35 0.1 1"/>
      <site name="handle_site" pos="-0.27 0 0" size="0.003"/>
      <geom name="r2_u18_led" class="led" pos="-0.2515 {LED_DY} 0" size="0.0025 0.007 0.007"/>
    </body>

    <!-- Wheeled mobile manipulator: planar base (x,y), telescoping mast (z),
         arm extension (x), 2-finger parallel gripper. Gravity-compensated; all
         motion is via force-limited actuators (see control/impedance_arm.py). -->
    <body name="base" pos="0.15 0.6 0.06" gravcomp="1">
      <joint name="base_x" type="slide" axis="1 0 0" range="-0.5 0.55" damping="20"/>
      <joint name="base_y" type="slide" axis="0 1 0" range="-1.4 1.0" damping="20"/>
      <geom class="robot" name="chassis" type="box" size="0.25 0.2 0.06" mass="20"/>
      <geom class="robot" name="mast_col" type="box" size="0.03 0.05 1.1" pos="0.2 0 1.1" mass="2"/>
      <body name="carriage" pos="0.2 0 0" gravcomp="1">
        <joint name="mast_z" type="slide" axis="0 0 1" range="0 2.2" damping="30"/>
        <camera name="mast_cam" pos="0.05 0 0.12" xyaxes="0 -1 0 0 0 1" fovy="60"/>
        <geom class="robot" type="box" size="0.05 0.12 0.04" mass="3"/>
        <body name="arm" pos="0 0 0" gravcomp="1">
          <joint name="arm_x" type="slide" axis="1 0 0" range="0 0.6" damping="5"/>
          <geom class="robot" type="box" size="0.2 0.02 0.02" pos="-0.07 0 0" mass="1.5"/>
          <body name="hand" pos="0.15 0 0" gravcomp="1">
            <geom class="robot" type="box" size="0.02 0.07 0.025" pos="-0.02 0 0" mass="0.5"/>
            <site name="hand_site" pos="0 0 0" size="0.003"/>
            <body name="finger_l" pos="0.03 0.05 0" gravcomp="1">
              <joint name="finger_l" type="slide" axis="0 -1 0" range="0 0.04" damping="40"/>
              <geom class="finger" size="0.03 0.006 0.015" mass="0.1"/>
            </body>
            <body name="finger_r" pos="0.03 -0.05 0" gravcomp="1">
              <joint name="finger_r" type="slide" axis="0 1 0" range="0 0.04" damping="40"/>
              <geom class="finger" size="0.03 0.006 0.015" mass="0.1"/>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

  <!-- Motors: ctrl is a force in N, written by the Python controller. -->
  <actuator>
    <motor name="a_base_x" joint="base_x" ctrllimited="true" ctrlrange="-500 500"/>
    <motor name="a_base_y" joint="base_y" ctrllimited="true" ctrlrange="-500 500"/>
    <motor name="a_mast_z" joint="mast_z" ctrllimited="true" ctrlrange="-500 500"/>
    <motor name="a_arm_x" joint="arm_x" ctrllimited="true" ctrlrange="-150 150"/>
    <motor name="a_finger_l" joint="finger_l" ctrllimited="true" ctrlrange="-60 60"/>
    <motor name="a_finger_r" joint="finger_r" ctrllimited="true" ctrlrange="-60 60"/>
  </actuator>
</mujoco>
'''
out = Path(__file__).parent / "aisle.xml"
out.write_text(xml)
print("wrote", out)
