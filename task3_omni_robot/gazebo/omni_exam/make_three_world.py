# makes worlds/omni_three.sdf + worlds/legend.png
# 3 omni robots side by side (circle, rectangle, zig-zag), each its own colour,
# a thin see-through line on the floor = the path it follows, legend panel on the right
# run once after changing a path:  python make_three_world.py   (needs numpy + pillow)

import math
import os
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'omni_exam'))
from kinematics import circle, rectangle, zigzag, L, R_WHEEL   # same paths as the node

S = 1.6   # robots drawn 1.6x bigger so they are easy to see (kinematics unchanged)

# name, path, colour (r g b), where the robot starts in the world (x, y)
ROBOTS = [
    ['circle',    circle(),    (1.00, 0.55, 0.10), (2.0, -1.6)],   # front left
    ['rectangle', rectangle(), (0.15, 0.45, 1.00), (2.8, -2.2)],   # front right
    ['zigzag',    zigzag(),    (0.20, 0.75, 0.30), (0.0, 0.5)],    # back row
]
LABELS = {'circle': 'Circle   r = 1 m',
          'rectangle': 'Rectangle   2 x 1.2 m',
          'zigzag': 'Zig-zag   4 legs, 3.2 m'}
LEGEND_POS = (4.65, 1.0)      # legend panel centre (x, y), leans back towards the camera
LEGEND_SIZE = (2.0, 1.23)     # width, height [m]


def colour(c, a=1.0):
    return '%.2f %.2f %.2f %.2f' % (c[0], c[1], c[2], a)


def robot_model(name, c, x0, y0, yaw):
    # body + 3 wheels (at 60, 180, -60 deg like the J rows) + white front bar
    z = 0.06 * S
    out = []
    out.append('    <model name="%s">' % name)
    out.append('      <pose>%.3f %.3f %.3f 0 0 %.4f</pose>' % (x0, y0, z, yaw))
    out.append('      <link name="base">')
    out.append('        <gravity>false</gravity>')
    out.append('        <inertial><mass>3.0</mass><inertia><ixx>0.03</ixx><iyy>0.03</iyy><izz>0.05</izz></inertia></inertial>')
    out.append('        <visual name="body"><geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry>'
               % (0.15 * S, 0.08 * S))
    out.append('          <material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>' % (colour(c), colour(c)))
    out.append('        <visual name="front"><pose>%.3f 0 %.3f 0 0 0</pose><geometry><box><size>%.3f %.3f %.3f</size></box></geometry>'
               % (0.15 * S, 0.05 * S, 0.10 * S, 0.04 * S, 0.02 * S))
    out.append('          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>')
    for k, a in enumerate([60, 180, -60]):
        ar = math.radians(a)
        out.append('        <visual name="wheel%d"><pose>%.3f %.3f %.3f 1.5708 0 %.4f</pose>'
                   % (k + 1, L * S * math.cos(ar), L * S * math.sin(ar), -0.03 * S, ar + math.pi / 2))
        out.append('          <geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry>'
                   % (R_WHEEL * S, 0.02 * S))
        out.append('          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>')
    out.append('      </link>')
    out.append('      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>')
    out.append('      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">')
    out.append('        <odom_frame>%s_odom</odom_frame><robot_base_frame>%s</robot_base_frame><dimensions>2</dimensions>' % (name, name))
    out.append('        <odom_publish_frequency>50</odom_publish_frequency>')
    out.append('      </plugin>')
    out.append('    </model>')
    return out


def path_marker(name, path, c, x0, y0):
    # thin flat see-through strips on the floor along the path
    xy = path[:, 0:2] - path[0, 0:2] + np.array([x0, y0])
    pts = [xy[0]]
    for p in xy[1:]:                       # keep a point every ~8 cm (skips turn-on-the-spot points)
        if np.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) > 0.08:
            pts.append(p)
    if np.hypot(xy[-1][0] - pts[-1][0], xy[-1][1] - pts[-1][1]) > 0.005:
        pts.append(xy[-1])
    out = ['    <model name="%s_path"><static>true</static><link name="l">' % name]
    for k in range(len(pts) - 1):
        a, b = pts[k], pts[k + 1]
        mid = (a + b) / 2
        ln = np.hypot(b[0] - a[0], b[1] - a[1])
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        out.append('      <visual name="s%d"><pose>%.3f %.3f 0.002 0 0 %.4f</pose>' % (k, mid[0], mid[1], ang))
        out.append('        <geometry><box><size>%.3f 0.03 0.002</size></box></geometry><transparency>0.45</transparency>' % (ln + 0.03))
        out.append('        <material><ambient>%s</ambient><diffuse>%s</diffuse></material><cast_shadows>false</cast_shadows></visual>'
                   % (colour(c), colour(c)))
    # small ring at the start point
    out.append('      <visual name="start"><pose>%.3f %.3f 0.002 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>0.003</length></cylinder></geometry>'
               % (xy[0][0], xy[0][1]))
    out.append('        <transparency>0.3</transparency><material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>'
               % (colour(c), colour(c)))
    out.append('    </link></model>')
    return out


def find_font(size):
    for f in ['/System/Library/Fonts/Supplemental/Arial.ttf', '/System/Library/Fonts/Helvetica.ttc',
              '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']:
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


def make_legend(file):
    W, H = 1040, 640
    img = Image.new('RGB', (W, H), (250, 250, 250))
    d = ImageDraw.Draw(img)
    d.rectangle([6, 6, W - 7, H - 7], outline=(60, 60, 60), width=6)
    d.text((50, 40), 'Task 3: omni robots', fill=(20, 20, 20), font=find_font(70))
    d.text((52, 125), 'path -> IK -> FK -> Gazebo', fill=(90, 90, 90), font=find_font(48))
    y = 215
    for name, path, c, start in ROBOTS:
        rgb = tuple(int(255 * v) for v in c)
        d.ellipse([55, y, 125, y + 70], fill=rgb, outline=(40, 40, 40), width=3)
        d.text((155, y + 6), LABELS[name], fill=(20, 20, 20), font=find_font(56))
        y = y + 105
    d.text((52, y + 10), 'line on floor = path,  white = front', fill=(90, 90, 90), font=find_font(46))
    img.save(file)


def main():
    lines = ['<?xml version="1.0"?>',
             '<!-- made by make_three_world.py : 3 omni robots side by side + path lines + legend -->',
             '<sdf version="1.9">',
             '  <world name="omni_three">',
             '    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>',
             '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
             '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
             '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
             '    <scene><shadows>false</shadows><grid>false</grid><ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.88 0.92 1</background></scene>',
             '    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>',
             '      <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.3 0.3 -0.9</direction></light>',
             '    <model name="ground"><static>true</static><link name="link">',
             '      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry></collision>',
             '      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>',
             '        <material><ambient>0.75 0.75 0.75 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>',
             '    </link></model>']
    for name, path, c, start in ROBOTS:
        lines += path_marker(name, path, c, start[0], start[1])
        lines += robot_model(name, c, start[0], start[1], path[0, 2])
    # legend: board on the right, leaning back so it faces the camera, picture on its front
    lx, ly = LEGEND_POS
    w, h = LEGEND_SIZE
    lines += ['    <model name="legend"><static>true</static><link name="l">',
              '      <visual name="board"><pose>%.2f %.2f %.2f 1.05 0 0</pose>' % (lx, ly, h * 0.45 + 0.05),   # 1.05 rad = leaning back 30 deg
              '        <geometry><plane><normal>0 0 1</normal><size>%.2f %.2f</size></plane></geometry>' % (w, h),
              '        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>',
              '          <pbr><metal><albedo_map>legend.png</albedo_map></metal></pbr></material>',
              '      </visual>',
              '    </link></model>']
    lines += ['  </world>', '</sdf>', '']
    worlds = os.path.join(HERE, 'worlds')
    with open(os.path.join(worlds, 'omni_three.sdf'), 'w') as f:
        f.write('\n'.join(lines))
    make_legend(os.path.join(worlds, 'legend.png'))
    print('wrote worlds/omni_three.sdf and worlds/legend.png')


main()
