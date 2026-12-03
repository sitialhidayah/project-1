"""Generator world Gazebo (SDF) dari layout.py.

Pakai:  python3 -m asv_sim.generate_world [output.sdf]
"""
import math
import os
import sys

from . import layout as L


def rgba(c, a=1.0):
    return f'{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {a}'


def material(c):
    return (f'<material><ambient>{rgba(c)}</ambient><diffuse>{rgba(c)}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def box_model(name, x, y, z, sx, sy, sz, color, collision=True, yaw=0.0):
    col = (f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
           if collision else '')
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<link name="l">{col}<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'{material(color)}</visual></link></model>')


def sphere_model(name, x, y, r, color):
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {r}  0 0 0</pose>'
            f'<link name="l"><collision name="c"><geometry><sphere><radius>{r}</radius></sphere></geometry></collision>'
            f'<visual name="v"><geometry><sphere><radius>{r}</radius></sphere></geometry>{material(color)}</visual>'
            f'</link></model>')


# ---------------------------------------------------------------- marka lapangan
SEG = {'0': 'abcdef', '1': 'bc', '2': 'abdeg', '3': 'abcdg', '4': 'bcfg', '5': 'acdfg',
       '6': 'acdefg', '7': 'abc', '8': 'abcdefg', '9': 'abcdfg', '-': 'g'}


class Marks:
    """Kumpulan visual datar (tanpa tabrakan) dalam satu model 'markings'."""

    def __init__(self):
        self.v = []

    def box(self, cx, cy, sx, sy, color, z=0.006, yaw=0.0, h=0.012):
        n = len(self.v)
        self.v.append(f'<visual name="m{n}"><pose>{cx:.3f} {cy:.3f} {z} 0 0 {yaw:.4f}</pose><geometry><box>'
                      f'<size>{sx:.3f} {sy:.3f} {h}</size></box></geometry>{material(color)}</visual>')

    def text(self, s, cx, cy, height=0.9, color=(0.22, 0.25, 0.28)):
        w, st, gap = height * 0.55, height * 0.11, height * 0.35
        total = len(s) * w + (len(s) - 1) * gap
        x0 = cx - total / 2
        for ch in s:
            for sg in SEG[ch]:
                px, py = {'a': (w / 2, height), 'b': (w, 0.75 * height), 'c': (w, 0.25 * height),
                          'd': (w / 2, 0), 'e': (0, 0.25 * height), 'f': (0, 0.75 * height),
                          'g': (w / 2, height / 2)}[sg]
                sx, sy = (w, st) if sg in 'adg' else (st, height / 2)
                self.box(x0 + px, cy - height / 2 + py, sx, sy, color, z=0.008)
            x0 += w + gap

    def xml(self):
        return '<model name="markings"><static>true</static><link name="l">' + ''.join(self.v) + '</link></model>'


def field_markings(draw_route=False):
    m = Marks()
    e = L.FIELD / 2
    white, grid = (0.97, 0.97, 0.97), (0.80, 0.84, 0.87)
    for k in range(-3, 4):                         # grid tiap 5 m
        v = 5.0 * k
        if abs(v) < e:
            m.box(0, v, L.FIELD, 0.04, grid)
            m.box(v, 0, 0.04, L.FIELD, grid)
    for (cx, cy, sx, sy) in [(0, -e, L.FIELD + 0.12, 0.12), (0, e, L.FIELD + 0.12, 0.12),
                             (-e, 0, 0.12, L.FIELD + 0.12), (e, 0, 0.12, L.FIELD + 0.12)]:
        m.box(cx, cy, sx, sy, white, z=0.008)      # garis batas
    if draw_route:                                 # jalur hasil planner A* (visual saja)
        try:
            from .planner import Planner
            pl = Planner()
            paths = pl.plan_route(L.START[:2], L.build_route())
            full = [L.START[:2]]
            for i in sorted(paths):
                full += paths[i][1:]
            last = full[0]
            for p in full[1:]:
                d = math.hypot(p[0] - last[0], p[1] - last[1])
                if d >= 0.45:
                    m.box((p[0] + last[0]) / 2, (p[1] + last[1]) / 2, d + 0.02, 0.07, (0.15, 0.15, 0.2),
                          z=0.010, yaw=math.atan2(p[1] - last[1], p[0] - last[0]))
                    last = p
        except Exception as ex:                    # tanpa cv2/numpy tetap jadi, hanya tanpa garis rute
            print('Peringatan: garis rute dilewati:', ex)
    return m.xml()


# ---------------------------------------------------------------- robot beroda
def rover():
    x, y, yaw = L.START
    cl, cw, ch = L.CHASSIS_L, L.CHASSIS_W, L.CHASSIS_H
    r, ww, wy = L.WHEEL_R, L.WHEEL_W, L.WHEEL_Y
    cz = 2 * 0.055 + ch / 2 + 0.005               # pusat sasis (bawah sasis tepat di atas kastor)
    m = 10.0
    ixx, iyy, izz = m / 12 * (cw ** 2 + ch ** 2), m / 12 * (cl ** 2 + ch ** 2), m / 12 * (cl ** 2 + cw ** 2)
    wi = 1.0 / 12 * (3 * r * r + ww * ww)
    wheel_tpl = '''
    <link name="{n}_wheel">
      <pose>0 {sy} {r} -1.5707 0 0</pose>
      <inertial><mass>1.0</mass><inertia><ixx>{wi:.5f}</ixx><iyy>{wi:.5f}</iyy><izz>{wz:.5f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="col"><geometry><cylinder><radius>{r}</radius><length>{ww}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="vis"><geometry><cylinder><radius>{r}</radius><length>{ww}</length></cylinder></geometry>{mat}</visual>
    </link>'''
    wheels = ''.join(wheel_tpl.format(n=n, sy=sy, r=r, ww=ww, wi=wi, wz=0.5 * r * r, mat=material((0.12, 0.12, 0.12)))
                     for n, sy in (('left', wy), ('right', -wy)))
    caster_tpl = '''
    <link name="caster_{n}">
      <pose>{cx} 0 0.055 0 0 0</pose>
      <inertial><mass>0.2</mass><inertia><ixx>0.0002</ixx><iyy>0.0002</iyy><izz>0.0002</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="col"><geometry><sphere><radius>0.055</radius></sphere></geometry>
        <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
      <visual name="vis"><geometry><sphere><radius>0.055</radius></sphere></geometry>{mat}</visual>
    </link>
    <joint name="caster_{n}_joint" type="fixed"><parent>chassis</parent><child>caster_{n}</child></joint>'''
    casters = ''.join(caster_tpl.format(n=n, cx=cx, mat=material((0.3, 0.3, 0.3)))
                      for n, cx in (('front', cl / 2 - 0.06), ('rear', -cl / 2 + 0.06)))
    joint_tpl = '''
    <joint name="{n}_wheel_joint" type="revolute"><parent>chassis</parent><child>{n}_wheel</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit></axis></joint>'''
    joints = ''.join(joint_tpl.format(n=n) for n in ('left', 'right'))
    return f'''<model name="{L.MODEL}">
    <pose>{x} {y} 0 0 0 {yaw:.5f}</pose>
    <link name="chassis">
      <pose>0 0 {cz:.3f} 0 0 0</pose>
      <inertial><mass>{m}</mass><inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="chassis_col"><geometry><box><size>{cl} {cw} {ch}</size></box></geometry></collision>
      <visual name="chassis_vis"><geometry><box><size>{cl} {cw} {ch}</size></box></geometry>{material((0.92, 0.92, 0.88))}</visual>
      <visual name="nose"><pose>{cl / 2 - 0.03} 0 0.0 0 0 0</pose><geometry><box><size>0.06 {cw} {ch + 0.004}</size></box></geometry>{material((0.95, 0.75, 0.05))}</visual>
      <visual name="mast"><pose>0.18 0 {ch / 2 + 0.07} 0 0 0</pose><geometry><box><size>0.04 0.04 0.14</size></box></geometry>{material((0.2, 0.2, 0.2))}</visual>
      <sensor name="front_camera" type="camera">
        <pose>{cl / 2} 0 {0.30 - cz:.3f} 0 0.05 0</pose>
        <always_on>1</always_on><update_rate>15</update_rate><visualize>false</visualize>
        <topic>camera/image_raw</topic>
        <camera>
          <horizontal_fov>1.2</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>80</far></clip>
        </camera>
      </sensor>
    </link>{wheels}{casters}{joints}
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>{L.WHEEL_SEP}</wheel_separation>
      <wheel_radius>{r}</wheel_radius>
      <odom_publish_frequency>30</odom_publish_frequency>
      <max_linear_velocity>1.5</max_linear_velocity><min_linear_velocity>-1.5</min_linear_velocity>
      <max_angular_velocity>2.5</max_angular_velocity><min_angular_velocity>-2.5</min_angular_velocity>
      <max_linear_acceleration>2.0</max_linear_acceleration><min_linear_acceleration>-2.0</min_linear_acceleration>
      <max_angular_acceleration>6.0</max_angular_acceleration><min_angular_acceleration>-6.0</min_angular_acceleration>
    </plugin>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_model_pose>true</publish_model_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
      <update_frequency>30</update_frequency>
    </plugin>
  </model>'''


def build(draw_route=False):
    parts = []
    c = 0.0
    # lantai: area lapangan (biru-abu, saturasi rendah supaya tidak terdeteksi sebagai 'biru') + tanah luar
    parts.append(box_model('floor', c, c, -0.05, L.FIELD + 4, L.FIELD + 4, 0.1, (0.58, 0.64, 0.68)))
    parts.append(box_model('ground', c, c, -0.16, 200, 200, 0.2, (0.36, 0.36, 0.34)))
    parts.append(field_markings(draw_route))
    for name, color, (x, y) in L.all_buoys():
        parts.append(sphere_model(name, x, y, L.BUOY_R, L.COLORS[color]))
    for color, b in L.BOXES.items():
        parts.append(box_model(f'box_{color}', b['c'][0], b['c'][1], L.BOX_Z,
                               L.BOX_SIZE, L.BOX_SIZE, L.BOX_SIZE, L.COLORS[color]))
    dx, dy = L.DOCK_CENTER
    parts.append(box_model('dock', dx, dy, 0.2, L.DOCK_SIZE[0], L.DOCK_SIZE[1], 0.4, (0.55, 0.40, 0.25)))
    for i, (x, y) in enumerate(L.DOCK_BALLS):
        parts.append(sphere_model(f'dock_ball{i + 1}', x, y, L.BALL_R, L.COLORS['blue']))
    parts.append(rover())

    gui_prop = ('<property key="resizable" type="bool">false</property><property key="width" type="double">5</property>'
                '<property key="height" type="double">5</property><property key="state" type="string">floating</property>'
                '<property key="showTitleBar" type="bool">false</property>')
    return f'''<?xml version="1.0" ?>
<!-- DIBUAT OTOMATIS oleh asv_sim/generate_world.py dari layout.py. Jangan edit tangan. -->
<sdf version="1.9">
  <world name="asv_field">
    <physics name="default_physics" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.78 0.84 0.90 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.7 0.7 0.7 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.6 0.6 0.6</ambient_light>
        <background_color>0.78 0.84 0.9</background_color>
        <camera_pose>0 -27 21 0 0.66 1.5708</camera_pose>
      </plugin>
      <plugin filename="EntityContextMenuPlugin" name="Entity context menu"><gz-gui>{gui_prop}</gz-gui></plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"><gz-gui>{gui_prop}</gz-gui></plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control"><gz-gui>{gui_prop}</gz-gui></plugin>
      <plugin filename="CameraTracking" name="Camera Tracking"><gz-gui>{gui_prop}</gz-gui></plugin>
      <plugin filename="WorldStats" name="World stats">
        <gz-gui>
          <title>World stats</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">110</property>
          <property type="double" key="width">290</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors>
        </gz-gui>
        <sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor><iterations>false</iterations>
      </plugin>
    </gui>
{chr(10).join('    ' + p for p in parts)}
  </world>
</sdf>
'''


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'worlds', 'asv_field.sdf')
    with open(out, 'w') as f:
        f.write(build())
    print('World ditulis:', out)


if __name__ == '__main__':
    main()
