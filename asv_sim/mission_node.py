"""Node misi: path planning (A*) + pure pursuit + state machine + vision.

PLAN : bangun peta biaya, rencanakan jalur global lewat semua titik wajib (A*).
RUN  : ikuti jalur -> foto kotak -> docking.  Pose: /asv/pose (ground truth Gazebo).
Untuk RViz: TF map->base_link, /asv/global_path, /asv/trail, /asv/costmap, /asv/lookahead.
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from . import core, layout as L, vision
from .planner import Planner

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)


def yaw_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_image_msg(rgb, stamp, frame_id='camera'):
    m = Image()
    m.header.stamp = stamp
    m.header.frame_id = frame_id
    m.height, m.width = rgb.shape[:2]
    m.encoding = 'rgb8'
    m.step = m.width * 3
    m.data = np.ascontiguousarray(rgb).tobytes()
    return m


def to_path_msg(points, stamp):
    p = Path()
    p.header.frame_id = 'map'
    p.header.stamp = stamp
    for x, y in points:
        ps = PoseStamped()
        ps.header = p.header
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.w = 1.0
        p.poses.append(ps)
    return p


class Mission(Node):
    def __init__(self):
        super().__init__('asv_mission')
        self.declare_parameter('imaging_order', 'blue,green')
        self.declare_parameter('save_dir', os.path.expanduser('~/asv_captures'))
        self.declare_parameter('timeout', 420.0)
        order = tuple(self.get_parameter('imaging_order').value.split(','))
        self.save_dir = self.get_parameter('save_dir').value
        os.makedirs(self.save_dir, exist_ok=True)

        self.steps = L.build_route(order)
        self.paths = {}
        self.i = 0
        self.pidx = 0
        self.pose = None
        self.frame = None
        self.frame_t = -1e9
        self.dets = {}
        self.state = 'WAIT_POSE'
        self.t_start = None
        self.t_end = None
        self.captures = {}
        self.docked = False
        self.cap = None
        self.dock = None
        self.back_until = 0.0
        self.prog = None
        self.trail = []
        self.last_trail_t = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/asv/status', 10)
        self.dbg_pub = self.create_publisher(Image, '/asv/debug_image', 1)
        # foto dikirim sekali, jadi di-latch supaya RViz yang dibuka belakangan tetap menampilkannya
        self.img_pub = {'green': self.create_publisher(Image, '/asv/surface_image', LATCH),
                        'blue': self.create_publisher(Image, '/asv/underwater_image', LATCH)}
        self.path_pub = self.create_publisher(Path, '/asv/global_path', LATCH)
        self.trail_pub = self.create_publisher(Path, '/asv/trail', 1)
        self.cost_pub = self.create_publisher(OccupancyGrid, '/asv/costmap', LATCH)
        self.carrot_pub = self.create_publisher(Marker, '/asv/lookahead', 1)
        self.tf_br = TransformBroadcaster(self)
        self.create_subscription(TFMessage, '/asv/pose', self.on_pose, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.publish_status)
        self.create_timer(0.5, self.publish_trail)
        self.get_logger().info(f'Misi siap. Urutan foto: {order}. Menunggu pose...')

    # ---------------------------------------------------------------- util
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, wz):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(wz)
        self.cmd_pub.publish(m)

    def publish_status(self):
        label = self.steps[self.i]['label'] if self.i < len(self.steps) else ''
        self.status_pub.publish(String(data=json.dumps(dict(
            state=self.state, step=self.i, total=len(self.steps), label=label,
            t_start=self.t_start, t_end=self.t_end,
            captures=self.captures, docked=self.docked))))

    def publish_trail(self):
        if self.trail:
            self.trail_pub.publish(to_path_msg(self.trail, self.get_clock().now().to_msg()))

    def pub_carrot(self, xy):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'lookahead', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(xy[0]), float(xy[1]), 0.1
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.3
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 1.0, 1.0
        self.carrot_pub.publish(m)

    # ---------------------------------------------------------- callbacks
    def on_pose(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id == L.MODEL:
                p = tr.transform.translation
                self.pose = (p.x, p.y, yaw_from_quat(tr.transform.rotation))
                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id, t.child_frame_id = 'map', 'base_link'
                t.transform = tr.transform
                self.tf_br.sendTransform(t)
                now = self.now()
                if now - self.last_trail_t > 0.25 and self.state == 'RUN':
                    self.last_trail_t = now
                    self.trail.append((p.x, p.y))

    def on_image(self, msg):
        if msg.encoding != 'rgb8':
            return
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self.frame = arr
        self.frame_t = self.now()
        self.dets = {c: vision.find_blobs(arr, c, 15) for c in ('red', 'green', 'blue')}
        self.dbg_pub.publish(to_image_msg(vision.annotate(arr, self.dets), msg.header.stamp))

    # ----------------------------------------------------------- state machine
    def do_plan(self, x, y):
        t0 = time.time()
        pl = Planner()
        self.paths = pl.plan_route((x, y), self.steps)
        full = [(x, y)]
        for i in sorted(self.paths):
            full += self.paths[i][1:]
        stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(to_path_msg(full, stamp))
        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = 'map', stamp
        g.info.resolution, g.info.width, g.info.height = pl.res, pl.n, pl.n
        g.info.origin.position.x = g.info.origin.position.y = -pl.ext
        g.info.origin.orientation.w = 1.0
        g.data = pl.costmap_int8().tolist()
        self.cost_pub.publish(g)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(full, full[1:]))
        self.get_logger().info(f'Path planning A* selesai: {len(self.paths)} segmen, '
                               f'{length:.0f} m, {time.time() - t0:.2f} s')

    def next_step(self):
        self.i += 1
        self.pidx = 0
        self.cap = None
        self.dock = None
        self.prog = None
        if self.i < len(self.steps):
            self.get_logger().info(f"[{self.i + 1}/{len(self.steps)}] {self.steps[self.i]['label']}")

    def finish(self, state):
        self.state = state
        self.t_end = self.now()
        self.send(0.0, 0.0)
        self.publish_status()
        self.get_logger().info(f'{state}. Waktu misi {self.t_end - self.t_start:.1f} s')

    def tick(self):
        if self.pose is None:
            return
        t = self.now()
        x, y, yaw = self.pose

        if self.state == 'WAIT_POSE':
            self.state = 'PLAN'
            return
        if self.state == 'PLAN':
            self.do_plan(x, y)
            self.state = 'RUN'
            self.t_start = self.now()
            self.get_logger().info(f"[1/{len(self.steps)}] {self.steps[0]['label']}")
            return
        if self.state != 'RUN':
            return
        if t - self.t_start > self.get_parameter('timeout').value:
            self.finish('FAILED')
            return
        if self.i >= len(self.steps):
            self.finish('FINISHED')
            return
        if t < self.back_until:
            self.send(-0.4, 0.0)
            return

        step = self.steps[self.i]
        if step['type'] == 'goto':
            self.do_goto(step, x, y, yaw, t)
        elif step['type'] == 'capture':
            self.do_capture(step, x, y, yaw, t)
        else:
            self.do_dock(step, x, y, yaw, t)

    # ------------------------------------------------------------- langkah
    def stuck_check(self, x, y, t):
        if self.prog is None:
            self.prog = (x, y, t)
        elif t - self.prog[2] > 4.0:
            if math.hypot(x - self.prog[0], y - self.prog[1]) < 0.15:
                self.get_logger().warn('Macet (kena bola?) -> mundur sebentar')
                self.back_until = t + 1.5
            self.prog = (x, y, t)

    def follow(self, step, x, y, yaw, t, vmax, tol, stop):
        path = self.paths[self.i]
        v, wz, self.pidx, carrot, dg = core.follow_cmd(path, self.pidx, x, y, yaw, vmax, slow_end=stop)
        self.pub_carrot(carrot)
        if dg < tol:
            return True
        self.stuck_check(x, y, t)
        self.send(v, wz)
        return False

    def do_goto(self, step, x, y, yaw, t):
        if self.follow(step, x, y, yaw, t, step['v'], step['tol'], step['stop']):
            self.next_step()

    def do_capture(self, step, x, y, yaw, t):
        color = step['color']
        if self.cap is None:
            self.cap = dict(phase='goto', t0=t, ok=0)
        c = self.cap
        if c['phase'] == 'goto':
            if self.follow(step, x, y, yaw, t, step['v'], step['tol'], True):
                c.update(phase='turn', t0=t)
        elif c['phase'] == 'turn':        # putar menghadap kotak (pakai posisi)
            lx, ly = step['look']
            err = core.wrap(math.atan2(ly - y, lx - x) - yaw)
            self.send(0.0, core.clip(2.0 * err, -1.0, 1.0))
            if abs(err) < 0.06 or t - c['t0'] > 8.0:
                c.update(phase='center', t0=t, ok=0)
        elif c['phase'] == 'center':      # pusatkan kotak di tengah gambar (pakai kamera)
            blobs = [b for b in self.dets.get(color, []) if b['area'] >= 250]
            fresh = (t - self.frame_t) < 0.5 and self.frame is not None
            if blobs and fresh:
                half_w = self.frame.shape[1] / 2.0
                err_px = blobs[0]['cx'] - half_w
                self.send(0.0, -1.2 * err_px / half_w)
                c['ok'] = c['ok'] + 1 if abs(err_px) < 8 else 0
            else:
                self.send(0.0, 0.0)
            if c['ok'] >= 6 or t - c['t0'] > 10.0:
                c.update(phase='hold', t0=t)
        elif c['phase'] == 'hold':
            self.send(0.0, 0.0)
            if t - c['t0'] > 1.0:
                self.take_photo(color)
                self.next_step()

    def take_photo(self, color):
        if self.frame is None:
            self.captures[color] = dict(sent=False, shape_ok=False, color_ok=False)
            return
        frame = self.frame.copy()
        blobs = vision.find_blobs(frame, color, 250)
        stamp = self.get_clock().now().to_msg()
        if blobs:
            b = blobs[0]
            out = vision.crop_square(frame, b)
            res = dict(sent=True, color_ok=True, shape_ok=bool(vision.is_square(b)),
                       area=b['area'], aspect=round(b['w'] / b['h'], 2), fill=round(b['fill'], 2))
        else:
            out = cv2.resize(frame, (256, 256))
            res = dict(sent=True, color_ok=False, shape_ok=False)
        self.captures[color] = res
        self.img_pub[color].publish(to_image_msg(out, stamp))
        name = 'surface_green' if color == 'green' else 'underwater_blue'
        cv2.imwrite(os.path.join(self.save_dir, f'{name}_crop.png'), cv2.cvtColor(out, cv2.COLOR_RGB2BGR))
        cv2.imwrite(os.path.join(self.save_dir, f'{name}_full.png'),
                    cv2.cvtColor(vision.annotate(frame, {color: blobs[:1]}), cv2.COLOR_RGB2BGR))
        self.get_logger().info(f'Foto kotak {color}: {res}  (disimpan di {self.save_dir})')

    def do_dock(self, step, x, y, yaw, t):
        if self.dock is None:
            self.dock = dict(phase='align', t0=t, ref=(x, t))
        d = self.dock
        ty = step['y']
        if d['phase'] == 'align':
            err = core.wrap(0.0 - yaw)
            self.send(0.0, core.clip(2.0 * err, -1.0, 1.0))
            if abs(err) < 0.05 or t - d['t0'] > 8.0:
                d.update(phase='creep', t0=t, ref=(x, t))
        else:
            want = core.clip(1.2 * (ty - y), -0.3, 0.3)
            self.send(0.35, 2.0 * core.wrap(want - yaw))
            if t - d['ref'][1] > 1.0:                      # macet = sudah menempel bola
                if abs(x - d['ref'][0]) < 0.01 and x > L.DOCK_STOP_X - 1.0:
                    self.docked = True
                d['ref'] = (x, t)
            if x >= L.DOCK_STOP_X - 0.03:
                self.docked = True
            if self.docked:
                self.get_logger().info('Docking: menyentuh bola biru.')
                self.next_step()


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
