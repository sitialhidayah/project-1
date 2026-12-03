"""Marker statis untuk RViz: batas lapangan, bola, kotak, dermaga, garis gerbang, label koordinat."""
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from . import layout as L

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)


class Viz(Node):
    def __init__(self):
        super().__init__('asv_viz')
        self.pub = self.create_publisher(MarkerArray, '/asv/field_markers', LATCH)
        self.n = 0
        self.pub.publish(self.build())
        self.get_logger().info('Marker lapangan dipublikasikan di /asv/field_markers')

    def mk(self, ns, typ, rgb, a=1.0, sx=0.1, sy=0.1, sz=0.1):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, m.type, m.action = ns, self.n, typ, Marker.ADD
        self.n += 1
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], a
        return m

    @staticmethod
    def pt(x, y, z=0.0):
        return Point(x=float(x), y=float(y), z=float(z))

    def text(self, s, x, y, size=0.9, rgb=(1, 1, 1)):
        m = self.mk('label', Marker.TEXT_VIEW_FACING, rgb, sz=size)
        m.text = s
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.3
        return m

    def build(self):
        arr = MarkerArray()
        e = L.FIELD / 2
        b = self.mk('batas', Marker.LINE_STRIP, (1, 1, 1), sx=0.12)
        b.points = [self.pt(-e, -e), self.pt(e, -e), self.pt(e, e), self.pt(-e, e), self.pt(-e, -e)]
        arr.markers.append(b)
        for color in ('red', 'green'):
            s = self.mk('bola_' + color, Marker.SPHERE_LIST, L.COLORS[color],
                        sx=2 * L.BUOY_R, sy=2 * L.BUOY_R, sz=2 * L.BUOY_R)
            s.points = [self.pt(p[0], p[1], L.BUOY_R) for _, c, p in L.all_buoys() if c == color]
            arr.markers.append(s)
        s = self.mk('bola_dock', Marker.SPHERE_LIST, L.COLORS['blue'],
                    sx=2 * L.BALL_R, sy=2 * L.BALL_R, sz=2 * L.BALL_R)
        s.points = [self.pt(x, y, L.BALL_R) for x, y in L.DOCK_BALLS]
        arr.markers.append(s)
        for color, bx in L.BOXES.items():
            c = self.mk('kotak_' + color, Marker.CUBE, L.COLORS[color], sx=L.BOX_SIZE, sy=L.BOX_SIZE, sz=L.BOX_SIZE)
            c.pose.position.x, c.pose.position.y, c.pose.position.z = bx['c'][0], bx['c'][1], L.BOX_Z
            arr.markers.append(c)
            arr.markers.append(self.text(f'kotak {color}', bx['c'][0], bx['c'][1] + 0.9, 0.5))
        d = self.mk('dermaga', Marker.CUBE, (0.55, 0.4, 0.25), sx=L.DOCK_SIZE[0], sy=L.DOCK_SIZE[1], sz=0.4)
        d.pose.position.x, d.pose.position.y, d.pose.position.z = L.DOCK_CENTER[0], L.DOCK_CENTER[1], 0.2
        arr.markers.append(d)
        arr.markers.append(self.text('dermaga', L.DOCK_CENTER[0] + 0.3, L.DOCK_CENTER[1] - 1.4, 0.5))
        gl = self.mk('gerbang', Marker.LINE_LIST, (1.0, 0.9, 0.2), a=0.8, sx=0.04)
        for g in L.GATES:
            gr, rd = L.gate_buoys(g)
            gl.points += [self.pt(*gr, 0.05), self.pt(*rd, 0.05)]
            arr.markers.append(self.text(f"G{g['id']}", g['c'][0] + 1.1 * g['g'][0] * 1.0 + 0.0,
                                         g['c'][1] + 1.1 * g['g'][1] + 0.0, 0.5, (1.0, 0.9, 0.2)))
        arr.markers.append(gl)
        for k in range(-3, 4):                       # label koordinat tiap 5 m
            v = 5 * k
            arr.markers.append(self.text(str(v), v, -e - 1.0, 0.8, (0.8, 0.8, 0.8)))
            arr.markers.append(self.text(str(v), -e - 1.3, v, 0.8, (0.8, 0.8, 0.8)))
        arr.markers.append(self.text('x (m)', 0.0, -e - 2.4, 0.9, (0.6, 0.9, 1.0)))
        arr.markers.append(self.text('y (m)', -e - 3.2, 0.0, 0.9, (0.6, 0.9, 1.0)))
        return arr


def main():
    rclpy.init()
    node = Viz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
