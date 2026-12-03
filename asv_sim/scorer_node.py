"""Juri virtual: hitung penalti sentuhan, gerbang terlewati, docking, dan skor.

Rumus skor mengikuti Panduan KKI 2026 (ASV):
  NM = 20 -> Total = 100 * ((2*NM - P) / NT) + IM + DC
  NM < 20 -> Total = 10 * ((2*NM - P) / 900)
P = 5 poin per pelanggaran, NT = waktu misi (detik).
NM parsial di sini hanya PERKIRAAN (porsi milestone: gerbang, foto, docking).
"""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from . import core, layout as L
from .mission_node import yaw_from_quat

TOUCH = 0.03   # m, batas dianggap menyentuh


class Scorer(Node):
    def __init__(self):
        super().__init__('asv_scorer')
        self.circles = [(n, p, L.BUOY_R) for n, _, p in L.all_buoys()]
        self.squares = [(f'kotak_{k}', b['c'], L.BOX_SIZE / 2) for k, b in L.BOXES.items()]
        self.touching = set()
        self.penalties = []
        self.next_gate = 0
        self.prev = None
        self.dock_count = None
        self.status = {}
        self.reported = False
        self.create_subscription(TFMessage, '/asv/pose', self.on_pose, 10)
        self.create_subscription(String, '/asv/status', self.on_status, 10)
        self.pub = self.create_publisher(String, '/asv/score', 10)

    def on_pose(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id == L.MODEL:
                p = tr.transform.translation
                self.update(p.x, p.y, yaw_from_quat(tr.transform.rotation))

    def update(self, x, y, yaw):
        if self.status.get('state') != 'RUN' or self.reported:
            self.prev = (x, y)
            return
        pts = core.hull_points(x, y, yaw)
        # sentuhan bola / kotak
        objs = [(n, core.dist_circle(pts, c, r)) for n, c, r in self.circles]
        objs += [(n, core.dist_square(pts, c, h)) for n, c, h in self.squares]
        for n, d in objs:
            if d <= TOUCH and n not in self.touching:
                self.touching.add(n)
                self.penalties.append(n)
                self.get_logger().warn(f'PENALTI -5: menyentuh {n} (total {len(self.penalties)})')
                if len(self.penalties) > 5:
                    self.get_logger().error('Pelanggaran > 5 kali: run harus diulang dari start!')
            elif d > 0.3 and n in self.touching:
                self.touching.discard(n)
        # gerbang berurutan
        if self.prev and self.next_gate < len(L.GATES):
            gr, rd = L.gate_buoys(L.GATES[self.next_gate])
            if core.seg_intersect(self.prev, (x, y), gr, rd):
                self.get_logger().info(f'Gerbang {L.GATES[self.next_gate]["id"]} lewat')
                self.next_gate += 1
        self.prev = (x, y)
        # docking: hitung bola biru yang tersentuh saat kontak pertama
        if self.dock_count is None:
            n = sum(1 for b in L.DOCK_BALLS if core.dist_circle(pts, b, L.BALL_R) <= TOUCH)
            if n:
                self.dock_count = n
                self.get_logger().info(f'Docking: kontak pertama, {n} bola biru tersentuh')

    def on_status(self, msg):
        self.status = json.loads(msg.data)
        if self.status.get('state') in ('FINISHED', 'FAILED') and not self.reported:
            self.reported = True
            self.report()

    @staticmethod
    def im_score(c):
        if not c or not c.get('sent'):
            return 0
        if c.get('shape_ok') and c.get('color_ok'):
            return 5
        return 3 if (c.get('shape_ok') or c.get('color_ok')) else 1

    def report(self):
        st = self.status
        caps = st.get('captures', {})
        imh, imb = self.im_score(caps.get('green')), self.im_score(caps.get('blue'))
        nav_ok = self.next_gate == len(L.GATES)
        img_ok = imh >= 3 and imb >= 3
        dock_ok = bool(self.dock_count)
        NT = max(1.0, (st.get('t_end') or 0) - (st.get('t_start') or 0))
        P = 5 * len(self.penalties)
        DC = 5 * (self.dock_count or 0)
        IM = imh + imb
        done = sum([nav_ok, img_ok, dock_ok])
        NM = 20 if done == 3 else round(20 * done / 3)
        if NM == 20:
            total = 100 * ((2 * NM - P) / NT) + IM + DC
        else:
            total = 10 * ((2 * NM - P) / 900)
        txt = (f"\n===== HASIL ASV (simulasi) =====\n"
               f"Status      : {st.get('state')}\n"
               f"Gerbang     : {self.next_gate}/10 {'OK' if nav_ok else 'TIDAK LENGKAP'}\n"
               f"Foto hijau  : IM={imh}  {caps.get('green')}\n"
               f"Foto biru   : IM={imb}  {caps.get('blue')}\n"
               f"Docking     : {self.dock_count or 0} bola biru -> DC={DC}\n"
               f"Penalti     : {len(self.penalties)}x -> P={P} {self.penalties}\n"
               f"Waktu NT    : {NT:.1f} s\n"
               f"NM (perkiraan): {NM}\n"
               f"TOTAL       : {total:.2f}\n"
               f"================================")
        self.get_logger().info(txt)
        self.pub.publish(String(data=txt))


def main():
    rclpy.init()
    node = Scorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
