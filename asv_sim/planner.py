"""Path planning global: peta okupansi + inflasi -> A* -> shortcut -> Chaikin -> resample.

Peta 30x30 m (resolusi 10 cm). Bola, kotak, dermaga, dan tepi lapangan jadi rintangan;
rintangan digemukkan sebesar radius robot + margin (peta biaya). Biaya sel naik saat dekat
rintangan, jadi jalur cenderung lewat TENGAH gerbang. Titik wajib misi (tengah gerbang,
titik foto, titik docking) selalu dilewati karena A* dijalankan antar titik wajib.
"""
import heapq
import math

import cv2
import numpy as np

from . import layout as L

_NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


class Planner:
    def __init__(self, res=0.1, margin=0.14, weight=1.4):
        self.res = res
        self.ext = L.FIELD / 2.0
        self.n = int(round(L.FIELD / res))
        self.inflate = L.CIRC_R + margin
        self.weight = weight
        circles, rects = L.obstacle_shapes()
        obs = np.zeros((self.n, self.n), np.uint8)
        for x, y, r in circles:
            cv2.circle(obs, self.px(x, y), max(1, int(math.ceil(r / res))), 255, -1)
        for cx, cy, hx, hy in rects:
            cv2.rectangle(obs, self.px(cx - hx, cy - hy), self.px(cx + hx, cy + hy), 255, -1)
        free = cv2.bitwise_not(obs)
        free[0, :] = 0
        free[-1, :] = 0
        free[:, 0] = 0
        free[:, -1] = 0                     # tepi lapangan = rintangan
        self.dist = cv2.distanceTransform(free, cv2.DIST_L2, 5).astype(np.float32) * res
        self.blocked_np = self.dist < self.inflate
        self.cost_np = (1.0 + 8.0 * np.clip(1.4 - self.dist, 0.0, None) ** 2).astype(np.float32)
        self.blocked = self.blocked_np.tolist()
        self.cost = self.cost_np.tolist()

    # ---- koordinat ----
    def px(self, x, y):
        return (int((x + self.ext) / self.res), int((y + self.ext) / self.res))

    def xy(self, i, j):
        return ((i + 0.5) * self.res - self.ext, (j + 0.5) * self.res - self.ext)

    def _snap(self, c):
        i, j = min(max(c[0], 0), self.n - 1), min(max(c[1], 0), self.n - 1)
        if not self.blocked[j][i]:
            return (i, j)
        for r in range(1, 40):                       # cari sel bebas terdekat
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    ii, jj = i + di, j + dj
                    if 0 <= ii < self.n and 0 <= jj < self.n and not self.blocked[jj][ii]:
                        return (ii, jj)
        return (i, j)

    # ---- A* ----
    def astar(self, start, goal):
        s, g = self._snap(self.px(*start)), self._snap(self.px(*goal))
        n, res, blocked, cost = self.n, self.res, self.blocked, self.cost
        openh, gs, parent, closed = [(0.0, s)], {s: 0.0}, {s: None}, set()
        found = False
        while openh:
            _, c = heapq.heappop(openh)
            if c in closed:
                continue
            if c == g:
                found = True
                break
            closed.add(c)
            ci, cj = c
            for di, dj, sl in _NB:
                ni, nj = ci + di, cj + dj
                if not (0 <= ni < n and 0 <= nj < n) or blocked[nj][ni]:
                    continue
                if di and dj and (blocked[cj][ni] or blocked[nj][ci]):
                    continue
                nc = (ni, nj)
                if nc in closed:
                    continue
                ng = gs[c] + sl * res * 0.5 * (cost[cj][ci] + cost[nj][ni])
                if ng < gs.get(nc, 1e18):
                    gs[nc] = ng
                    parent[nc] = c
                    h = math.hypot(g[0] - ni, g[1] - nj) * res
                    heapq.heappush(openh, (ng + self.weight * h, nc))
        if not found:
            return None
        cells, c = [], g
        while c is not None:
            cells.append(c)
            c = parent[c]
        cells.reverse()
        pts = [self.xy(*c) for c in cells]
        pts[0], pts[-1] = tuple(start), tuple(goal)
        return pts

    # ---- penghalusan ----
    def los(self, p, q):
        k = int(math.hypot(q[0] - p[0], q[1] - p[1]) / (self.res * 0.5)) + 1
        for t in range(k + 1):
            i, j = self.px(p[0] + (q[0] - p[0]) * t / k, p[1] + (q[1] - p[1]) * t / k)
            if self.blocked[min(max(j, 0), self.n - 1)][min(max(i, 0), self.n - 1)]:
                return False
        return True

    def shortcut(self, pts):
        out, a = [pts[0]], 0
        while a < len(pts) - 1:
            b = len(pts) - 1
            while b > a + 1 and not self.los(pts[a], pts[b]):
                b -= 1
            out.append(pts[b])
            a = b
        return out

    @staticmethod
    def chaikin(pts, it=2):
        for _ in range(it):
            if len(pts) < 3:
                break
            new = [pts[0]]
            for a, b in zip(pts, pts[1:]):
                new.append((0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]))
                new.append((0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1]))
            new.append(pts[-1])
            pts = new
        return pts

    @staticmethod
    def resample(pts, step=0.15):
        out = [pts[0]]
        carry = 0.0
        for a, b in zip(pts, pts[1:]):
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            d = step - carry
            while d <= seg:
                out.append((a[0] + (b[0] - a[0]) * d / seg, a[1] + (b[1] - a[1]) * d / seg))
                d += step
            carry = seg - (d - step)
        if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 1e-6:
            out.append(pts[-1])
        return out

    def plan_leg(self, a, b):
        raw = self.astar(a, b)
        if raw is None:
            return self.resample([tuple(a), tuple(b)])      # darurat: garis lurus
        sc = self.shortcut(raw)
        sm = self.chaikin(sc, 2)
        if not all(self.los(p, q) for p, q in zip(sm, sm[1:])):
            sm = sc                                          # haluskan terlalu mepet -> pakai versi shortcut
        return self.resample(sm)

    def plan_route(self, start_xy, steps):
        """-> {indeks_langkah: [(x, y), ...]} untuk langkah goto/capture."""
        paths, cur = {}, tuple(start_xy)
        for i, st in enumerate(steps):
            if st['type'] == 'goto':
                tgt = st['xy']
            elif st['type'] == 'capture':
                tgt = st['stand']
            else:
                continue
            paths[i] = self.plan_leg(cur, tgt)
            cur = tuple(tgt)
        return paths

    def costmap_int8(self):
        """Untuk nav_msgs/OccupancyGrid: 100 = terblokir, 0..99 = biaya."""
        data = np.clip((self.cost_np - 1.0) * 12.0, 0, 99).astype(np.int8)
        data[self.blocked_np] = 100
        return data.ravel()
