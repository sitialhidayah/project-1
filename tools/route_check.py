"""Tes offline (tanpa ROS/Gazebo): planner A* + pure pursuit pada robot kinematik.
Cek jarak badan robot (sasis+roda) ke semua bola/kotak dan urutan 10 gerbang."""
import math, os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from asv_sim import layout as L, core
from asv_sim.planner import Planner

pl = Planner()

def run(order):
    steps = L.build_route(order)
    t0 = time.time()
    paths = pl.plan_route(L.START[:2], steps)
    plan_s = time.time() - t0
    x, y, yaw = L.START
    t, dt = 0.0, 0.05
    trail = [(x, y)]
    min_clear = {}
    obstacles = [(n, 'c', p, L.BUOY_R) for n, _, p in L.all_buoys()]
    obstacles += [(f'kotak_{k}', 's', b['c'], L.BOX_SIZE / 2) for k, b in L.BOXES.items()]

    def clearance():
        pts = core.hull_points(x, y, yaw)
        for n, kind, c, r in obstacles:
            d = core.dist_circle(pts, c, r) if kind == 'c' else core.dist_square(pts, c, r)
            min_clear[n] = min(d, min_clear.get(n, 9e9))

    def move(v, w):
        nonlocal x, y, yaw, t
        yaw += w * dt; x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt; t += dt
        trail.append((x, y)); clearance()

    for i, st in enumerate(steps):
        if st['type'] == 'dock':
            while x < L.DOCK_STOP_X - 0.03 and t < 900:
                want = core.clip(1.2 * (st['y'] - y), -0.3, 0.3)
                move(0.35, 2.0 * core.wrap(want - yaw))
            continue
        path, idx = paths[i], 0
        tol = st.get('tol', 0.25)
        while t < 900:
            v, w, idx, _, dg = core.follow_cmd(path, idx, x, y, yaw, st.get('v', 0.8), slow_end=st.get('stop', False))
            if dg < tol:
                break
            move(v, w)
        if st['type'] == 'capture':
            t += 6.0
            yaw = math.atan2(st['look'][1] - y, st['look'][0] - x); clearance()

    crossed, nxt = [], 0
    for a, b in zip(trail, trail[1:]):
        if nxt < len(L.GATES):
            gr, rd = L.gate_buoys(L.GATES[nxt])
            if core.seg_intersect(a, b, gr, rd):
                crossed.append(L.GATES[nxt]['id']); nxt += 1
    L_path = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(trail, trail[1:]))
    return plan_s, t, L_path, crossed, min_clear

for order in [('blue', 'green'), ('green', 'blue')]:
    plan_s, t, Lp, crossed, mc = run(order)
    worst = sorted(mc.items(), key=lambda kv: kv[1])[:4]
    print(f"urutan foto {order}: planning {plan_s:.1f} s | waktu misi ~{t:.0f} s | jarak tempuh {Lp:.0f} m | gerbang {len(crossed)}/10")
    print("  jarak badan-ke-objek terdekat:", ', '.join(f'{n}={d:.2f} m' for n, d in worst))
    print("  TABRAKAN!" if worst[0][1] < 0.03 else "  aman (tidak ada kontak)")
