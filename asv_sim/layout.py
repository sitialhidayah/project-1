"""Layout lapangan ASV (Gambar 1, Panduan KKI 2026) - SATU lapangan 30 x 30 m.

Frame `map`: origin di TENGAH lapangan, x ke timur, y ke utara, satuan meter
(x, y dalam -15..+15). Semua posisi diukur dari gambar panduan (skala lebar
lapangan = 30 m), jadi nilainya PERKIRAAN. Kalau Petunjuk Teknis keluar dengan
koordinat resmi, ubah angka di file ini saja, lalu jalankan generate_world.
"""
import math

FIELD = 30.0
_H = FIELD / 2.0


def P(x, y):
    """Koordinat gambar (origin pojok kiri-bawah) -> frame map (origin tengah)."""
    return (round(x - _H, 3), round(y - _H, 3))


MODEL = 'rover'

# ---- dimensi benda (m) ----
BUOY_R = 0.15          # bola merah/hijau
BALL_R = 0.15          # bola biru docking
BOX_SIZE = 0.70        # kotak hijau/biru (kubus)
BOX_Z = BOX_SIZE / 2

# ---- robot beroda diferensial ----
CHASSIS_L, CHASSIS_W, CHASSIS_H = 0.60, 0.40, 0.10   # panjang >= 60 cm, lebar >= 20 cm
WHEEL_R, WHEEL_W, WHEEL_Y = 0.10, 0.06, 0.24         # jari-jari, tebal, offset samping
WHEEL_SEP = 2 * WHEEL_Y
CIRC_R = 0.36          # radius lingkaran pembungkus (untuk inflasi peta)

START = P(25.6, 4.2) + (math.pi / 2,)   # (x, y, yaw) di atas dermaga, menghadap utara

# Warna Pylox (perkiraan RGB): merah PB115, hijau PB110, biru PB107
COLORS = {
    'red': (0.85, 0.08, 0.08),
    'green': (0.05, 0.70, 0.15),
    'blue': (0.05, 0.25, 0.95),
}


def _gate(i, x, y, g, d):
    # c = tengah gerbang, g = arah ke bola HIJAU, d = arah jalan robot
    return dict(id=i, c=P(x, y), g=g, d=d)


GATES = [
    _gate(1, 25.3, 9.8, (1, 0), (0, 1)),      # sisi kanan, naik
    _gate(2, 24.3, 13.0, (1, 0), (0, 1)),
    _gate(3, 25.6, 15.9, (1, 0), (0, 1)),
    _gate(4, 18.3, 23.1, (0, 1), (-1, 0)),    # sisi atas, ke kiri
    _gate(5, 16.5, 23.1, (0, 1), (-1, 0)),
    _gate(6, 14.7, 23.1, (0, 1), (-1, 0)),
    _gate(7, 12.8, 23.1, (0, 1), (-1, 0)),
    _gate(8, 4.6, 18.3, (-1, 0), (0, -1)),    # sisi kiri, turun
    _gate(9, 3.2, 15.1, (-1, 0), (0, -1)),
    _gate(10, 2.9, 12.0, (-1, 0), (0, -1)),
]
GATE_WIDTH = 2.0

DOCK_CENTER = P(25.6, 2.3)
DOCK_SIZE = (1.6, 2.0)
DOCK_BALLS = [P(24.65, 2.0), P(24.65, 2.3), P(24.65, 2.6)]    # jarak 30 cm
# x pusat robot saat moncongnya tepat menyentuh bola docking
DOCK_STOP_X = DOCK_BALLS[0][0] - BALL_R - CHASSIS_L / 2

# c = pusat kotak, stand = titik berhenti robot untuk memotret
BOXES = {
    'blue': dict(c=P(5.3, 6.3), stand=P(2.3, 6.3)),
    'green': dict(c=P(8.0, 3.3), stand=P(4.8, 3.4)),
}


def gate_buoys(g):
    """(posisi bola hijau, posisi bola merah) sebuah gerbang."""
    cx, cy = g['c']
    gx, gy = g['g']
    h = GATE_WIDTH / 2
    return (cx + gx * h, cy + gy * h), (cx - gx * h, cy - gy * h)


def all_buoys():
    """[(nama, warna, (x, y))] untuk 20 bola apung."""
    out = []
    for g in GATES:
        gr, rd = gate_buoys(g)
        out.append((f"buoy_g{g['id']}_green", 'green', gr))
        out.append((f"buoy_g{g['id']}_red", 'red', rd))
    return out


def obstacle_shapes():
    """(lingkaran [(x,y,r)], persegi panjang [(cx,cy,hx,hy)]) untuk peta planner."""
    circles = [(p[0], p[1], BUOY_R) for _, _, p in all_buoys()]
    circles += [(b[0], b[1], BALL_R) for b in DOCK_BALLS]
    rects = [(b['c'][0], b['c'][1], BOX_SIZE / 2, BOX_SIZE / 2) for b in BOXES.values()]
    rects.append((DOCK_CENTER[0], DOCK_CENTER[1], DOCK_SIZE[0] / 2, DOCK_SIZE[1] / 2))
    return circles, rects


def build_route(order=('blue', 'green')):
    """Titik-titik WAJIB misi (bukan jalurnya). Jalur antar titik dibuat planner A*.

    order = urutan foto kotak (gambar: biru dulu, baru hijau).
    """
    s = []

    def goto(p, tol=0.35, v=0.8, label='', stop=False):
        s.append(dict(type='goto', xy=tuple(p), tol=tol, v=v, label=label, stop=stop))

    for g in GATES:       # titik sebelum gerbang (0.9 m) supaya masuk tegak lurus, lalu tengah gerbang
        cx, cy = g['c']
        dx, dy = g['d']
        goto((cx - 0.9 * dx, cy - 0.9 * dy), tol=0.4, label=f"menuju gerbang {g['id']}")
        goto((cx, cy), tol=0.3, label=f"gerbang {g['id']}")

    for c in order:
        b = BOXES[c]
        s.append(dict(type='capture', color=c, stand=b['stand'], look=b['c'],
                      label=f'foto kotak {c}', v=0.6, tol=0.25, stop=True))
    goto(P(8.5, 4.9), label='lewat antara kotak')
    goto(P(21.5, 2.3), tol=0.25, v=0.6, label='titik sejajar dermaga', stop=True)
    s.append(dict(type='dock', y=DOCK_CENTER[1], label='docking'))
    return s
