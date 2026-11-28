#!/usr/bin/env python3
"""ligne.py dist_m vitesse_ticks_s [nb_segments] : ligne droite en stop-and-go.
Le robot parcourt dist_m en nb_segments (4 par defaut) a vitesse_ticks_s, s'arrete
entre chaque segment pour un scan statique, et chaine les ICP entre arrets.
Sortie (JSON sur stdout) : distance et cap aux compteurs, au lidar (ICP) et au
gyro. Garde : couloir +-0,22 m, arret a 0,6 m d'un obstacle."""
import sys, time, math, json, glob, threading
import numpy as np, serial, rclpy
from sensor_msgs.msg import LaserScan

LX = -0.0998  # laser dans base_footprint (yaw pi)
rclpy.init(); node = rclpy.create_node('mesure'); latest = []
node.create_subscription(LaserScan, '/scan', lambda m: latest.append(m), rclpy.qos.qos_profile_sensor_data)
stop = False
def spin():
    while not stop: rclpy.spin_once(node, timeout_sec=0.1)
threading.Thread(target=spin, daemon=True).start()

def grab(n=5):
    k = len(latest)
    t0 = time.time()
    while len(latest) < k + n and time.time() - t0 < 10: time.sleep(0.05)
    ms = latest[k:k + n]
    # mediane par rayon sur n scans (meme nombre de rayons grace a angle_compensate)
    R = np.array([m.ranges for m in ms], dtype=float)
    R[~np.isfinite(R)] = np.nan
    R[(R < 0.15) | (R > 8)] = np.nan
    r = np.nanmedian(R, axis=0)
    m = ms[0]
    a = m.angle_min + np.arange(len(r)) * m.angle_increment + math.pi
    ok = np.isfinite(r)
    x = LX + r[ok] * np.cos(a[ok]); y = r[ok] * np.sin(a[ok])
    return np.stack([x, y], 1)

def icp(A, B, th0=0.0, it=60, t0=None):
    """Trouve T (rot th, trans t) tel que T(B) ~ A. B = scan apres, A = scan avant.
    Retourne la pose du robot apres dans le repere avant."""
    th = th0; t = np.zeros(2) if t0 is None else np.array(t0, float)
    for k in range(it):
        c, s = math.cos(th), math.sin(th)
        Bt = B @ np.array([[c, s], [-s, c]]) + t
        d = ((Bt[:, None, :] - A[None, :, :]) ** 2).sum(2)
        j = d.argmin(1); dm = np.sqrt(d[np.arange(len(B)), j])
        lim = max(0.05, np.percentile(dm, 70)) if k > 10 else 0.5
        w = dm < lim
        P = Bt[w]; Q = A[j[w]]
        pm, qm = P.mean(0), Q.mean(0)
        H = (P - pm).T @ (Q - qm)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c2, s2 = math.cos(dth), math.sin(dth)
        Rm = np.array([[c2, -s2], [s2, c2]])
        th += dth; t = Rm @ t + qm - Rm @ pm
    return th, t, float(np.median(dm[w])), int(w.sum())

CL = {'av': 99.0, 'ar': 99.0, 't': 0.0}
def _g(m):
    av = ar = 99.0
    for i, r in enumerate(m.ranges):
        if not (math.isfinite(r) and 0.15 < r < 12): continue
        a = m.angle_min + i * m.angle_increment + math.pi
        x = LX + r * math.cos(a); y = r * math.sin(a)
        if abs(y) < 0.22:
            if x > 0: av = min(av, x)
            else: ar = min(ar, -x)
    CL.update(av=av, ar=ar, t=time.time())
node.create_subscription(LaserScan, '/scan', _g, rclpy.qos.qos_profile_sensor_data)
DIST, V = float(sys.argv[1]), int(sys.argv[2]); NSEG = int(sys.argv[3]) if len(sys.argv) > 3 else 4; RAMP = 0.7
M = 9.556e-5; sg = 1 if DIST > 0 else -1
port = glob.glob('/dev/serial/by-id/*diffdrive*')[0]
s = serial.Serial(port, 115200, timeout=0)
buf = b""; rows = []
def rd():
    global buf
    buf += s.read(4096); *ls, buf = buf.split(b"\n")
    for b in ls:
        p = b.decode(errors='replace').split()
        if len(p) == 16 and p[0] == 'S': rows.append([int(v) for v in p[1:15]])
def arret(d):
    te = time.time() + d
    while time.time() < te: s.write(b"s\n"); time.sleep(0.05); rd()
arret(0.4); SC = [(grab(), rows[-1][1], rows[-1][2])]; garde = None
for k in range(NSEG):
    c0 = rows[-1]; t0 = time.time(); last = 0; L_ = abs(DIST) / NSEG
    while time.time() - t0 < 30:
        rd(); c = rows[-1]
        rest_ = L_ - sg * ((c[1] - c0[1]) + (c[2] - c0[2])) / 2 * M
        if rest_ <= 0.003: break
        if time.time() - CL['t'] > 0.5: garde = "lidar muet"; break
        if (sg > 0 and CL['av'] < 0.6) or (sg < 0 and CL['ar'] < 0.6): garde = "obstacle %.2f m" % (CL['av'] if sg > 0 else CL['ar']); break
        kk = min(1.0, (time.time() - t0) / RAMP)
        vd = math.sqrt(max(0.0, 2 * (V / RAMP) * rest_ / M))
        v = int(sg * max(150, min(V * kk, vd)))
        if time.time() - last > 0.02: s.write(f"v {v} {v}\n".encode()); last = time.time()
        time.sleep(0.004)
    arret(1.0); time.sleep(0.3); SC.append((grab(), rows[-1][1], rows[-1][2]))
    if garde: break
R = np.array(rows)
t_ms = R[:, 0]; gz = R[:, 7] / 16.0; dt = np.diff(t_ms) / 1000.0
gyro = -float(np.sum(0.5 * (gz[1:] + gz[:-1]) * dt)) / 1.03
X = np.zeros(3); segs = []
for (A_, l0, r0), (B_, l1, r1) in zip(SC[:-1], SC[1:]):
    dl, dr = (l1 - l0) * M, (r1 - r0) * M
    T0 = [(dl + dr) / 2, 0.0]; th0 = (dr - dl) / 0.3143
    best = None
    for sd in (th0, th0 + 0.01, th0 - 0.01):
        r_ = icp(A_, B_, sd, it=40, t0=T0)
        if best is None or r_[2] < best[2]: best = r_
    th, t, res, n = icp(A_, B_, best[0], it=60, t0=[best[1][0], best[1][1]])
    c_, s_ = math.cos(X[2]), math.sin(X[2])
    X = X + np.array([c_ * t[0] - s_ * t[1], s_ * t[0] + c_ * t[1], th])
    segs.append(dict(odo=round((dl + dr) / 2, 4), odo_deg=round(math.degrees(th0), 3), dx=round(float(t[0]), 4), dy=round(1000 * float(t[1]), 1), deg=round(math.degrees(th), 3), res=round(1000 * res, 1), n=n))
dL = SC[-1][1] - SC[0][1]; dR = SC[-1][2] - SC[0][2]
out = dict(garde=garde, dist=DIST, v=V, odo_m=round((dL + dR) / 2 * M, 4), odo_deg=round(math.degrees((dR - dL) * M / 0.3143), 3),
           lidar_x=round(float(X[0]), 4), lidar_y_mm=round(1000 * float(X[1]), 1), lidar_deg=round(math.degrees(X[2]), 3), gyro_deg=round(gyro, 3), segs=segs)
print(json.dumps(out))
stop = True
