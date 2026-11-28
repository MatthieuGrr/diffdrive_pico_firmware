#!/usr/bin/env python3
"""umb.py [n_par_sens] [cote_m] : UMBmark recale au lidar.
Le carre est centre sur la position de depart du robot, cotes paralleles a son cap.
Les deplacements suivent l'odometrie calibree (mL, mR, L). A chaque arret (apres
chaque cote et chaque rotation) : scan statique + compteurs. Tout est sauve dans
/tmp/umb.json pour l'ajustement hors ligne. Gardes lidar actives partout."""
import sys, time, math, json, glob, threading, os
import numpy as np, serial, rclpy
from sensor_msgs.msg import LaserScan

NRUN = int(sys.argv[1]) if len(sys.argv) > 1 else 4
S = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
mL, mR, LB = 9.543e-5, 9.569e-5, 0.3143
LX = -0.095
G_AV, G_AR, G_ROT = 0.35, 0.40, 0.32

rclpy.init(); node = rclpy.create_node('umb'); latest = []
CL = {'av': 99.0, 'ar': 99.0, 'rmin': 99.0, 't': 0.0}
def _cb(m):
    latest.append(m)
    av = ar = rmin = 99.0
    for i, r in enumerate(m.ranges):
        if not (math.isfinite(r) and 0.15 < r < 12): continue
        a = m.angle_min + i * m.angle_increment + math.pi
        x = LX + r * math.cos(a); y = r * math.sin(a)
        rmin = min(rmin, math.hypot(x, y))
        if abs(y) < 0.22:
            if x > 0: av = min(av, x)
            else: ar = min(ar, -x)
    CL.update(av=av, ar=ar, rmin=rmin, t=time.time())
node.create_subscription(LaserScan, '/scan', _cb, rclpy.qos.qos_profile_sensor_data)
threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

def grab(n=5):
    k = len(latest); t0 = time.time()
    while len(latest) < k + n and time.time() - t0 < 10: time.sleep(0.05)
    ms = latest[k:k + n]
    R = np.array([m.ranges for m in ms], dtype=float)
    R[~np.isfinite(R)] = np.nan; R[(R < 0.15) | (R > 8)] = np.nan
    r = np.nanmedian(R, axis=0); m = ms[0]
    a = m.angle_min + np.arange(len(r)) * m.angle_increment + math.pi
    ok = np.isfinite(r)
    return np.stack([LX + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)

def icp(A, B, th0, t0, it=60):
    th = th0; t = np.array(t0, float)
    for k in range(it):
        c, s = math.cos(th), math.sin(th)
        Bt = B @ np.array([[c, s], [-s, c]]) + t
        d = ((Bt[:, None, :] - A[None, :, :]) ** 2).sum(2)
        j = d.argmin(1); dm = np.sqrt(d[np.arange(len(B)), j])
        lim = max(0.05, np.percentile(dm, 70)) if k > 10 else 0.5
        w = dm < lim; P = Bt[w]; Q = A[j[w]]
        pm, qm = P.mean(0), Q.mean(0); H = (P - pm).T @ (Q - qm)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c2, s2 = math.cos(dth), math.sin(dth); Rm = np.array([[c2, -s2], [s2, c2]])
        th += dth; t = Rm @ t + qm - Rm @ pm
    return th, t, float(np.median(dm[w]))

s = serial.Serial(glob.glob('/dev/serial/by-id/*diffdrive*')[0], 115200, timeout=0)
buf = b""; last = None
X = [0.0, 0.0, 0.0]          # pose odometrique
def rd():
    global buf, last
    buf += s.read(8192); *ls, buf = buf.split(b"\n")
    for b in ls:
        p = b.decode(errors='replace').split()
        if len(p) == 16 and p[0] == 'S':
            f = [int(v) for v in p[1:15]]
            if last is not None:
                dl = (f[1] - last[1]) * mL; dr = (f[2] - last[2]) * mR
                ds = (dl + dr) / 2; dth = (dr - dl) / LB
                X[0] += ds * math.cos(X[2] + dth / 2); X[1] += ds * math.sin(X[2] + dth / 2); X[2] += dth
            last = f
def stop(msg):
    for _ in range(10): s.write(b"s\n"); time.sleep(0.03)
    print(msg, flush=True)
    json.dump(LOG, open('/tmp/umb.json', 'w')); os._exit(3)
def arret(d):
    te = time.time() + d
    while time.time() < te: s.write(b"s\n"); time.sleep(0.03); rd()
def wrap(a): return math.atan2(math.sin(a), math.cos(a))
def tourne(cible):
    t0 = time.time(); lt = 0
    while time.time() - t0 < 20:
        rd(); e = wrap(cible - X[2])
        if abs(e) < 0.002: break
        if time.time() - CL['t'] > 0.5: stop("ARRET lidar muet")
        if CL['rmin'] < G_ROT: stop("ARRET rotation, obstacle a %.2f m" % CL['rmin'])
        rem = abs(e) * LB / 2 / 9.556e-5
        w = max(80, min(800, math.sqrt(2 * 1600 * rem), 800 * min(1, (time.time() - t0) / 0.4 + 0.2)))
        w = int(math.copysign(w, e))
        if time.time() - lt > 0.02: s.write(f"v {-w} {w}\n".encode()); lt = time.time()
        time.sleep(0.003)
    arret(0.6)
def avance(dist, cap, V=2000):
    rd(); x0, y0 = X[0], X[1]; t0 = time.time(); lt = 0
    while time.time() - t0 < 30:
        rd(); done = (X[0] - x0) * math.cos(cap) + (X[1] - y0) * math.sin(cap)
        rem = dist - done
        if rem <= 0.002: break
        if time.time() - CL['t'] > 0.5: stop("ARRET lidar muet")
        if CL['av'] < G_AV: stop("ARRET obstacle devant %.2f m" % CL['av'])
        v = max(150, min(V * min(1, (time.time() - t0) / 0.7), math.sqrt(2 * (V / 0.7) * rem / 9.556e-5)))
        k = 2000 * wrap(cap - X[2])
        if time.time() - lt > 0.02: s.write(f"v {int(v - k)} {int(v + k)}\n".encode()); lt = time.time()
        time.sleep(0.003)
    arret(0.6)
def goto(x, y, th):
    rd(); dx, dy = x - X[0], y - X[1]; d = math.hypot(dx, dy)
    if d > 0.02:
        c = math.atan2(dy, dx); tourne(c); avance(d, c, 1200)
    tourne(th)
LOG = {'mL': mL, 'mR': mR, 'L': LB, 'S': S, 'runs': []}
def releve():
    arret(0.5); time.sleep(0.2); A = grab(); rd()
    return dict(cL=last[1], cR=last[2], odo=list(X), scan=A.tolist())

arret(0.5); A_c = grab(); rd(); X[:] = [0.0, 0.0, 0.0]
LOG['centre'] = A_c.tolist()
h = S / 2
for k in range(2 * NRUN):
    sens = 1 if k % 2 == 0 else -1          # +1 = anti-horaire (gauche)
    # recalage lidar sur le scan du centre avant chaque positionnement
    B = grab(); rd()
    best = None
    for sd in (X[2], X[2] + 0.02, X[2] - 0.02):
        r_ = icp(A_c, B, sd, X[:2], 40)
        if best is None or r_[2] < best[2]: best = r_
    th, t, res = icp(A_c, B, best[0], best[1], 60)
    print("run %d sens %+d : recalage odo (%.3f %.3f %.2f) -> lidar (%.3f %.3f %.2f) res %.1f mm" % (
        k, sens, X[0], X[1], math.degrees(X[2]), t[0], t[1], math.degrees(th), 1000 * res), flush=True)
    X[:] = [float(t[0]), float(t[1]), th]
    goto(-h, -sens * h, 0.0)
    run = dict(sens=sens, stops=[releve()])
    x0, y0, c0 = X[0], X[1], X[2]
    for i in range(4):
        cap = c0 + sens * i * math.pi / 2
        avance(S, cap); run['stops'].append(releve())
        tourne(cap + sens * math.pi / 2); run['stops'].append(releve())
    LOG['runs'].append(run)
    json.dump(LOG, open('/tmp/umb.json', 'w'))
    print("run %d fini, odo fin (%.4f %.4f %.3f deg) vs debut (%.4f %.4f %.3f)" % (k, X[0], X[1], math.degrees(wrap(X[2])), x0, y0, math.degrees(c0)), flush=True)
goto(0, 0, 0)
arret(0.5)
print("FIN", flush=True)
os._exit(0)
