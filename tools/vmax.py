#!/usr/bin/env python3
"""vmax.py dist_m [duty] : echelon en boucle ouverte a duty (1000 par defaut)
sur dist_m (signe = sens), puis freinage. Sortie (JSON sur stdout, trames dans
/tmp/vmax_<dist>_<duty>.json) : vitesse etablie, temps de montee, acceleration
max, freinage, courant, tension, et deplacement au lidar (ICP) contre compteurs,
qui revele le patinage. Garde : couloir +-0,22 m, arret a 0,9 m d'un obstacle."""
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
DIST = float(sys.argv[1]); DUTY = int(sys.argv[2]) if len(sys.argv) > 2 else 1000
M = 9.556e-5; sg = 1 if DIST > 0 else -1
port = glob.glob('/dev/serial/by-id/*diffdrive*')[0]
s = serial.Serial(port, 115200, timeout=0)
buf = b""; rows = []; TW = []
def rd():
    global buf
    buf += s.read(4096); *ls, buf = buf.split(b"\n")
    for b in ls:
        p = b.decode(errors='replace').split()
        if len(p) == 16 and p[0] == 'S': rows.append([int(v) for v in p[1:15]]); TW.append(time.time())
te = time.time() + 0.4
while time.time() < te: s.write(b"s\n"); time.sleep(0.03); rd()
A = grab()
c0 = rows[-1]; t0 = time.time(); garde = None; last = 0; i_go = len(rows); i_brk = None
while time.time() - t0 < 10:
    rd(); c = rows[-1]
    if sg * ((c[1] - c0[1]) + (c[2] - c0[2])) / 2 * M >= abs(DIST): break
    if time.time() - CL['t'] > 0.5: garde = "lidar muet"; break
    if (sg > 0 and CL['av'] < 0.9) or (sg < 0 and CL['ar'] < 0.9): garde = "obstacle %.2f m" % (CL['av'] if sg > 0 else CL['ar']); break
    if time.time() - last > 0.02: s.write(f"o {sg*DUTY} {sg*DUTY}\n".encode()); last = time.time()
    time.sleep(0.003)
i_brk = len(rows); tb = time.time()
while time.time() - tb < 1.5: s.write(b"s\n"); time.sleep(0.02); rd()
time.sleep(0.5)
B = grab()
R = np.array(rows, dtype=float)
t = (R[:, 0] - R[0, 0]) / 1000
dL = int(R[-1, 1] - R[0, 1]); dR = int(R[-1, 2] - R[0, 2])
T0 = [(dL + dR) / 2 * M, 0.0]; th0 = (dR - dL) * M / 0.3143
best = None
for sd in (th0, th0 + 0.02, th0 - 0.02):
    r_ = icp(A, B, sd, it=40, t0=T0)
    if best is None or r_[2] < best[2]: best = r_
th, tt, res, n = icp(A, B, best[0], it=60, t0=[best[1][0], best[1][1]])
v = (R[:, 3] + R[:, 4]) / 2 * sg
# vitesse lissee sur les compteurs (fenetre 5 trames = 0,1 s) pour l'acceleration
pos = (R[:, 1] + R[:, 2]) / 2 * sg
go = slice(i_go, i_brk)
tg = t[go] - t[i_go]; vg = v[go]; pg = pos[go]
vmax = float(np.mean(vg[-15:])) if len(vg) > 15 else float('nan')
vs = np.gradient(pg, t[go]) if len(pg) > 3 else vg
k = 5; vsm = np.convolve(vs, np.ones(k) / k, mode='same')
acc = np.gradient(vsm, tg)
t63 = next((a for a, b in zip(tg, vg) if b >= 0.632 * vmax), None)
t90 = next((a for a, b in zip(tg, vg) if b >= 0.9 * vmax), None)
pb = pos[i_brk:]; vb = v[i_brk:]
j0 = 0
dbrake = float((pb[-1] - pb[j0]) * M)
tstop = next((t[i_brk + j] - t[i_brk] for j, b in enumerate(vb) if abs(b) < 30), None)
out = dict(garde=garde, dist=DIST, duty=DUTY, vmax_ticks=round(vmax), vmax_rad_s=round(vmax * 2 * math.pi / 3254, 3), vmax_m_s=round(vmax * M, 3),
           vG=round(float(np.mean(R[go, 3][-15:]) * sg)), vD=round(float(np.mean(R[go, 4][-15:]) * sg)),
           t63=t63, t90=t90, acc_max_m_s2=round(float(np.max(acc[2:-2]) * M), 2) if len(acc) > 6 else None,
           frein_m=round(dbrake, 3), t_arret=tstop, I_max=int(R[go, 12].max()), I_regime=round(float(np.mean(R[go, 12][-15:]))),
           V_repos=int(R[0, 11]), V_min=int(R[go, 11].min()), V_regime=round(float(np.mean(R[go, 11][-15:]))),
           odo_m=round((dL + dR) / 2 * M, 4), lidar_m=round(float(tt[0]), 4), lidar_dy=round(float(tt[1]), 4), lidar_deg=round(math.degrees(th), 2), odo_deg=round(math.degrees(th0), 2), icp_mm=round(1000 * res, 1),
           flags=sorted(set(int(f) for f in R[:, 13])))
print(json.dumps(out))
json.dump(dict(out, rows=rows, i_go=i_go, i_brk=i_brk), open('/tmp/vmax_%+.1f_%d.json' % (DIST, DUTY), 'w'))
stop = True
