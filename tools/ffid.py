#!/usr/bin/env python3
"""ffid.py [duty ...] : identification boucle ouverte PAR ROUE ET PAR SENS.
Pour chaque duty : echelon +d puis -d (aller-retour), 0.9 s chacun, vitesse
etablie = moyenne des 0.35 dernieres s. Garde lidar (couloir +-0.22 m).
Sortie : une ligne JSON par mesure + ajustement v = K*(d - d0) par roue/sens."""
import sys, time, glob, serial, json, math, threading, os
import rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); _node = rclpy.create_node('ffid_garde')
CLEAR = {'av': 99.0, 'ar': 99.0, 't': 0.0}
def _cb(m):
    av = ar = 99.0
    for i, r in enumerate(m.ranges):
        if not (math.isfinite(r) and 0.15 < r < 12): continue
        a = m.angle_min + i * m.angle_increment + math.pi
        x = -0.095 + r * math.cos(a); y = r * math.sin(a)
        if abs(y) < 0.22:
            if x > 0: av = min(av, x)
            else: ar = min(ar, -x)
    CLEAR.update(av=av, ar=ar, t=time.time())
_node.create_subscription(LaserScan, '/scan', _cb, rclpy.qos.qos_profile_sensor_data)
threading.Thread(target=lambda: rclpy.spin(_node), daemon=True).start()
MARGE = 0.55
def garde(sg):
    if time.time() - CLEAR['t'] > 0.5: return "lidar muet"
    if sg > 0 and CLEAR['av'] < MARGE: return "obstacle devant a %.2f m" % CLEAR['av']
    if sg < 0 and CLEAR['ar'] < MARGE: return "obstacle derriere a %.2f m" % CLEAR['ar']
    return None
PRE = float(os.environ.get('PRE', '0'))
duties = [int(x) for x in sys.argv[1:]] or [60, 90, 130, 200, 300, 400, 500]
s = serial.Serial(glob.glob('/dev/serial/by-id/*diffdrive*')[0], 115200, timeout=0)
buf = b""
def frames():
    global buf
    out = []; buf += s.read(8192); *ls, buf = buf.split(b"\n")
    for b in ls:
        p = b.decode(errors='replace').split()
        if len(p) == 16 and p[0] == 'S': out.append([int(v) for v in p[1:15]])
    return out
def stop(msg):
    for _ in range(5): s.write(b"s\n"); time.sleep(0.02)
    print(msg); os._exit(3)
def hold(cmd, d, sg):
    frames(); te = time.time() + d; last = 0; R = []
    while time.time() < te:
        if time.time() - last > 0.02:
            if sg:
                g = garde(sg)
                if g: stop("ARRET GARDE : " + g)
            s.write((cmd + "\n").encode()); last = time.time()
        R += [(time.time(), f) for f in frames()]; time.sleep(0.004)
    return R
time.sleep(1.0); hold("s", 0.8, 0)
res = []
for d in duties:
    for sg in (1, -1):
        if PRE: hold(f"v {sg*400} {sg*400}", PRE, sg)   # roulette deja trainante
        R = hold(f"o {sg*d} {sg*d}", 0.9, sg)
        hold("s", 0.4, 0)
        tend = R[-1][0]; W = [f for t, f in R if t > tend - 0.35]
        W0 = [f for t, f in R if tend - 0.6 < t < tend - 0.35]
        e0 = sum(f[4]-f[3] for f in W0) / max(1, len(W0))
        vl = sum(f[3] for f in W) / len(W); vr = sum(f[4] for f in W) / len(W)
        vb = sum(f[11] for f in W) / len(W)
        r = dict(d=sg*d, vl=round(vl), vr=round(vr), dRG_debut=round(sg*e0), dRG_fin=round(sg*(vr-vl)), vbat=round(vb), imax=max(f[12] for t, f in R),
                 fl=sorted(set(f[13] for t, f in R)))
        print(json.dumps(r), flush=True); res.append(r)
hold("s", 0.3, 0)
# ajustement lineaire sur les duties franchement au-dela du decollage
def fit(pts):
    n = len(pts); mx = sum(p[0] for p in pts) / n; my = sum(p[1] for p in pts) / n
    k = sum((x-mx)*(y-my) for x, y in pts) / sum((x-mx)**2 for x, y in pts)
    return k, mx - my / k
for w in ("vl", "vr"):
    for sg in (1, -1):
        pts = [(abs(r['d']), sg*r[w]) for r in res if r['d']*sg > 0 and abs(r['d']) >= 130]
        k, d0 = fit(pts)
        rs = max(abs(y - k*(x-d0)) for x, y in pts)
        print("FIT %s %s : K=%.3f ticks/s/pt d0=%.1f kff=%.4f residu max %d ticks/s" % (w, "+" if sg > 0 else "-", k, d0, 1/k, rs))
