#!/usr/bin/env python3
"""evalpid.py kp ki [sp ...] : applique k, fait pour chaque consigne un echelon
+sp puis -sp (aller-retour), 1.5 s chacun, et resume par roue :
depassement %, montee 10-90 %, etablissement a 5 %, ondulation IQR %, erreur."""
import sys, time, glob, serial, json, math, threading
# --- garde lidar : arret si un obstacle entre dans le couloir de deplacement
import rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); _node = rclpy.create_node('evalpid_garde')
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
MARGE = 0.55   # m depuis l'axe des roues (le robot depasse de ~0,2 m a l'arriere)
def garde(sg):
    if time.time() - CLEAR['t'] > 0.5: return "lidar muet"
    if sg > 0 and CLEAR['av'] < MARGE: return "obstacle devant a %.2f m" % CLEAR['av']
    if sg < 0 and CLEAR['ar'] < MARGE: return "obstacle derriere a %.2f m" % CLEAR['ar']
    return None
kp, ki = float(sys.argv[1]), float(sys.argv[2])
sps = [int(x) for x in sys.argv[3:]] or [500, 1500, 3000]
s = serial.Serial(glob.glob('/dev/serial/by-id/*diffdrive*')[0], 115200, timeout=0)
buf = b""
def frames():
    global buf
    out = []; buf += s.read(8192); *ls, buf = buf.split(b"\n")
    for b in ls:
        p = b.decode(errors='replace').split()
        if len(p) == 16 and p[0] == 'S': out.append([int(v) for v in p[1:15]])
    return out
import os
RAMP = float(os.environ.get("RAMP", "0"))
def hold(cmd, d):
    frames(); t0 = time.time(); te = t0 + d; last = 0; R = []
    p = cmd.split()
    while time.time() < te:
        if time.time() - last > 0.02:
            if RAMP > 0 and p[0] == 'v':
                k = min(1.0, (time.time() - t0) / RAMP)
                c = f"v {int(int(p[1])*k)} {int(int(p[2])*k)}"
            else: c = cmd
            if p[0] == 'v':
                g = garde(1 if int(p[1]) + int(p[2]) > 0 else -1)
                if g:
                    for _ in range(5): s.write(b"s\n"); time.sleep(0.02)
                    print("ARRET GARDE :", g); import os; os._exit(3)
            s.write((c + "\n").encode()); last = time.time()
        R += frames(); time.sleep(0.004)
    return R
def calm():
    te = time.time() + 3; c = 0
    while time.time() < te:
        s.write(b"s\n"); time.sleep(0.02)
        f = frames()
        if f and abs(f[-1][3]) < 25 and abs(f[-1][4]) < 25: c += 1
        if c >= 5: return
def pos():
    f = []
    te = time.time() + 0.5
    while not f and time.time() < te: f = frames(); time.sleep(0.01)
    return (f[-1][1] + f[-1][2]) / 2 if f else None
def recentre(o):
    calm(); p = pos()
    if p is None or abs(p - o) < 250: return
    sg = -1 if p > o else 1; te = time.time() + 8; last = 0
    while time.time() < te:
        if time.time() - last > 0.05:
            g = garde(sg)
            if g:
                for _ in range(5): s.write(b"s\n"); time.sleep(0.02)
                print("ARRET GARDE (recentrage) :", g); import os; os._exit(3)
            s.write(f"v {sg*500} {sg*500}\n".encode()); last = time.time()
        f = frames()
        if f and sg * ((f[-1][1] + f[-1][2]) / 2 - o) > -60: break
        time.sleep(0.005)
    calm()
time.sleep(1.0); hold("s", 0.2); calm(); ORIG = pos(); s.write(f"k {kp} {ki} 0\n".encode()); time.sleep(0.1)
res = []; CAP = []
for sp in sps:
    for sg in (1, -1):
        recentre(ORIG)
        R = hold(f"v {sg*sp} {sg*sp}", 1.5)
        t0 = R[0][0]
        d0 = R[0][2] - R[0][1]
        dc = [(r[2] - r[1] - d0) for r in R]
        CAP.append(dict(sp=sg*sp, cap_max=round(max(dc, key=abs)*9.556e-5/0.3143*57.2958, 2),
                        cap_fin=round(dc[-1]*9.556e-5/0.3143*57.2958, 2),
                        dv_fin=round(sum(r[4]-r[3] for r in R[-20:])/20)))
        for name, col in (("G", 3), ("D", 4)):
            t = [(r[0] - t0) / 1000 for r in R]; v = [sg * r[col] for r in R]
            pk = max(v); ov = 100 * (pk - sp) / sp
            t10 = next((a for a, b in zip(t, v) if b >= 0.1 * sp), None)
            t90 = next((a for a, b in zip(t, v) if b >= 0.9 * sp), None)
            ts = 0
            for a, b in zip(t, v):
                if abs(b - sp) > 0.05 * sp: ts = a
            q = sorted(v[-25:]); iqr = 100 * (q[18] - q[6]) / sp
            err = 100 * (sum(v[-20:]) / 20 - sp) / sp
            lag = max((min(1, a / RAMP) * sp - b) for a, b in zip(t, v)) if RAMP > 0 else 0
            res.append(dict(sp=sg*sp, w=name, ov=round(ov, 1), rise=round((t90 - t10) if t10 is not None and t90 is not None else -1, 3),
                            ts=round(ts, 2), iqr=round(iqr, 1), err=round(err, 1), lag=round(lag), imax=max(r[12] for r in R), fl=sorted(set(r[13] for r in R))))
recentre(ORIG)
for r in res: print(r)
for c in CAP: print('CAP', c)
print('CAPMOY |fin| %.2f deg, |max| %.2f deg' % (sum(abs(c['cap_fin']) for c in CAP)/len(CAP), sum(abs(c['cap_max']) for c in CAP)/len(CAP)))
w = [r for r in res]
print("PIRE kp=%g ki=%g : dep %.1f %%, etab %.2f s, montee %.3f s, ondul %.1f %%, Imax %d" % (
    kp, ki, max(r['ov'] for r in w), max(r['ts'] for r in w), max(r['rise'] for r in w), max(r['iqr'] for r in w), max(r['imax'] for r in w)) + (" retard max %d ticks/s" % max(r['lag'] for r in w)))
