#!/usr/bin/env python3
"""umbfit.py umb.json : (1) erreur de fermeture de chaque carre (ICP fin vs debut,
au lidar) ; (2) ajustement des parametres cinematiques (m/tick moyen, rapport D/G,
entraxe) + calage du lidar (x, y, lacet) sur les increments entre arrets."""
import sys, json, math
import numpy as np
from scipy.optimize import least_squares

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
def wrap(a): return math.atan2(math.sin(a), math.cos(a))
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])
def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])
def rel(a, b): return compose(inv(a), b)

D = json.load(open(sys.argv[1]))
mL0, mR0, L0 = D['mL'], D['mR'], D['L']
segs = []      # (dticksL, dticksR, increment lidar mesure, type)
print("Fermeture des carres (pose d'arrivee dans le repere du depart, au lidar) :")
clo = {1: [], -1: []}
for run in D['runs']:
    st = run['stops']; S0 = np.array(st[0]['scan'])
    poses = [np.zeros(3)]
    for i in range(1, len(st)):
        B = np.array(st[i]['scan'])
        o = rel(np.array(st[0]['odo']), np.array(st[i]['odo']))
        best = None
        for sd in (o[2], o[2] + 0.02, o[2] - 0.02):
            r_ = icp(S0, B, sd, o[:2], 40)
            if best is None or r_[2] < best[2]: best = r_
        th, t, res = icp(S0, B, best[0], best[1], 60)
        poses.append(np.array([t[0], t[1], th]))
        segs.append((st[i]['cL'] - st[i-1]['cL'], st[i]['cR'] - st[i-1]['cR'], rel(poses[-2], poses[-1]), 'T' if i % 2 else 'R', res))
    e = poses[-1]; e[2] = wrap(e[2] - 2 * math.pi * run['sens']) if False else wrap(e[2])
    clo[run['sens']].append(e)
    print("  %s : dx %+6.1f mm  dy %+6.1f mm  dcap %+.2f deg  (res ICP max %.1f mm)" % (
        "anti-horaire" if run['sens'] > 0 else "horaire     ", 1000 * e[0], 1000 * e[1], math.degrees(e[2]),
        1000 * max(sg[4] for sg in segs[-8:])))
for sn in (1, -1):
    if clo[sn]:
        c = np.mean(clo[sn], 0); r = max(math.hypot(p[0] - c[0], p[1] - c[1]) for p in clo[sn])
        print("  centre %s : (%+.1f, %+.1f) mm, dispersion %.1f mm, cap moyen %+.2f deg" % (
            "AH" if sn > 0 else "H ", 1000 * c[0], 1000 * c[1], 1000 * r, math.degrees(c[2])))
allc = [p for v in clo.values() for p in v]
print("  Emax (UMBmark) = %.1f mm" % (1000 * max(math.hypot(*np.mean(v, 0)[:2]) for v in clo.values() if v)))

def kin(dl, dr, mL, mR, L):
    sl, sr = dl * mL, dr * mR; ds = (sl + sr) / 2; dth = (sr - sl) / L
    if abs(dth) < 1e-9: return np.array([ds, 0, 0])
    R = ds / dth
    return np.array([R * math.sin(dth), R * (1 - math.cos(dth)), dth])
def resid(p):
    m, r, L, ex, ey, ephi = p
    mL, mR = m * 2 / (1 + r), m * 2 * r / (1 + r)
    E = np.array([ex, ey, ephi])
    out = []
    for dl, dr, meas, typ, _ in segs:
        rob = kin(dl, dr, mL, mR, L)
        pred = rel(E, compose(rob, E))          # increment vu par le lidar = E^-1 * rob * E
        out += [pred[0] - meas[0], pred[1] - meas[1], 0.3 * wrap(pred[2] - meas[2])]
    return out
p0 = [(mL0 + mR0) / 2, mR0 / mL0, L0, 0.0, 0.0, 0.0]
sol = least_squares(resid, p0)
J = sol.jac; rr = np.array(sol.fun); dof = max(1, len(rr) - len(p0))
cov = np.linalg.inv(J.T @ J) * (rr @ rr) / dof; sd = np.sqrt(np.diag(cov))
m, r, L, ex, ey, ephi = sol.x
print("\nAjustement sur %d increments (%d carres) :" % (len(segs), len(D['runs'])))
print("  m/tick moyen %.4e (+-%.1e) -> D moyen %.5f m" % (m, sd[0], m * 3254 / math.pi))
print("  rapport D_d/D_g %.5f (+-%.5f)" % (r, sd[1]))
print("  entraxe L %.5f m (+-%.5f)" % (L, sd[2]))
print("  calage lidar residuel : x %+.1f mm, y %+.1f mm, lacet %+.2f deg (+-%.2f)" % (1000 * ex, 1000 * ey, math.degrees(ephi), math.degrees(sd[5])))
rr = rr.reshape(-1, 3)
print("  residus rms : x %.1f mm, y %.1f mm, cap %.3f deg" % (1000 * math.sqrt((rr[:, 0]**2).mean()), 1000 * math.sqrt((rr[:, 1]**2).mean()), math.degrees(math.sqrt((rr[:, 2]**2).mean()) / 0.3)))
mL, mR = m * 2 / (1 + r), m * 2 * r / (1 + r)
print("  => mL %.4e  mR %.4e  L %.4f   (avant : %.4e %.4e %.4f)" % (mL, mR, L, mL0, mR0, L0))
