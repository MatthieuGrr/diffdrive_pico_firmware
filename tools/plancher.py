#!/usr/bin/env python3
"""plancher.py sp... : consignes basses en boucle fermee, 2,5 s chacune en avant puis
en arriere. Vitesse reelle = compteurs sur les 2 dernieres s ; regularite = part
des fenetres de 0,2 s ou chaque roue a avance d'au moins 30 % de l'attendu."""
import sys, time, glob, serial, json, os
sps = [int(x) for x in sys.argv[1:]] or [20, 40, 60, 80, 120, 160, 240]
s = serial.Serial(glob.glob('/dev/serial/by-id/*diffdrive*')[0], 115200, timeout=0)
buf = b""
def rd(R):
    global buf
    buf += s.read(8192); *ls, buf = buf.split(b"\n")
    for b in ls:
        p = b.decode(errors='replace').split()
        if len(p) == 16 and p[0] == 'S': R.append([int(v) for v in p[1:15]])
def hold(cmd, d):
    R = []; te = time.time() + d; last = 0
    while time.time() < te:
        if time.time() - last > 0.02: s.write((cmd + "\n").encode()); last = time.time()
        rd(R); time.sleep(0.004)
    return R
hold("s", 0.5)
for sp in sps:
    for sg in (1, -1):
        R = hold(f"v {sg*sp} {sg*sp}", 2.5); hold("s", 0.4)
        R = [r for r in R if r[0] >= R[-1][0] - 2000]
        dt = (R[-1][0] - R[0][0]) / 1000
        out = dict(sp=sg*sp)
        for name, c in (("G", 1), ("D", 2)):
            v = sg * (R[-1][c] - R[0][c]) / dt
            win = [sg * (R[i + 10][c] - R[i][c]) for i in range(0, len(R) - 10, 10)]
            exp = sp * 0.2
            out[name] = round(v); out[name + "_regul"] = round(sum(1 for w in win if w >= 0.3 * exp) / max(1, len(win)), 2)
            out[name + "_min_max_0.2s"] = (min(win), max(win))
        print(json.dumps(out), flush=True)
hold("s", 0.3)
os._exit(0)
