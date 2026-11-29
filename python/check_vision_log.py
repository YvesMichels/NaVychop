#!/usr/bin/env python3
"""Bilan rapide d'un logs_vision.csv produit par decode_navychop_log.py / navychop_tool.py.
Usage : python check_vision_log.py dossier_ou_logs_vision.csv"""
import sys, os, numpy as np
p = sys.argv[1]
p = os.path.join(p, 'logs_vision.csv') if os.path.isdir(p) else p
d = np.genfromtxt(p, delimiter=',', names=True, filling_values=np.nan)
n = len(d)
if n < 2: raise SystemExit('moins de 2 trames vision enregistrées')
t = d['t']; dt = np.diff(t)
print('trames : %d sur %.1f s  (cadence moyenne %.1f Hz, période médiane %.0f ms, max %.0f ms)' % (n, t[-1] - t[0], (n - 1) / (t[-1] - t[0]), 1000 * np.median(dt), 1000 * dt.max()))
fid = d['frame_id']
if not np.all(np.isnan(fid)):
    gaps = np.diff(fid.astype(np.int64)) % 65536
    print('numéros d\'image : %d trames manquantes (sauts de numéro)' % int(np.sum(gaps[gaps > 1] - 1)))
v1 = np.isnan(d['uniq'])
print('trames v1 (sans qualité) : %d / %d' % (int(v1.sum()), n))
lat = (d['t_rx'] - d['t']) * 1000
if not np.all(np.isnan(lat)): print('retard capture -> réception : médiane %.0f ms, max %.0f ms' % (np.nanmedian(lat), np.nanmax(lat)))
for k, u in (('tx', 'px'), ('ty', 'px')):
    print('%s : médiane |.| %.1f %s, p90 %.1f, max %.1f' % (k, np.median(np.abs(d[k])), u, np.percentile(np.abs(d[k]), 90), np.abs(d[k]).max()))
print('theta : p90 |.| %.3f rad' % np.percentile(np.abs(d['theta_rad']), 90))
if not v1.all():
    c = d['cost'][~v1]; print('coût normalisé : médiane %.2f, p90 %.2f (petit = bon ; seuil de rejet à calibrer sur vos données)' % (np.median(c), np.percentile(c, 90)))
    print('ambiguïté grille (uniq) : médiane %.2f (proche de 1 = deux candidats de même coût)' % np.nanmedian(d['uniq']))
    print('points valides : médiane %d ; gain photométrique médian %.2f ; convergées : %.0f %%' % (np.nanmedian(d['n_valid']), np.nanmedian(d['gain']), 100 * np.mean((d['flags'][~v1].astype(int) & 1) > 0)))
