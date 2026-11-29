#!/usr/bin/env python3
"""Décodage du fichier logs.bin Navychop (format NVCH ; vision = enregistrement 0xA5 : 12 octets en version 2, 30 octets en version 3) -> CSV.

Usage : python decode_navychop_log.py logs.bin [dossier_sortie]
Sorties (mêmes colonnes que les CSV du projet, t en secondes) :
    logs_fast.csv, logs_acc.csv, logs_mag.csv, logs_gps.csv
    logs_vision.csv : t,theta,tx,ty,div,cost  (+ colonnes de qualité, voir plus bas)
      theta en rad x256 et tx,ty en px : mêmes unités que les anciens logs_vision.csv, donc navychop_hybrid.py
      fonctionne sans changement. 'cost' = coût normalisé (v2) ; vide pour une trame v1.
      Colonnes ajoutées : frame_id,t_rx,theta_rad,uniq,n_valid,gain,flags,n_iter,h_tx,h_ty,fmt
Un enregistrement tronqué en fin de fichier (coupure) est ignoré avec un avertissement.
"""
import struct, sys, os, csv

HDR = struct.Struct('<4sBBH')
SIZES = {0xA1: 34, 0xA2: 9, 0xA3: 9, 0xA4: 15, 0xA5: 30}   # 0xA5 = vision : 12 octets en version 2, 30 en version 3
FAST = struct.Struct('<BI4hh3h3h3B3bB')
ACC = struct.Struct('<BH3h')
GPS = struct.Struct('<BHiihBB')
VIS = struct.Struct('<BHHHhhhhBBHHhHHHB')           # version 3
VIS_V2 = struct.Struct('<BHhhhhB')                         # version 2 (ancien) : type,t16,theta,tx,ty,div,cost
assert FAST.size == 34 and ACC.size == 9 and GPS.size == 15 and VIS.size == 30 and VIS_V2.size == 12


def unwrap(t16, ref_ms):
    """Choisit t = t16 (mod 65536) le plus proche de ref_ms."""
    k = round((ref_ms - t16) / 65536.0)
    return t16 + 65536 * k


def decode(path, outdir):
    data = open(path, 'rb').read()
    magic, ver, d_t, _ = HDR.unpack_from(data, 0)
    if magic != b'NVCH':
        raise SystemExit('magic invalide : %r' % magic)
    pos = HDR.size
    rows = {k: [] for k in ('fast', 'acc', 'mag', 'gps', 'vis')}
    ref = 0
    warn = 0
    while pos < len(data):
        t = data[pos]
        size = SIZES[t] if t in SIZES else 0
        if t == 0xA5 and ver < 3: size = VIS_V2.size
        if t not in SIZES:
            print('type inconnu 0x%02X à l\'octet %d : arrêt du décodage' % (t, pos)); break
        if pos + size > len(data):
            print('enregistrement 0x%02X tronqué en fin de fichier (ignoré)' % t); warn += 1; break
        if t == 0xA1:
            f = FAST.unpack_from(data, pos)
            ref = f[1]
            rows['fast'].append([f[1] / 1000.0] + [v / 16384.0 for v in f[2:6]] + [f[6] / 64.0] +
                                [v / 64.0 for v in f[7:10]] + [v / 16384.0 for v in f[10:13]] + list(f[13:])) 
        elif t in (0xA2, 0xA3):
            f = ACC.unpack_from(data, pos)
            tt = unwrap(f[1], ref) / 1000.0
            rows['acc' if t == 0xA2 else 'mag'].append([tt] + [v / 16.0 for v in f[2:5]])
        elif t == 0xA4:
            f = GPS.unpack_from(data, pos)
            tt = unwrap(f[1], ref) / 1000.0
            hd = '' if f[5] == 255 else f[5] / 10.0
            rows['gps'].append([tt, f[2] / 1e7, f[3] / 1e7, f[4] / 10.0, hd, f[6]])
        elif t == 0xA5 and ver < 3:
            _, t16, th, tx, ty, dv, cost = VIS_V2.unpack_from(data, pos)
            tt = unwrap(t16, ref) / 1000.0
            # ancien format : theta, tx, ty bruts de la trame vision (mêmes échelles que les anciens CSV), div non transmis, cost 8 bits
            rows['vis'].append([tt, th / 256.0, tx / 256.0, ty / 256.0, '', cost, '', '', th / 65536.0, '', '', '', '', '', '', '', 0x42])
        elif t == 0xA5:
            f = VIS.unpack_from(data, pos)
            (_, t16, trx16, fid, th, tx, ty, dv, flags, nit, uniq, cost, gain, htx, hty, nv, fmt) = f
            tt = unwrap(t16, ref) / 1000.0
            noq = bool(flags & 0x80)
            q = lambda v: '' if noq else v
            rows['vis'].append([tt, th / 256.0, tx / 256.0, ty / 256.0, dv / 8192.0, q(cost / 256.0),
                                fid, unwrap(trx16, ref) / 1000.0, th / 65536.0, q(uniq / 256.0), q(nv),
                                q(gain / 256.0), flags & 0x7F, nit, q(htx * 1024), q(hty * 1024), fmt])
        pos += size
    os.makedirs(outdir, exist_ok=True)
    heads = {
        'fast': 't,qw,qx,qy,qz,altitude,eta_yaw,eta_pitch,eta_roll,proj_yaw,proj_pitch,proj_roll,cmd_yaw,cmd_pitch,cmd_roll,ctrl_yaw,ctrl_pitch,ctrl_roll,esc',
        'acc': 't,a_x,a_y,a_z', 'mag': 't,mag_x,mag_y,mag_z', 'gps': 't,lat,lon,gps_alt,hdop,nsat',
        'vis': 't,theta,tx,ty,div,cost,frame_id,t_rx,theta_rad,uniq,n_valid,gain,flags,n_iter,h_tx,h_ty,fmt'}
    names = {'fast': 'logs_fast.csv', 'acc': 'logs_acc.csv', 'mag': 'logs_mag.csv', 'gps': 'logs_gps.csv', 'vis': 'logs_vision.csv'}
    for k, fn in names.items():
        with open(os.path.join(outdir, fn), 'w', newline='') as fh:
            fh.write(heads[k] + '\n')
            w = csv.writer(fh)
            for r in rows[k]:
                w.writerow(r)
    print('version %d, d_t %d ms : fast %d, acc %d, mag %d, gps %d, vision %d' %
          (ver, d_t, *(len(rows[k]) for k in ('fast', 'acc', 'mag', 'gps', 'vis'))))
    return rows


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    decode(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(sys.argv[1])[0] + '_csv')
