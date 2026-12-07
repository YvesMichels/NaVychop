# -*- coding: utf-8 -*-
"""Séquence longue : dérive de l'orientation accumulée contre fermetures directes (ex. image 34 -> 278).
  python etude_ext.py DOSSIER --paire 34 278 [--focale 281] [--gn4]
"""
import argparse, sys, time, pickle
import numpy as np
import vision_core as vc, vision_diag as vd
import etude_multiref as em
from etude_vision import list_images, load_gray

CONFIGS = [(1,), (1, 5), (1, 5, 10), (1, 5, 10, 50), (1, 10, 50)]


def direct(cache, imgs, j, k, f):
    r = vd.reference_motion(imgs[j], imgs[k])
    tx, ty, th, _ = r["params"]
    init = vc.Params(vc.VP_FULL, int(tx * 65536), int(ty * 65536), int(th * 65536), 0)
    p, q, _ = em.estimate(cache[j], cache[k], init)
    return em.rot_from_params(p, f), q, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dossier"); ap.add_argument("--paire", type=int, nargs=2, default=[34, 278])
    ap.add_argument("--focale", type=float, default=281.0); ap.add_argument("--gn4", action="store_true")
    ap.add_argument("--cost-max", type=float, default=0.35)
    ap.add_argument("--configs", default=None, help="ex. 1;1,5;1,5,10,50")
    a = ap.parse_args(); vc.GN_FULL = a.gn4
    files = list_images(a.dossier); idx = [i for i, _ in files]
    imgs = [load_gray(p) for _, p in files]; pos = {i: n for n, i in enumerate(idx)}
    cache = [em.Frame(i) for i in imgs]
    cfgs = CONFIGS if not a.configs else [tuple(int(x) for x in c.split(",")) for c in a.configs.split(";")]
    j, k = pos[a.paire[0]], pos[a.paire[1]]
    Rd, q, r = direct(cache, imgs, j, k, a.focale)
    print(f"fermeture directe {a.paire}: coût {em.cost_ratio(q):.3f}, n_valid {q['n_valid']}, "
          f"OpenCV {r['n_inliers']} inliers, rotation {np.degrees(em.rotvec(Rd)).round(2)} °")
    out = {}
    for cfg in cfgs:
        t = time.time()
        R, good, st = em.track(imgs, cfg, a.focale, a.cost_max, cache=cache)
        err = em.angle_deg(R[k] @ R[j].T, Rd)
        out[cfg] = (R, good, st, err)
        print(f"{'+'.join(map(str, cfg)):<11} erreur {a.paire[0]}->{a.paire[1]}: {err:6.2f} °  "
              f"(rot. accumulée {np.degrees(em.rotvec(R[k] @ R[j].T)).round(2)})  sans mesure {100*(~good).mean():4.1f} %  "
              f"évals {st['evals']:.0f}  {time.time()-t:.0f}s", flush=True)
    pickle.dump({"idx": idx, "res": out, "Rd": Rd, "pair": (j, k)}, open("ext_result.pkl", "wb"))


if __name__ == "__main__":
    main()
