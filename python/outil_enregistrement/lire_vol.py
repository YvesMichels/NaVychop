"""Lit un fichier .bin d'images : statistiques de cadence et export PNG.
Sans argument (touche F5 dans Spyder) : lit le .bin le plus recent du dossier
courant et exporte les PNG dans un dossier du meme nom.
Usage : python lire_vol.py [fichier.bin] [dossier_png]   (numpy + Pillow)"""
import glob
import os
import struct
import sys

import numpy as np
from PIL import Image

W, H = 320, 240
HDR = struct.Struct("<IIQI")
MAGIC = 0x31474D49


def lire(chemin):
    with open(chemin, "rb") as f:
        while True:
            tete = f.read(HDR.size)
            img = f.read(W * H)
            if len(tete) < HDR.size or len(img) < W * H:
                return
            magic, index, t_us, duree_ms = HDR.unpack(tete)
            if magic != MAGIC:
                print("entete invalide, arret")
                return
            yield index, t_us * 1e-6, duree_ms, np.frombuffer(img, np.uint8).reshape(H, W)


def main():
    if len(sys.argv) > 1:
        fichier = sys.argv[1]
    else:
        fichiers = glob.glob("*.bin")
        if not fichiers:
            print("aucun fichier .bin dans", os.getcwd())
            return
        fichier = max(fichiers, key=os.path.getmtime)
    sortie = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(fichier)[0] + "_images"
    os.makedirs(sortie, exist_ok=True)
    print("lecture de", fichier, "-> images dans", sortie)

    idx, t, duree = [], [], []
    for index, tc, ms, img in lire(fichier):
        idx.append(index)
        t.append(tc)
        duree.append(ms)
        Image.fromarray(img).save(os.path.join(sortie, f"img_{index:05d}.png"))
    if len(t) < 2:
        print("moins de 2 images")
        return

    consecutives = np.diff(idx) == 1
    dt = np.diff(t)[consecutives] * 1000
    print(f"{len(t)} images sur {t[-1] - t[0]:.1f} s")
    print(f"paires consecutives exploitables : {consecutives.sum()} / {len(t) - 1}")
    if len(dt):
        print("intervalle entre images consecutives (ms) : med %.1f, min %.1f, max %.1f"
              % (np.median(dt), dt.min(), dt.max()))
    print("duree d'envoi ou d'ecriture (ms) : med %.0f, max %.0f"
          % (np.median(duree[1:]), max(duree[1:])))


if __name__ == "__main__":
    main()
