"""Recoit les images de l'ESP32-CAM et les enregistre (format de lire_vol.py).
PC connecte au Wi-Fi cam_navychop.
Usage : python recevoir_wifi.py [duree_s] [fichier.bin]"""
import socket
import struct
import sys
import time

HDR = struct.Struct("<IIQI")
TAILLE = HDR.size + 320 * 240
MAGIC = 0x31474D49


def recevoir(duree=60.0, fichier="vol_wifi.bin", hote="192.168.4.1", port=3333):
    n, premier, dernier, envois = 0, None, None, []
    tampon = bytearray()
    with socket.create_connection((hote, port), timeout=5) as s, open(fichier, "wb") as f:
        t0 = t_aff = time.monotonic()
        try:
            while time.monotonic() - t0 < duree:
                bloc = s.recv(65536)
                if not bloc:
                    break
                tampon += bloc
                while len(tampon) >= TAILLE:
                    magic, index, _, ms = HDR.unpack_from(tampon)
                    if magic != MAGIC:
                        raise ValueError("flux desynchronise")
                    f.write(tampon[:TAILLE])
                    del tampon[:TAILLE]
                    premier = index if premier is None else premier
                    dernier = index
                    envois.append(ms)
                    n += 1
                if time.monotonic() - t_aff >= 2:
                    t_aff = time.monotonic()
                    d = t_aff - t0
                    trous = dernier - premier + 1 - n if n else 0
                    print(f"{d:5.1f} s : {n} images, {n / d:.1f} img/s, "
                          f"{n * TAILLE / d / 1000:.0f} ko/s, {trous} perdues")
        except (socket.timeout, KeyboardInterrupt):
            print("reception interrompue")
        d = time.monotonic() - t0
    trous = dernier - premier + 1 - n if n else 0
    print(f"Bilan : {n} images en {d:.1f} s ({n / d:.1f} img/s), {trous} perdues")
    if len(envois) > 1:
        e = sorted(envois[1:])
        print(f"duree d'envoi par image : mediane {e[len(e) // 2]} ms, max {e[-1]} ms")


if __name__ == "__main__":
    recevoir(float(sys.argv[1]) if len(sys.argv) > 1 else 60.0,
             sys.argv[2] if len(sys.argv) > 2 else "vol_wifi.bin")
