#!/usr/bin/env python3
"""Navychop : enregistrer dans la flash, récupérer le fichier par l'USB et produire les CSV.

    python navychop_tool.py PORT status                 état + compteurs flash et vision
    python navychop_tool.py PORT start | stop           démarre / arrête l'enregistrement dans la flash
    python navychop_tool.py PORT session 30             start, état chaque seconde pendant 30 s, stop
    python navychop_tool.py PORT dump  [-o logs.bin]    récupère /logs.bin (CRC contrôlés, reprise automatique)
    python navychop_tool.py PORT fetch [-d dossier]     dump + décodage : logs.bin et logs_*.csv dans le dossier
    python navychop_tool.py PORT run 30 [-d dossier]    TOUT : start, 30 s, stop, dump, CSV

PORT : COM5 (Windows) ou /dev/ttyUSB0 (Linux). Options : --baud 115200, --text (commandes ASCII), --reset
(par défaut le script N'ENVOIE PAS le signal de reset de la carte à l'ouverture du port ; --reset le laisse faire).
Attention : le fichier de la flash est écrasé à chaque nouveau start : récupérez-le (dump) avant d'enregistrer à nouveau.
Le dump suspend la boucle d'asservissement : au sol, carte déconnectée des servos / de l'avion.
Codes retour : 0 = succès, 1 = échec (refus, pas de réponse, CRC, fichier incomplet).
"""
import sys, os, time, zlib, struct, argparse
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SYNC = b'\xAA\x55\xCC'
CMD_BIN = {'start': b'\xAA\x55\xCC\x36', 'stop': b'\xAA\x55\xCC\x37', 'status': b'\xAA\x55\xCC\x38', 'dump': b'\xAA\x55\xCC\x33'}
CMD_TXT = {'start': b'rec start\n', 'stop': b'rec stop\n', 'status': b'status\n', 'dump': b'dump\n'}
FIELDS = ['ack', 'etat', 'src', 'n_start', 'n_stop', 'n_refus', 'blocs', 'perdus', 'err_flash', 'vis_ok', 'vis_bad', 'vis_manques']


def parse_ack(line):
    line = line.strip()
    if not line.startswith('$REC,'):
        return None
    v = line.split(',')[1:]
    return dict(zip(FIELDS, v)) if len(v) == len(FIELDS) else None


def show(a):
    if a is None:
        print('pas de réponse du firmware (port ? débit ? firmware avec le pilotage USB ? carte en cours de démarrage ?)'); return
    print('%-11s état=%-4s source=%-4s starts=%s stops=%s refus=%s | flash : blocs=%s perdus=%s erreurs=%s | vision : ok=%s mauvaises=%s manquées=%s' %
          (a['ack'], a['etat'], a['src'], a['n_start'], a['n_stop'], a['n_refus'], a['blocs'], a['perdus'], a['err_flash'], a['vis_ok'], a['vis_bad'], a['vis_manques']))


class Link:
    def __init__(self, port, baud=115200, text=False, reset=False):
        self.text = text
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout = port, baud, 0.05
        if not reset:                       # évite le reset automatique de la carte à l'ouverture du port
            try: ser.dtr = False; ser.rts = False
            except Exception: pass
        ser.open()
        self.ser = ser
        time.sleep(0.3)

    # ---- commandes à acquittement ----
    def command(self, cmd, timeout=1.5, want=None):
        self.ser.reset_input_buffer()
        self.ser.write((CMD_TXT if self.text else CMD_BIN)[cmd])
        t0 = time.time(); buf = b''
        while time.time() - t0 < timeout:
            buf += self.ser.read(self.ser.in_waiting or 1)
            for line in buf.split(b'\n'):
                a = parse_ack(line.decode('ascii', 'ignore'))
                if a and (want is None or a['ack'] in want):
                    return a
        return None

    # ---- dump ----
    def dump(self, idle_timeout=5.0, verbose=True):
        """Déclenche et reçoit le dump. Retourne (octets|None, message)."""
        self.ser.reset_input_buffer()
        self.ser.write((CMD_TXT if self.text else CMD_BIN)['dump'])
        buf = bytearray(); chunks = {}; hdr = None; end = None; errors = []; texts = []
        t_last = time.time(); t_start = t_last; refused = None; last_pct = -1
        while True:
            d = self.ser.read(self.ser.in_waiting or 1)
            if d:
                buf += d; t_last = time.time()
            elif time.time() - t_last > idle_timeout:
                break
            progress = True
            while progress:
                progress = False
                i = buf.find(SYNC)
                text_part = bytes(buf if i < 0 else buf[:i])
                if i < 0 and len(buf) >= 2: cut = len(buf) - 2     # garde un éventuel début de synchro
                else: cut = 0 if i < 0 else i
                if cut:
                    for ln in text_part[:cut].decode('ascii', 'ignore').split('\n'):
                        ln = ln.strip('\r ')
                        if not ln: continue
                        a = parse_ack(ln)
                        if a:
                            if a['ack'] == 'DUMP_REFUSE': refused = a
                            texts.append(ln)
                        elif all(32 <= ord(c) < 127 for c in ln): texts.append(ln)
                    del buf[:cut]; progress = True; i = buf.find(SYNC)
                if i < 0 or len(buf) - i < 4:
                    break
                kind = buf[i + 3]
                f = buf[i:]
                if kind == 0x33:
                    n = 4 + 1 + 2 + 4 + 4 + 4
                    if len(f) < n: break
                    body, crc = bytes(f[4:15]), struct.unpack('<I', f[15:19])[0]
                    if zlib.crc32(body) & 0xFFFFFFFF == crc:
                        ver, chunk, size, nch = struct.unpack('<BHII', body); hdr = (ver, chunk, size, nch); del buf[:n]
                    else:
                        errors.append('en-tête CRC'); del buf[:1]
                    progress = True
                elif kind == 0x34:
                    if len(f) < 10: break
                    idx, ln = struct.unpack('<IH', f[4:10]); n = 10 + ln + 4
                    if ln > 4096: errors.append('longueur de bloc absurde'); del buf[:1]; progress = True; continue
                    if len(f) < n: break
                    body, crc = bytes(f[4:10 + ln]), struct.unpack('<I', f[10 + ln:n])[0]
                    if zlib.crc32(body) & 0xFFFFFFFF == crc:
                        chunks[idx] = bytes(f[10:10 + ln]); del buf[:n]
                        if verbose and hdr and hdr[3]:
                            pct = 100 * len(chunks) // hdr[3]
                            if pct // 10 != last_pct // 10: print('  réception %3d %%' % pct, flush=True); last_pct = pct
                    else:
                        errors.append('bloc %d : CRC' % idx); del buf[:1]
                    progress = True
                elif kind == 0x35:
                    n = 4 + 1 + 4 + 4 + 4
                    if len(f) < n: break
                    body, crc = bytes(f[4:13]), struct.unpack('<I', f[13:17])[0]
                    if zlib.crc32(body) & 0xFFFFFFFF == crc:
                        end = struct.unpack('<BII', body); del buf[:n]
                    else:
                        errors.append('trame de fin CRC'); del buf[:1]
                    progress = True
                else:
                    del buf[:1]; progress = True
            if end is not None:
                t_last = min(t_last, time.time() - idle_timeout + 0.5)      # laisse arriver la ligne $REC,DUMP_OK
            if refused: return None, 'dump refusé par le firmware (enregistrement en cours, fichier non clos, ou liaison LoRa pilote active) : ' + ','.join(refused.values())
        if hdr is None:
            return None, 'aucune réponse de dump (%s)' % ('; '.join(texts[-3:]) or 'rien reçu')
        ver, chunk, size, nch = hdr
        if end is None: return None, 'dump interrompu : trame de fin absente (%d/%d blocs)' % (len(chunks), nch)
        status, sent, file_crc = end
        miss = [k for k in range(nch) if k not in chunks]
        if status != 0: return None, 'erreur de lecture flash côté carte (status %d)' % status
        if miss: return None, '%d bloc(s) manquant(s) ou en erreur CRC (ex. %s) ; erreurs : %s' % (len(miss), miss[:5], '; '.join(errors[:3]))
        data = b''.join(chunks[k] for k in range(nch))
        if len(data) != size or (zlib.crc32(data) & 0xFFFFFFFF) != file_crc:
            return None, 'fichier reconstitué incohérent (taille %d/%d, CRC)' % (len(data), size)
        return data, 'OK : %d octets, %d blocs, %.1f s' % (size, nch, time.time() - t_start)


def do_dump(link, out, retries=3):
    for k in range(retries):
        data, msg = link.dump()
        print(msg)
        if data is not None:
            os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
            open(out, 'wb').write(data); print('écrit :', out); return True
        if msg.startswith('dump refusé') and k + 1 < retries:
            print('nouvel essai dans 1,5 s...'); time.sleep(1.5)       # fichier en cours de fermeture après un stop
        elif k + 1 < retries:
            print('reprise du dump (essai %d/%d)' % (k + 2, retries))
    return False


def do_decode(binf, outdir):
    from decode_navychop_log import decode
    decode(binf, outdir)
    print('CSV dans :', outdir)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port')
    ap.add_argument('cmd', choices=['status', 'start', 'stop', 'session', 'dump', 'fetch', 'run'])
    ap.add_argument('duree', nargs='?', type=float, default=10.0, help='durée en s (session, run)')
    ap.add_argument('-o', '--out', default='logs.bin'); ap.add_argument('-d', '--dir', default=None)
    ap.add_argument('--baud', type=int, default=115200); ap.add_argument('--text', action='store_true')
    ap.add_argument('--reset', action='store_true'); ap.add_argument('--retries', type=int, default=3)
    a = ap.parse_args(argv)
    link = Link(a.port, a.baud, a.text, a.reset)
    outdir = a.dir or time.strftime('logs_%Y%m%d_%H%M%S')
    try:
        return _run(a, link, outdir)
    finally:
        link.ser.close()            # libère le port (sinon Spyder le garde ouvert et le lancement suivant échoue)


def _run(a, link, outdir):

    if a.cmd in ('status', 'start', 'stop'):
        r = link.command(a.cmd); show(r)
        return 0 if r and r['ack'] in ('OK', 'STATUS') else 1

    if a.cmd == 'dump':
        return 0 if do_dump(link, a.out, a.retries) else 1

    if a.cmd == 'fetch':
        binf = os.path.join(outdir, 'logs.bin')
        if not do_dump(link, binf, a.retries): return 1
        do_decode(binf, outdir); return 0

    # session / run
    r = link.command('start'); show(r)
    if not r or r['ack'] != 'OK': return 1
    t0 = time.time(); prev = None
    try:
        while time.time() - t0 < a.duree:
            time.sleep(1.0); s = link.command('status'); show(s)
            if prev and s: print('   vision : %+d trames, %+d mauvaises sur la dernière seconde' % (int(s['vis_ok']) - int(prev['vis_ok']), int(s['vis_bad']) - int(prev['vis_bad'])))
            prev = s or prev
    except KeyboardInterrupt:
        print("interrompu : arrêt de l'enregistrement")
    r = link.command('stop'); show(r)
    if not r or r['ack'] != 'OK': return 1
    if a.cmd == 'session': return 0
    time.sleep(1.0)                                          # la tâche flash vide la FIFO et ferme le fichier
    binf = os.path.join(outdir, 'logs.bin')
    if not do_dump(link, binf, a.retries): return 1
    do_decode(binf, outdir)
    return 0


PORT_PAR_DEFAUT = 'COM5'      # port proposé par défaut en mode interactif (modifiez-le ici)


def interactive_argv():
    """Mode interactif (Spyder : runfile sans arguments) : pose les questions dans la console."""
    try:
        from serial.tools import list_ports
        ports = [p.device + ' (' + (p.description or '?') + ')' for p in list_ports.comports()]
    except Exception:
        ports = []
    print('Ports série détectés :', '; '.join(ports) if ports else 'aucun')
    port = input('Port [%s] : ' % PORT_PAR_DEFAUT).strip() or PORT_PAR_DEFAUT
    menu = [('status', "état et compteurs (vision, flash)"), ('start', "démarrer l'enregistrement"), ('stop', "arrêter l'enregistrement"),
            ('session', "démarrer, attendre N s, arrêter"), ('dump', "récupérer logs.bin"), ('fetch', "récupérer logs.bin + CSV"),
            ('run', "tout : démarrer, N s, arrêter, récupérer, CSV")]
    for i, (c, d) in enumerate(menu, 1):
        print('  %d. %-8s %s' % (i, c, d))
    k = input('Choix [1-%d] : ' % len(menu)).strip()
    cmd = menu[int(k) - 1][0] if k.isdigit() and 1 <= int(k) <= len(menu) else (k if k in dict(menu) else 'status')
    argv = [port, cmd]
    if cmd in ('session', 'run'):
        argv.append(input('Durée en secondes [30] : ').strip() or '30')
    if cmd in ('fetch', 'run'):
        d = input('Dossier de sortie [auto : logs_date_heure] : ').strip()
        if d: argv += ['-d', d]
    return argv


def entry():
    argv = sys.argv[1:] or interactive_argv()
    try:
        rc = main(argv)
    except serial.SerialException as e:
        print('Erreur port série :', e, "\n(port occupé par un autre programme ? mauvais nom de port ? carte débranchée ?)"); rc = 1
    # Spyder / IPython : pas de sys.exit (il afficherait « An exception has occurred »)
    if 'spyder_kernels' in sys.modules or 'IPython' in sys.modules and hasattr(sys.modules['IPython'], 'get_ipython') and sys.modules['IPython'].get_ipython():
        print('Terminé (code %d)' % rc); return rc
    sys.exit(rc)


if __name__ == '__main__':
    entry()