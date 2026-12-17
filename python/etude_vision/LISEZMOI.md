# Banc d'étude de l'estimateur de mouvement Navychop

## Installation et lancement

Python 3.9 ou plus récent :

```
pip install numpy matplotlib opencv-python-headless
```

Garder les fichiers `.py` dans le même dossier.

```
python etude_vision.py DOSSIER_IMAGES                      # fenêtre animée
python etude_vision.py DOSSIER_IMAGES --debut 120 --auto   # à partir de l'image 120, en continu
python etude_vision.py DOSSIER_IMAGES --batch --pires 20   # CSV, synthèse et 20 pires paires
python etude_vision.py DOSSIER_IMAGES --signe              # ancienne descente (USE_GN_DIAG = 0)
python etude_vision.py DOSSIER_IMAGES --ignorer-sauts      # écarte les paires avec indices manquants
```

Sous Spyder : choisir un affichage graphique en fenêtre (Qt ou Tk, pas « inline »), ou lancer depuis un terminal.

Touches : `espace` pause, `.` une itération, `←` `→` paire, `r` rejouer, `a` enchaînement,
`+` `-` vitesse, `e` export PNG, `q` quitter. La vitesse réelle dépend du PC et n'est pas celle de la carte.

## Fichiers

| Fichier | Contenu |
|---|---|
| `vision_core.py` | portage entier de `main.cpp`, `image_process.cpp`, `transformation.cpp` |
| `vision_diag.py` | diagnostics des images, référence OpenCV, surfaces de coût, seuils (`SEUILS`) |
| `etude_vision.py` | interface animée, mode batch, CSV, synthèse |
| `verif_cpp.py` | facultatif (g++) : compare Python et C++ compilé |

## Fidélité

La trame 0x43 (hors dates) du Python a été comparée à celle de votre `main.cpp` compilé sur PC x86 :
aucune différence sur des séquences **synthétiques**, en Gauss-Newton et en descente par le signe
(trame 0x42). À refaire sur vos images :

```
python verif_cpp.py DOSSIER_SOURCES_CPP DOSSIER_IMAGES
```

`verification.h`, inclus par `main.cpp`, n'était pas dans le projet : il est remplacé par un fichier vide.

Limites de la comparaison avec la carte :
- la référence est l'image **précédente du dossier**. La carte a pu traiter des images intermédiaires non reçues ;
- les PNG doivent être l'image brute de la caméra (avant que `loop()` n'écrase `fb->buf` par le gradient) ;
- le PNG doit être sans perte depuis le capteur (pas de passage par JPEG) ;
- la compilation de contrôle est faite sur PC, pas sur l'ESP32.

## Lire le tableau de bord

- **Coupes du coût** (clair = coût faible) : coût en (tx, ty), theta et div figés à leur valeur finale.
  La trajectoire est projetée sur cette coupe : elle ne suit pas forcément la pente affichée quand theta varie.
  Le coût de la coupe est calculé en flottant, la trajectoire est celle du calcul entier.
- **Recherche exhaustive** : 5 cartes (une par theta). L'unicité proche de 1 signale une grille ambiguë.
- **Coût et paramètres** : à gauche du trait, 40x30 (tx, ty ramenés en pixels QVGA) ; à droite, 320x240.
  Le saut de coût au changement d'échelle est attendu (images et points différents).
- **Départ référence** (texte) : la descente pleine résolution est relancée depuis la référence.

## Diagnostics d'échec

| Diagnostic | Sens |
|---|---|
| OK | écart RMS à la référence ≤ 3 px sur les points |
| échec : initialisation (grille) | le bon minimum existe, mais la grille part à plus de 12 px |
| échec : descente réduite | grille acceptable, mais plus de 8 px d'écart après le 40x30 |
| échec : descente pleine résolution | l'écart apparaît ou persiste au 320x240 |
| échec : le coût préfère une mauvaise position | le critère lui-même est trompé (flou, photométrie, répétition, parallaxe) |
| échec : pas de minimum stable près de la référence | la descente partie de la référence s'en éloigne |
| référence non fiable | trop peu d'appuis OpenCV : l'algo n'est **pas jugé** |

La synthèse donne le taux de réussite **avec** et **sans** chaque condition, puis les indicateurs internes
(coût normalisé, unicité, points valides, h_tx, h_ty) par groupe, pour calibrer une porte de rejet.

## Indicateurs sur les images, et leurs pièges

| Indicateur | Mesure | Piège |
|---|---|---|
| netteté, flou x/y | variance du laplacien, indice de Crete | dépendent de la scène : comparer des images voisines |
| anisotropie, direction | orientation de moindre gradient | une scène à bords parallèles donne le même signal |
| gain, offset, courbe tonale | après recalage de l'image précédente | bandes et flou déforment aussi la courbe |
| trous d'histogramme | niveaux absents entre p1 et p99 | image peu texturée |
| bandes | périodicité par ligne du rapport des deux images | invisibles si elles sont identiques sur les deux images ; périodes cherchées entre 8 et 120 lignes |
| temps de ligne (synthèse) | déduit de la période des bandes | suppose un scintillement à 100 Hz |
| cisaillement, étirement, résidu par ligne | partie non rigide du mouvement entre les deux images | un obturateur roulant à vitesse **constante** ne se voit pas ; parallaxe et perspective donnent le même signal |

Les seuils de signalement sont des valeurs de départ non calibrées sur vos images.

## CSV

`resultats_paires.csv` : séparateur `;`, virgule décimale (LibreOffice en français). Option `--csv-point`
pour une relecture en Python. Les colonnes `trame_*` sont les entiers bruts de la trame 0x43.

## Multi-références (`etude_multiref.py`)

```
python etude_multiref.py DOSSIER_IMAGES                  # vos images : fermetures et courbes
python etude_multiref.py --simu --amplitude 0.15 --images 800   # petites oscillations
python etude_multiref.py --simu                          # grands mouvements 3 axes
```

Compare les jeux de références 1, 1+5, 1+5+10, 1+5+10+50. « évals/image » compte les évaluations de points
(pas le temps carte : réduction, flous et gradient ne sont pas comptés).

Sur images réelles il n'y a pas de vérité : l'erreur est jugée sur des **fermetures** (image tardive recalée
directement sur une image ancienne). Faire revenir souvent la caméra à son orientation de départ.
Une fermeture hérite elle-même des biais de l'estimateur et de `--focale` : elle mesure la dérive accumulée,
pas l'exactitude absolue.

`cost_norm_q8` est calculé comme dans le C++ corrigé : coût / variance, format Q16 (`COST_NORM_BITS`).
Avec un ancien `transformation.cpp`, `verif_cpp.py` signalera un écart sur ce seul champ.

## Descente 4x4 (`--gn4`)

Corrige les oscillations quand les paramètres sont couplés (horizon incliné). `--gn4` (étude et multi-références)
correspond à `#define GN_FULL 1` dans le `transformation.cpp` proposé. `verif_cpp.py` détecte ce réglage.
La comparaison bit exacte est faite sur PC : en `float`, l'ESP32 reste à contrôler.
La coupe du coût affichée est inchangée.

## Séquence longue (`etude_ext.py`)

```
python etude_ext.py DOSSIER --paire 34 278 [--gn4]
```

Compare l'orientation accumulée (références 1, 1+5, 1+5+10, 1+5+10+50, 1+10+50) à une fermeture directe
entre deux images qui voient la même scène. Les sauts d'indices sont traités comme des images consécutives.

## Pseudo-estimation absolue par images clés (`etude_absolu.py`)

```
python etude_absolu.py DOSSIER --debut 34 --cache fermetures.pkl --png absolu.png   # image fixe
python etude_absolu.py DOSSIER --debut 34 --cache fermetures.pkl --anim             # rejeu image par image
python etude_absolu.py --simu --images 250 --amplitude 0.3                          # vérité simulée
```

L'orientation est exprimée dans le repère de la première image (`--debut`). Méthode : banque d'images clés
(`--nmax`, ≈ 2 Ko chacune), estimation indépendante vs l'image précédente et vs quelques images clés choisies dans le
champ de vue prédit (`--ncand`), **relocalisation** (retour sur l'origine ou une image clé sans s'appuyer sur la pose
prédite, confirmée par deux détections cohérentes), fusion par consensus pondéré par l'inverse de la variance.
Le lissage global (graphe de poses, hors ligne) est affiché en plus.

Tableau de bord : angles dans le temps (chaînage 1 image, références fixes, images clés, lissage, ancrages
OpenCV vers la première image), chaînage (référence utilisée par chaque image, rejets, relocalisations, nouvelles
images clés), incertitude et profondeur de chaînage, erreurs sur fermetures. En rejeu : espace = pause, ← → = image
par image, q = quitter. Les ancrages et fermetures sont des mesures OpenCV, pas une vérité absolue.
`--cache` évite de recalculer les fermetures (plusieurs minutes). Le σ affiché est indicatif (corrélations ignorées).

## Suivi par images clés sous contraintes embarquées (tracker_embarque.py)

Contraintes : 20–50 images clés (signatures de points), au plus 4 descentes complètes sur images clés par image,
grille initiale centrée sur les mouvements passés, zoom (div) initial prédit par les zooms passés, âge maximal
d'une image clé (50 ou 100 images).

    python etude_absolu.py DOSSIER --debut 34 --cache fermetures.pkl --png sortie.png      # --mode embarque (défaut)
    python etude_absolu.py --vol --images 200 --zoom 0.003 --png vol.png                   # vol simulé, avance continue
    python bench_embarque.py DOSSIER --debut 34 --cache fermetures.pkl                      # tableau de variantes

Options : --age-max 50|100, --nmax 20..50, --max-desc 4, --no-prior-grid, --no-div-prior, --rapide SEUIL,
--adaptatif, --mode libre (ancienne version sans contrainte). Sorties : tableau de bord habituel + `*_budget.png`
(zoom estimé, descentes/image avec limite, évaluations grilles/descentes, mémoire et incertitude).

Principes : zoom cumulé z par image, div initial = exp(z_prédit − z_clé) − 1 (borné, testé avec div = 0, le meilleur
coût initial gagne) ; mini-grilles 3×3×3 centrées sur la rotation prédite ; 1 descente réservée à la relocalisation
(grille 5×5×5 centrée sur « pas de mouvement » avec le zoom prédit, confirmation par 2 détections) ; images clés
périmées supprimées. rot_from_params (etude_multiref) retire désormais le zoom autour du point principal.
Limites : temps estimé ∝ évaluations (non mesuré sur la carte) ; résultats réels issus d'une seule séquence,
sensibles à l'événement de perte (~images 115–135).

## Cap d'une caméra pointée vers le sol (etude_nadir.py)

    python etude_nadir.py --hauteurs 20 35 50 --fps 2 --images 80 --graines 3 [--inclinaison 0]

Vol simulé en translation parallèle au sol (`simulate_flight(..., lateral = v / (fps·h), tilt_scale)`), cap vrai
= rotation de la jacobienne sol → image (`truth_heading`). `EmbeddedTracker(nadir=True)` : l'orientation 3D (prédiction
seulement) suit le chaînage 1 image ; les images clés n'alimentent que le cap ψ = ψ_réf + θ (consensus ancré sur
l'estimation 1 image). Résultats (3 graines, 80 images) : chaînage seul 0,2–0,4° d'erreur de cap sans inclinaison,
≈4–13° avec tangage/roulis de ±3° (couplage inclinaison × décalage) ; images clés sans gain (recouvrement perdu en
4–11 images ; au-delà, estimations fausses mais « valides »).

## Trame vision → navigation 0x44 (vision_frame.py / vision_frame.h / TRAME_VISION_V3.md)

Mesures brutes (tx, ty, θ, div, coût, points valides) de l'image précédente et de ≤ 4 images clés, cap interne,
quantité de texture ; 89 octets au plus. `python vision_frame.py` : aller-retour et égalité octet pour octet avec le C
(compile `vision_frame_test.c` avec gcc).

## Étape 3a : module C++ du suivi à une image avec a priori (../vision_cpp)

Fichiers nouveaux (aucun fichier existant modifié) : `motion_tracker.h/.cpp`, `vision_frame.h` ; `main.cpp` est la copie de
src4/main.cpp avec le raccordement (`main_v3.patch`, option `FRAME_V3`). Principe : grille d'origine 125 candidats + mini-grille
3×3×3 centrée sur le mouvement de l'image précédente (translation, rotation, zoom), le meilleur coût gagne ; trame 0x44.

    python verif_tracker.py ../vision_cpp --vol --max 40          # vol simulé
    python verif_tracker.py ../vision_cpp DOSSIER_IMAGES --max 100 # images réelles

Compile le C++ avec bouchons (g++) et compare les trames octet pour octet à `tracker_ref.py` : 0 écart sur 40 images simulées
et 100 images réelles. Gain mesuré (vol simulé 70 px/image, 20 m) : 37 images perdues sur 70 → 0, erreur de cap 16,8° → 0,33°
sans inclinaison ; pas de changement à 28–40 px/image. Coût : +27 évaluations de points × 102 (≈ +20 % de la grille).
Non testé : compilation avec la chaîne ESP32, temps d'exécution sur la carte.
