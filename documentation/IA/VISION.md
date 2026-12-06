# Estimation de mouvement par vision — fonctionnement et intégration dans l'hybridation multi-capteurs

Projet Navychop — module vision (ESP32-CAM, caméra OV3660, mono8 QVGA 320×240)
Version du 2026-12-06. Mise à jour d'après le code embarqué actuel du projet (`main.cpp`, `image_process.cpp/.h`, `transformation.cpp/.h`, `gaussian_dual_core.cpp/.h`, y compris le Gauss-Newton 4×4 `GN_FULL` et la correction de `cost_norm_q8`), le banc d'étude Python `etude_vision` (portage entier du code, vérifié bit à bit contre le C++ compilé sur PC) et les essais en intérieur et en extérieur. La version précédente (2026-11-23) décrivait comme « proposées » les évolutions E0 à E3, puis E9 et E10 dans une version intermédiaire du jour : toutes sont maintenant dans le code du projet.

Légende : **[État actuel]** = ce que fait le code aujourd'hui ; **[Mesuré salon]** = constaté sur les logs du salon (`logs_*.csv`, analysés avec `navychop_hybrid.py`) avec **l'ancien** code ; **[Mesuré banc]** = constaté avec le banc d'étude sur des images réelles ; **[Simulé]** = simulation sur images synthétiques ; **[Proposé]** = piste non appliquée au code du projet ou non validée sur la carte.

Ce qui n'a **pas** été mesuré : le temps de calcul et le comportement en `float` du code actuel sur l'ESP32, en particulier la résolution 4×4 (la comparaison bit à bit avec le banc est faite sur PC x86).

---

## 1. Ce que le module mesure

Entre deux images successives, le module estime la transformation 2D qui amène l'image précédente (référence) sur l'image courante :

```
q = vp + (1 + div) · R(θ) · (p − vp) + t          p : pixel de l'image de référence
                                                   q : position correspondante dans l'image courante
```

| Paramètre | Signification | Unité dans le code | Unité dans la trame |
|---|---|---|---|
| `tx`, `ty` | translation de l'image | pixel QVGA (Q16.16) | pixel × 256 (int16, ±128 px) |
| `theta` | rotation de l'image autour de `vp` | radian (Q16.16) | radian × 65536, 16 bits de poids faible (repli à ±0,5 rad) |
| `div` | dilatation radiale (zoom) autour de `vp` | sans unité (Q16.16) | `div` × 8192 (int16) |
| `vp` | centre de rotation et de dilatation (« point de fuite ») | pixel, constant | (152, 112) en QVGA, (16, 11) en image réduite |

C'est un mouvement **apparent** de l'image. Il mélange la rotation de la caméra, sa translation et la structure de la scène (§ 8).

Attention à l'unité de `theta` dans les journaux : les anciens CSV du salon l'expriment en radian × 256, d'après leur décodeur. Le champ de la trame vaut radian × 65536 (repli à ±0,5 rad). À vérifier côté décodeur du module principal.

---

## 2. Vue d'ensemble du pipeline [État actuel]

```
 caméra OV3660 (QVGA mono8, 320×240)
        │
        ├─► réduction 8×8 → 40×30 ─► flou gaussien 7×7 ─► im_conv_red
        │                                                      │
        │      points de référence réduits (204)  ◄── image précédente
        │                                                      │
        │            ┌─ recherche exhaustive (125 candidats, gain/offset compensés, unicité) ─┤
        │            └─ Gauss-Newton 4×4 (≤ 30 it., arrêt anticipé)                           ┤  → tx, ty, θ, div (échelle 1/8)
        │                                                      │
        │      extraction des points réduits pour la trame suivante
        │
        ├─► flou gaussien 9×9 ─► im_conv ─► gradient L1 ─► img (image de gradient)
        │
        │      tx, ty × 8 ; vp mis à l'échelle QVGA
        │      points de référence pleins (266)  ◄── image précédente
        │                                                      │
        │            └─ Gauss-Newton 4×4 (≤ 30 it.) + indicateurs de qualité ─┤  → tx, ty, θ, div (QVGA)
        │
        │      extraction des 266 points pour la trame suivante (max de gradient par bloc 16×16)
        │
        └─► trame série 0x43 : θ, tx, ty, div, n° d'image, date de capture, qualité + 16 mots d'instrumentation (98 octets, 115200 bauds)
```

Principe général : estimation **dense-éparse** (« direct method »). On ne calcule ni descripteurs ni correspondances. On cherche le mouvement qui rend les pixels de la nouvelle image égaux à ceux mémorisés à des endroits choisis de l'ancienne, **à un gain et un décalage photométriques près**. Le calcul se fait en deux échelles : une estimation approchée sur l'image réduite, puis un raffinement en pleine résolution.

Options de compilation dans `main.cpp` :

| Option | Valeur actuelle | Effet |
|---|---|---|
| `USE_GN_DIAG` | 1 | 1 : Gauss-Newton diagonal + compensation gain/offset ; 0 : ancienne descente par le signe (conservée en repli) |
| `FRAME_V2` | 1 | 1 : trame 0x43 (98 octets) ; 0 : trame 0x42 d'origine (76 octets) |
| `PHOTO_COMP` (`transformation.cpp`) | 1 | 0 désactive la compensation gain/offset (a = 1, b = 0) |
| `GN_FULL` (`transformation.cpp`) | 1 | 1 : système 4×4 complet avec termes croisés ; 0 : Gauss-Newton diagonal d'origine |
| `COST_NORM_BITS` (`transformation.h`) | 16 | format du champ `cost_norm_q8` : Q16, 65536 = 1,0 |

`main.cpp` alloue encore en PSRAM 30 jeux d'images et de points (`N_IMAGES`) que la boucle n'utilise pas : le module ne garde qu'une image de mémoire. Ces tampons serviraient à une estimation multi-références (§ 7.7).

---

## 3. Modèle de mouvement et coût

### 3.1 Coût photométrique de Huber avec gain et décalage

Pour un jeu de paramètres `p = (tx, ty, θ, div)`, chaque point de référence `(x, y, I_ref)` est transformé en `(xw, yw)`. On lit l'image courante par interpolation bilinéaire (précision 1/256 de pixel) et on compare à un modèle d'exposition :

```
I_cur ≈ a · I_ref + b                 (a, b estimés en forme fermée sur les points valides)
e = I_cur(xw, yw) − (a · I_ref + b)
coût(p) = moyenne sur les points valides de  ρ(e)

ρ(e) = e²                       si |e| < δ
     = 2δ|e| − δ²               sinon                  δ = 10 niveaux de gris
```

- `a` est borné à [0,5 ; 2] et `b` à ±80 niveaux. Si la variance de `I_ref` est inférieure à 1 niveau², `a = 1`.
- Les points dont la position transformée sort de l'image (marge de 8 px en image réduite, 16 px en pleine résolution) sont ignorés. Moins de 8 points valides : coût invalide.
- Le coût de Huber limite l'influence des points aberrants (zones qui bougent, reflets, bords).

### 3.2 Pourquoi les points sont pris sur les forts gradients

Un pixel dans une zone uniforme ne contraint pas le mouvement : le coût y est plat. Le code prend donc, par bloc de 16×16 pixels, le pixel de plus fort gradient L1 (|∂x| + |∂y|, calculé sur l'image floutée 9×9). Il en résulte 14 × 19 = **266 points** répartis presque uniformément (y de 0 à 223, x de 0 à 303). Chaque point est stocké sur 32 bits :

```
bits 31..23 : y (9 bits) | 22..14 : x (9 bits) | 13..6 : valeur du pixel (8 bits) | 5..0 : gradient (6 bits, saturé à 63)
```

Sur l'image réduite, les points sont pris sur une grille régulière (un point sur deux, de 0 à 22 en y et de 0 à 32 en x), soit 12 × 17 = **204 points**. Le gradient n'est pas utilisé.

Limite constatée en extérieur : le choix par bloc place aussi des points dans les zones sans contraste (ciel) ; sur certaines images, environ la moitié des points ont un gradient très faible (§ 5.2).

---

## 4. Étapes de l'algorithme [État actuel]

### 4.1 Acquisition

Capture en niveaux de gris `PIXFORMAT_GRAYSCALE`, `FRAMESIZE_QVGA`, deux tampons caméra (`fb_count = 2`). La date de capture `t_capture_ms` est relevée juste après `esp_camera_fb_get()`. La période mesurée entre deux estimations était d'environ **120 ms** (8 Hz) avec l'ancien code **[Mesuré salon]**. Elle est à re-mesurer avec le code actuel.

### 4.2 Prétraitement

- **Réduction** : moyenne de blocs 8×8 → image 40×30.
- **Flou gaussien** : 7×7 (σ = 2) sur l'image réduite, 9×9 (σ = 3) en pleine résolution. Il élargit le bassin de convergence de la descente et réduit le bruit.
- Les filtres ne calculent que la zone valide : la sortie est **décalée d'un demi-noyau** et ses derniers pixels sont à zéro. Ce décalage est le même pour la référence et l'image courante. Il s'annule dans les translations, mais il fixe la place de `vp`.

### 4.3 Estimation approchée sur l'image réduite : recherche exhaustive

`exhaustive_init_ex` évalue le coût de Huber (avec compensation gain/offset, `div` = 0) sur une grille de candidats :

- `theta` ∈ {−0,2 ; −0,1 ; 0 ; +0,1 ; +0,2} rad,
- `tx`, `ty` ∈ {−4, −2, 0, +2, +4} px de l'image réduite.

Soit 5 × 5 × 5 = **125 candidats**, en n'utilisant qu'un point de référence sur deux. Le meilleur sert de point de départ.

**Unicité (`uniq_q8`)** : rapport (Q8) entre le coût du meilleur candidat « distinct » (autre angle, ou translation éloignée d'au moins 2 pas de grille) et le meilleur coût. Une valeur proche de 256 (rapport 1) signale une grille ambiguë (texture répétitive, bords parallèles).

**Conséquence importante :** le pas de 2 px sur l'image réduite vaut **16 px en QVGA**, et 0,1 rad vaut environ 20 px au bord de l'image. Une erreur d'une case de la grille produit un saut de ±16 px.

### 4.4 Raffinement : Gauss-Newton

`optim_gn_diag_q16` (≤ 30 itérations à chaque échelle ; le nom date de la version diagonale). À chaque itération, on accumule sur tous les points valides, en 32 bits :

```
g_i  = Σ ψ(e) · J_i                  (ψ : Huber, résidu e compensé en gain/offset)
H_ij = Σ w(e) · J_i · J_j             (poids de Huber approchés par des puissances de 2)
```

- Jacobienne : gradient d'image par différence finie sur le pixel entier, et dérivées géométriques en pixels : `J0 = Ix`, `J1 = Iy`, `J2 = LEVER·∂/∂θ`, `J3 = LEVER·∂/∂div`. `LEVER` vaut 128 px en QVGA (`lever_sh = 7`) et 16 px en image réduite (`lever_sh = 4`) : les quatre pas sont ainsi homogènes (en pixels).
- **`GN_FULL = 1` (actuel)** : on accumule aussi les 6 termes croisés (`hx`), et on résout le système 4×4 `(H + amortissement)·d = 256·g` par décomposition LDLᵗ en `float`, une fois par itération. Amortissement : `H_ii + H_MIN + (H_ii + H_MIN)/64` sur la diagonale, avec `H_MIN = 256` (évite la division par zéro et gèle un paramètre sans texture). Si la matrice n'est pas définie positive, l'itération se replie sur la résolution diagonale. `fp-contract=off` évite la fusion multiplication-addition, pour que la carte et le PC calculent pareil.
- **Repli diagonal** (`GN_FULL = 0`, ou matrice non définie positive) : `pas_i = − g_i / (H_ii + H_MIN)`, multiplié par 3/4.
- Pas borné : `MAX_STEP` = 4 px (`tx`, `ty`), 6 px (θ'), 3 px (div').
- Arrêt anticipé quand les pas `tx`, `ty` et `θ'` sont tous sous 1/32 px.
- Les paramètres `a` et `b` sont recalculés à chaque itération (valeurs de l'itération précédente pour le pas courant ; une passe préliminaire les initialise).
- Un passage final calcule les indicateurs de qualité (§ 4.7) pour l'image pleine résolution uniquement.

L'ancienne descente par le signe reste disponible (`USE_GN_DIAG = 0`) avec ses corrections : `alpha` en Q15 (plus de débordement `int32`) et sens de la mise à jour (`p -= pas` quand `g > 0`).

**Pourquoi le 4×4 [Mesuré banc]** : la diagonale ignore le couplage entre `tx`, `ty` et `div` (corrélation 0,94 sur la paire 40×30 de l'horizon incliné, § 5.2) et oscille ou diverge quand l'horizon est incliné. Le 4×4 corrige cela sur le banc. Son coût de calcul sur l'ESP32 n'est pas mesuré.

### 4.5 Passage à l'échelle supérieure

`tx` et `ty` sont multipliés par 8, `vp` est recalculé en QVGA, `theta` et `div` sont inchangés. La descente se poursuit sur l'image pleine, avec les 266 points.

### 4.6 Préparation de la trame suivante

Une fois l'image courante traitée, ses points sont extraits (204 réduits, 266 pleins) et deviennent la référence de l'image suivante. Le module ne garde donc qu'**une image de mémoire**.

### 4.7 Trame envoyée au module principal

Trame 0x43 (`FRAME_V2 = 1`), 98 octets : synchro `AA 55 CC 33`, format `0x43`, puis (petit-boutiste) :

| Champ | Taille | Contenu |
|---|---|---|
| `theta` | 2 | radian × 65536, 16 bits de poids faible (repli à ±0,5 rad) |
| `tx`, `ty` | 2 + 2 | pixel × 256 (±128 px) |
| `frame_id` | 2 | numéro d'image, 16 bits (détection des images perdues) |
| `t_capture` | 4 | `millis()` à la fin de la capture |
| `div` | 2 | `div` × 8192 |
| `flags` | 1 | bit 0 : convergé (pas < 1/32 px) ; bit 1 : moins de 24 points valides |
| `n_iter` | 1 | itérations effectuées à l'échelle pleine |
| `uniq_q8` | 2 | unicité de la grille (256 = rapport 1) |
| `cost_norm_q8` | 2 | coût normalisé (**voir attention ci-dessous**) |
| `gain_q8` | 2 | gain photométrique `a` (256 = 1) |
| `h_tx`, `h_ty` | 2 + 2 | Σ J² divisé par 1024 : texture disponible, saturé à 65535 |
| `n_valid` | 2 | points valides à la dernière itération |
| logs | 64 | 16 mots int32 d'instrumentation (horodatages `millis()`) |
| checksum | 1 | XOR de tous les octets précédents |

Non transmis : le décalage `b` (`offset_q4`, calculé), `cam_param` (`aec_value`, `agc_gain`, `ae_level`, calculé), la durée de traitement.

**`cost_norm_q8` (format Q16)** : rapport entre le coût de Huber moyen et la variance des pixels de référence, en Q`COST_NORM_BITS` (65536 = 1,0). Le nom du champ est conservé ; le décodeur divise par 65536 (`COST_NORM_BITS = 16`). La formule précédente avait un facteur `n` (≈ 200 à 260 points) en trop (contrôle : 1342 mesuré au lieu de 5,3) et le format Q8 aurait arrondi les bonnes images à ≈ 0. Le champ de 16 bits sature à 65535, soit un rapport de 1. Les seuils de rejet sont à calibrer sur le banc (§ 6.3, E2).

Ni `cost` ni la durée de traitement ne figurent dans les anciens `logs_vision.csv` (trame 0x42) : voir § 9.2.

---

## 5. Limites constatées

### 5.1 Essai du salon avec l'ancien code [Mesuré salon]

Essai : avion déplacé à la main à 1–2 m du sol dans un salon. Caméra, gyroscope, accéléromètre, magnétomètre et baromètre solidaires. Analyse avec `navychop_hybrid.py`. Ces mesures concernent la **version précédente du code** (descente par le signe avec débordement de `alpha`, sans compensation photométrique) :

- Seulement environ 25 % des mesures de `tx`, 24 % de `ty` et 44 % de `theta` concordaient avec le gyroscope en mouvement. Environ 4 % des images étaient perdues (17 sur 398) et la date de réception avait une gigue d'environ 32 ms RMS.
- La vision était en retard d'environ **160 ms** sur le gyroscope (à re-mesurer à chaque modification de l'algorithme).
- Focale : le canal `ty` suit la rotation autour de l'axe x de l'IMU avec un gain de −281 px/rad, soit une focale d'environ 281 px et un champ horizontal d'environ 59°. `theta` suit l'axe z avec un gain de −283 en rad × 256 (théorie : 256). `tx` n'avait pas pu être identifié (corrélation 0,37) : il faut une rotation autour de cet axe.
- Valeurs répétées : `tx` et `ty` retombaient sur ±1,56 et ±0,71 px, ainsi que sur ces valeurs décalées de ±14,4 / 15,3 / 17,6 / 30,4 px.
- **Cause [Corrigé]** : dans `optim_huber_grad_q16`, `alpha_q16 * 58982` débordait en `int32` dès la première itération et le sens de la mise à jour était compensé par ce signe négatif. La descente bougeait au total de moins d'un pas initial. Les sauts de ±14,4 / 15,3 / 17,6 px correspondaient à la grille exhaustive trop grossière (pas de 16 px en QVGA).

Ce bilan est à refaire avec le code actuel (même protocole, avec le gyroscope), en particulier pour `tx`, le retard et le taux d'estimations exploitables.

### 5.2 Essais avec le banc d'étude sur images réelles [Mesuré banc]

Banc : `etude_vision.py` (§ 9.3). Il rejoue le code sur des séquences PNG brutes, compare chaque paire à une référence indépendante (points de Shi-Tomasi, flot de Lucas-Kanade pyramidal et RANSAC d'OpenCV) et classe chaque échec. Cette référence n'est pas une vérité : quand OpenCV n'a pas assez d'appuis, la paire est « non jugée ».

- **Intérieur, mouvements sur les trois axes** : le recalage est visuellement bon et proche de la référence OpenCV, sauf quand le flou de bougé est trop important (constat de l'utilisateur sur ses séries).
- **Extérieur, horizon marqué et incliné** : la descente diagonale oscille et diverge de temps en temps (coût qui augmente). Cause : couplage `tx`/`ty`/`div`. Sur la paire d'images fournie (img_00133/134), le Gauss-Newton complet 4×4 (E9, maintenant dans le code) converge en 5 itérations au lieu de 30 au niveau réduit, et l'erreur après ce niveau passe de 5,2 à 1,6 px. Sur des scènes synthétiques à horizon incliné, la réussite passe de 48 % à 95 %.
- **Extérieur, lot de 270 paires** (avec le Gauss-Newton 4×4) : 83,9 % de réussite parmi les paires jugées. Sur les autres paires, 53 sont « référence non fiable » et 17 « pas de minimum stable près de la référence ». Une comparaison sans le 4×4 reste à faire sur ce lot.
- **Séquence extérieure longue (271 images, indices 0 à 278, 8 sauts de 1 image)**, analysée avec la descente diagonale (avant le passage au 4×4) :
  - Le suivi image à image coïncide avec OpenCV là où celui-ci est fiable (écart médian 0,5 px), mais 66 images sur 271 sont « difficiles » : OpenCV ne trouve plus d'appuis, avec des mouvements de 30 à 85 px entre images (96 pas dépassent 25 px) et des zones de ciel ou de flou.
  - Sur ces images, le coût normalisé reste bas (0,02 à 0,05 sur l'échelle corrigée), comme sur les bonnes, alors que l'écart à OpenCV atteint 20 à 50 px par endroits (images 161, 190, 195, 210). **Le coût ne détecte pas ces échecs.**
  - Rotation cumulée entre les images 34 et 278 (deux images qui voient la même scène) : environ 99° image à image contre 8,5° en tangage, 4,7° en lacet et −0,9° en roulis par recalage direct (coût 0,010, 59 inliers OpenCV). La dérive est d'environ 1,4 à 1,7° par image difficile traversée.
  - Estimation multi-références (§ 7.7), 78 fermetures validées : erreur RMS de 64° (référence à 1 image) à 50° (1, 5, 10 et 50 images), soit environ −20 à −25 %. Le gain est net sur les passages difficiles courts (médiane 23° → 5,5° pour 10 à 24 images difficiles) et faible sur les longs passages, où les mouvements de 50 px par image ne laissent aucun recouvrement avec les références à 5, 10 ou 50 images.

---

## 6. Évolutions

### 6.1 Ce que montraient les simulations (avant implémentation) [Simulé]

Méthode : simulation en flottant du pipeline à deux échelles, sur des textures synthétiques. Les mouvements imposés sont les **rotations réellement mesurées par le gyroscope dans les logs du salon**, converties en pixels avec f ≈ 281 px. Scripts : `sim_descent.py`, `sim_pipeline.py`, `sim_hard.py`, `sim_hard2.py`, `sim_final.py`. Ces résultats donnent des ordres de grandeur et un classement, pas des performances.

| Constat | Valeur |
|---|---|
| Amplitude du mouvement image à absorber (main, salon) | médiane 5 px/image, 90 % < 14 px, 99 % < 29 px, maximum 47 px ; rotation θ : 99 % < 0,106 rad (≈ 21 px au bord) |
| Prédire le mouvement avec la trame précédente | erreur médiane 5,1 px, soit 0,96 × l'amplitude : **inutilisable** pour des mouvements de main à 8 Hz (à revérifier sur des vols) |
| Scène texturée, photométrie stable | descente par le signe corrigée : 100 % |
| Scène difficile (grandes zones unies, flou de bougé, gain 0,8–1,25 et décalage ±8 niveaux entre images) | ancien code avec bug (émulé) : 3 % ; code corrigé : 32 % ; Gauss-Newton diagonal : 48 % ; Gauss-Newton + compensation gain/offset : **100 %** |
| Écart de gain entre deux images (×1,05 / ×1,1 / ×1,2) | code corrigé : 100 / 8 / 0 % ; Gauss-Newton : 100 / 77 / 0 % ; avec compensation : 100 / 100 / 100 % |
| Grille plus fine (pas 1 px), 3 candidats testés en parallèle | aucun gain (48–49 % contre 48 %) |
| Sélection des points par seuil de gradient | aucun gain (47 % contre 48 %) |
| Rejet des mesures par coût final normalisé (config. qui échoue encore) | précision 92 % en gardant la moitié des mesures, contre 47 % sans rejet |

Limite : l'écart de gain/offset entre images était **une hypothèse de la simulation**. Le comportement réel de l'exposition automatique reste à mesurer avec `gain_q8` (E1, E2). Le dernier constat (rejet par le coût) n'est **pas confirmé en extérieur** : sur la séquence longue, le coût ne sépare pas les bonnes estimations des mauvaises (§ 5.2).

### 6.2 Feuille de route et état

| # | Évolution | Effet attendu / constaté | Statut |
|---|---|---|---|
| E0 | Corriger `alpha_q16` (Q15) et le sens de mise à jour | 3 % → 32 % (scène difficile, simulé) | **Fait** (`transformation.cpp`) ; ancienne descente conservée en repli |
| E1 | Compensation photométrique gain + offset | 32–48 % → 100 % si l'exposition varie ≥ 10 % (simulé) | **Fait** (`photo_fit`, `PHOTO_COMP`) ; gain réel à mesurer avec `gain_q8` |
| E2 | Indicateurs de qualité et trame étendue | rejet des mesures fausses, covariance | **Fait** (trame 0x43, `cost_norm_q8` corrigé par E10) ; seuils à calibrer, indicateur insuffisant seul en extérieur (E11) |
| E3 | Gauss-Newton, 32 bits, arrêt anticipé | +16 points ; moins d'itérations | **Fait** (`optim_gn_diag_q16`) ; temps carte non mesuré |
| E4 | Réduire la période d'image (profilage, objectif < 100 ms) | mouvement par image réduit d'autant | À mesurer (les 11 horodatages sont dans la trame) |
| E5 | Réglage de la caméra (exposition, gain, scintillement) | moins de flou, photométrie stable | À mesurer ; transmettre `cam_param` |
| E6 | Géométrie : centre de rotation = point principal, obturateur roulant | supprime un biais systématique | Exploratoire ; le banc mesure cisaillement et résidu par ligne |
| E7 | Datation sans liaison descendante | supprime la gigue de 32 ms | **Fait en partie** : `frame_id` et `t_capture` dans la trame ; durée de traitement non transmise |
| E8 | Banc de validation sur images réelles | confirme ou infirme tout ce qui précède | **Fait** (§ 9.3) |
| E9 | Gauss-Newton complet 4×4 (termes croisés) | horizon incliné : 48 → 95 % (simulé) ; 5 au lieu de 30 itérations (paire réelle) | **Fait** (`GN_FULL = 1`) ; temps et `float` sur la carte à mesurer |
| E10 | Correction de `cost_norm_q8` (Q16) | échelle conforme à `transformation.h` | **Fait** (`COST_NORM_BITS = 16`) ; décodeur à adapter (÷ 65536) |
| E11 | Porte de rejet fiable en extérieur | détecter les échecs que le coût ne voit pas | À concevoir (§ 7.3, § 7.7) |
| E12 | Redistribuer les points hors du ciel | ~50 % de points à faible gradient sur certaines images | Piste, non testée |
| E13 | Estimation multi-références / images clés | −20 à −25 % de dérive d'orientation (séquence réelle) | Piste ; étudiée sur le banc (§ 7.7) |

**Écartés (aucun gain en simulation) :** grille plus fine, multi-hypothèses, sélection des points par gradient, prédiction par la trame précédente. Un niveau supplémentaire 1/16 (20×15) serait à reconsidérer : sur la séquence extérieure longue, 96 pas sur 270 dépassent 25 px par image et certains atteignent 85 px, au-delà de la portée de la grille (±32 px en QVGA).

### 6.3 Détail

**E1 : compensation photométrique gain + offset [État actuel]**

On modélise `I_cur ≈ a · I_ref + b` avec `a` et `b` estimés en forme fermée sur les points valides (§ 3.1) :

```
n, Sp = Σ I_ref, Spp = Σ I_ref², Sc = Σ I_cur, Spc = Σ I_ref · I_cur      (points valides, I_cur en Q4)
a = (n·Spc − Sp·Sc) / (n·Spp − Sp²)        borné à [0,5 ; 2]
b = (Sc − a·Sp) / n                         borné à ±80 niveaux
```

- La jacobienne néglige la dépendance de `a` et `b` aux paramètres.
- Sommes en 32 bits ; la division finale en `int64`, une fois par itération.
- Le gain `a` estimé est un indicateur de variation d'exposition (champ `gain_q8`).

**E2 : indicateurs de qualité [État actuel, avec réserves]**

| Champ | Rôle | Réserve |
|---|---|---|
| `cost_norm_q8` | coût moyen / variance des `I_ref` (Q16) | ne détecte pas les échecs en extérieur (§ 5.2) ; seuil à calibrer |
| `n_valid`, `n_iter`, `flags` | non-convergence, sortie d'image | utile ; les seuils (80 points) viennent du banc |
| `h_tx`, `h_ty` | texture, covariance de la translation | à calibrer |
| `uniq_q8` | ambiguïté de la grille | à calibrer en extérieur |
| `gain_q8` | variation d'exposition | `b` non transmis |

Les seuils de rejet restent à calibrer sur le banc (synthèse par groupe, § 9.3).

**E9 : Gauss-Newton complet 4×4 [État actuel]**

Voir § 4.4. Les 6 termes croisés `H_ij` sont accumulés en plus (6 produits par point) ; la décomposition LDLᵗ en `float` coûte une fois par itération. `#define GN_FULL 1` dans `transformation.cpp` ; passer à 0 pour retrouver la version diagonale. À mesurer sur la carte : le temps par itération et l'arithmétique `float`. Le banc reproduit ce calcul bit à bit sur PC (option `--gn4`).

**E10 : `cost_norm_q8` corrigé [État actuel]**

```c
#define COST_NORM_BITS 16                 /* transformation.h ; Q16 : 65536 = coût moyen égal à la variance de la référence */
int64_t cn = (((int64_t)a.cost * n) << (COST_NORM_BITS - 8)) / 4 / v;
```

Le champ garde son nom, mais le décodeur doit diviser par `65536` (et non `256`).

**E4, E5, E6, E7 :** voir la version précédente du document pour la motivation ; l'état actuel est dans le tableau ci-dessus. Pour E5, les essais en salon sont sous éclairage secteur : choisir un temps d'exposition multiple de 10 ms pour éviter les bandes de scintillement. Le banc mesure la périodicité des bandes d'une paire à l'autre et en déduit un temps de ligne (hypothèse : scintillement à 100 Hz).

---

## 7. Intégration dans le système hybridé

### 7.1 Ce que la vision apporte par rapport au gyroscope

Le mouvement image mesuré est la somme de deux contributions :

```
(tx, ty, θ)_mesuré  =  A · φ           +   flux de translation
                       (rotation caméra)   (vitesse / profondeur)
```

- Pour une **rotation caméra** φ (rad), le déplacement image vaut environ `f · φ` pour les axes perpendiculaires à l'axe optique, avec `f ≈ 281 px`. La rotation autour de l'axe optique donne `θ ≈ φ`. Cette partie est déjà connue par le gyroscope : elle est **redondante**, et sert à calibrer et à valider.
- La **translation** de la caméra donne un déplacement image proportionnel à `v / Z` (vitesse divisée par la distance à la scène). C'est la seule information **nouvelle** de la vision pour la vitesse.
- La **dilatation** `div` est liée à `v_axiale / Z` (temps avant contact). Elle est maintenant transmise.
- Inversement, la vision peut **corriger la dérive de cap** du gyroscope : le BNO085 (GRV) donne roll et pitch sans dérive, mais le cap dérive. Viser un horizon lointain avec la caméra fixe une référence de cap. C'est l'objectif poursuivi en § 7.7.

Il faut dérotater : retirer la contribution du gyroscope, puis exploiter le résidu.

### 7.2 Chaîne de traitement côté module principal [Proposé]

```
trame vision (tx, ty, θ, div, qualité, frame_id, t_capture)
   │
   ├─ 1. datation : t_capture (trame 0x43) corrigée du décalage d'horloge ; τ_vision ≈ 160 ms à re-mesurer
   ├─ 2. rotation gyroscope φ entre t_capture − T et t_capture     (interpolation des quaternions)
   ├─ 3. dérotation : r = y − A · φ        (A : gains et axes identifiés, § 7.5)
   ├─ 4. porte de validité (§ 7.3)
   └─ 5. mise à jour du filtre : r → mesure de vitesse / profondeur (§ 7.4)
```

Les étapes 1 à 3 sont réalisées dans `navychop_hybrid.py` (recalage des dates, estimation du retard, ajustement robuste des gains) et peuvent être reprises dans le code embarqué. Le `frame_id` sur 16 bits permet de détecter les images perdues et de borner l'intervalle de rotation à intégrer.

### 7.3 Porte de validité

Une mesure est rejetée si l'une de ces conditions est vraie :

- valeur **répétée** (même valeur à 1e-6 près au moins 3 fois et |v| > 0,5) : signature d'une estimation non convergée (signature de l'ancien code ; devrait disparaître) ;
- résidu `|r| > 3 σ` après dérotation (σ robuste par canal, estimé à partir de la médiane des écarts) : **le critère le plus fiable en extérieur**, car il compare à une prédiction indépendante (gyroscope) ;
- qualité faible : `n_valid` < 80 ou `flags` bit 1 ; `h_tx` ou `h_ty` sous un seuil (peu de texture) ; `uniq_q8` proche de 256 ; coût normalisé (échelle corrigée) élevé ;
- rotation gyroscope trop forte entre deux images (flou de bougé, sortie de la zone de capture) : seuil à mesurer en fonction de la vitesse de rotation ;
- image perdue (`frame_id` non consécutif) : la rotation gyroscope doit couvrir l'intervalle réel.

Sur la séquence extérieure longue (§ 5.2), le coût normalisé seul ne suffit pas : il reste bas sur des estimations fausses de 20 à 50 px. Le rejet doit s'appuyer sur la cohérence avec le gyroscope ou avec plusieurs références.

### 7.4 Modèle de mesure pour un filtre (ESKF/EKF) [Proposé]

On suppose ici une caméra regardant vers le bas, au-dessus d'un sol à peu près plan. L'orientation réelle de la caméra sur l'avion est à renseigner.

```
flux_xy (px)  ≈  − f · dt · (R_cam←corps · v_corps)_xy / Z
Z             =  altitude sol / cos(inclinaison)        (baromètre + attitude)
```

- **État** : attitude (déjà issue du GRV hybridé avec le magnétomètre), vitesse (3), position, biais accéléromètre.
- **Prédiction** : accéléromètre et gyroscope à 25 Hz.
- **Correction vision** : mesure `flux_xy` de covariance `σ²` (fonction de `h_tx`, `h_ty` et de la qualité), avec rejet par test de l'innovation (χ²).
- **Correction baromètre** : altitude et vitesse verticale, ce qui fournit `Z`.
- **Retard** : la mesure arrive environ 160 ms après la capture. Garder un historique des états (environ 13 échantillons à 25 Hz), appliquer la correction à l'état daté de `t_capture`, puis repropager jusqu'à l'instant courant.
- **GPS** : en extérieur, mesure de position et de vitesse absolues. La vision comble les trous et améliore la vitesse à courte échelle.
- **Asservissement d'attitude** : ne pas le boucler sur la vision. La rotation vient du gyroscope et du magnétomètre, la vision n'intervient que sur vitesse et position.

**Résolution en vitesse (ordre de grandeur, à vérifier) :** `δv ≈ σ_flux · Z / (f · dt)`. Avec σ_flux = 0,3 px, f = 281 px, dt = 0,12 s : δv ≈ 0,02 m/s à Z = 2 m et ≈ 0,27 m/s à Z = 30 m. Plus l'avion vole haut, moins la vision est informative.

**Capture :** à 15 m/s et Z = 30 m, le flux est d'environ 0,5 rad/s soit 140 px/s, donc environ 17 px par image de 120 ms. La séquence extérieure longue montre des mouvements bien plus grands (jusqu'à 85 px par image) qui dépassent la portée de la grille (±32 px). Comme aucune donnée ne peut être envoyée à la caméra, la marge se gagne en réduisant la période d'image (E4).

### 7.5 Calibration vision ↔ inertiel

À chaque modification de l'algorithme ou du montage de la caméra, lancer :

```
python navychop_hybrid.py DOSSIER_CSV --out sortie
```

À reporter dans le code embarqué à partir de `hybrid_report.json` :

| Valeur du rapport | Usage |
|---|---|
| `retard_vision_vs_gyro_s` | décalage de datation τ |
| `axe_IMU_par_canal`, `gain_par_canal_*` | matrice A (axes et gains de dérotation) |
| `sigma_residu_robuste`, `seuil_aberration` | bruit de mesure et seuils de rejet |
| `taux_canal_utilisable_pct_images_en_mouvement` | indicateur de santé de l'estimateur |
| `periode_vision_s`, `images_perdues_estimees` | gestion des trames manquantes |

Les rapports existants datent de l'ancien code. À refaire avec les trames 0x43 (le décodeur doit lire les nouveaux champs).

Procédure d'essai conseillée :

1. rotation pure autour de chacun des trois axes (identifie les gains, en particulier `tx`) ;
2. translation pure à vitesse et hauteur connues (valide le modèle `v / Z`) ;
3. mouvement libre à la main (taux d'estimations exploitables avant / après chaque amélioration du § 6) ;
4. séquence PNG brute de quelques minutes avec les attitudes du BNO085 enregistrées en parallèle, pour valider l'hybridation du cap (§ 7.7).

### 7.6 Interface proposée entre les deux modules

| Sens | Champ | Rôle | État |
|---|---|---|---|
| vision → principal | `tx`, `ty`, `θ`, `div` | mouvement image | transmis (0x43) |
| vision → principal | `n_valid`, `n_iter`, `flags`, `h_tx`, `h_ty`, `uniq_q8` | qualité, rejet, covariance | transmis |
| vision → principal | coût normalisé | qualité | transmis (Q16, ÷ 65536) |
| vision → principal | `gain_q8` | diagnostic photométrique | transmis ; `b` et `cam_param` non transmis |
| vision → principal | `frame_id`, `t_capture` | datation, détection des pertes | transmis ; durée de traitement non transmise |

La liaison descendante vers l'ESP32-CAM n'existe pas (plus de port série disponible) : toute l'information circule dans le sens vision → principal.

### 7.7 Estimation d'orientation sur plusieurs minutes : multi-références [Proposé, étudié sur le banc]

**Objectif visé :** voler jusqu'à 1 km environ à 10 m/s sans GPS (1 à 2 minutes), avec une erreur finale de position d'environ 50 m (10 m en moyenne).

**Budget d'erreur (ordres de grandeur, non mesurés en vol).** 50 m à 1 km, c'est 5 % de la distance, soit environ 3° d'erreur de cap (0,6° pour 10 m en moyenne). À f ≈ 281 px, 1 px vaut environ 0,2°. Avec 1 px d'erreur par estimation et environ 1 200 images en 2 minutes (hypothèse de 10 images/s) :

- chaîner des estimations image à image : 0,2° × √1200 ≈ 7° ;
- chaîner des références espacées de 50 images, avec une estimation directe par référence : 0,2° × √24 ≈ 1°.

Avec 5 px d'erreur par estimation, ces valeurs sont multipliées par 5. Le gain vient de **réduire le nombre de sauts de référence**, pas de moyenner plus d'estimations.

**Estimateur étudié (banc `etude_multiref.py`).** L'orientation est une rotation 3×3. Chaque référence candidate (retards 1, 5, 10, 50 images) donne une estimation indépendante vers l'image courante, initialisée par l'historique (pas de grille pour les références anciennes, seuls leurs points sont mémorisés). La fusion se fait par médiane avec rejet des désaccords (> 1°) puis moyenne pondérée par la qualité. Le banc évalue la dérive par fermeture : image tardive recalée directement sur une image ancienne qui voit la même scène.

**Résultat sur la séquence réelle (§ 5.2).** Gain de −20 à −25 % de dérive RMS, sans suppression. Le coût de calcul passe de 19 700 à 27 400 évaluations de points par image (+39 %). L'erreur est dominée par les passages où l'estimation image à image échoue sans que le coût le signale, et où les références lointaines n'ont pas de recouvrement.

**Pistes pour atteindre l'objectif :**

1. une **banque d'images clés** choisies sur leur qualité (netteté, texture, hors ciel), avec prédiction du champ de vue pour ne garder que les références encore visibles (approche de DSO et SVO) ;
2. un **filtre d'erreur sur rotation** (ESKF/MEKF) avec le gyroscope et les angles absolus roll/pitch du BNO085 en prédiction, et des mesures visuelles **relatives** entre poses clonées (clonage stochastique, MSCKF). Le test d'innovation rejette les échecs que le coût ne voit pas ;
3. l'estimation du **lacet** par la vision (horizon lointain), puisque le BNO085 ne le donne pas sans dérive ;
4. une cadence d'image plus élevée : elle réduit le mouvement par image et rend les références à 5 à 50 images exploitables.

Aucune garantie de précision n'est démontrée à ce stade : il manque une séquence de vol de plusieurs minutes avec la cadence réelle, l'altitude de croisière et l'attitude du BNO085.

---

## 8. Hypothèses et domaine de validité

- **Scène texturée** : les points sont pris sur les forts gradients, mais une scène sans texture (ciel uniforme, mur lisse) rend l'estimation indéterminée. `h_tx`, `h_ty` et `n_valid` doivent le détecter. Un horizon seul laisse en plus une ambiguïté le long de sa direction.
- **Scène rigide et à peu près plane** pour le modèle `v / Z`. Un sol très accidenté ou des objets proches violent cette hypothèse.
- **Éclairage stable** : la compensation gain/offset absorbe un changement d'exposition global ; elle ne corrige ni une courbe tonale non linéaire, ni des bandes de scintillement, ni un flou différent entre les deux images.
- **Mouvement par image borné** : la grille exhaustive couvre ±32 px (±4 px sur l'image réduite) et la descente affine ensuite ; au-delà, l'estimation échoue. Sur les logs du salon, 99 % des images restent sous 29 px ; sur la séquence extérieure longue, 96 pas sur 270 dépassent 25 px et le maximum atteint environ 85 px.
- **Flou de bougé** à fort mouvement : principale cause d'échec en intérieur ; à surveiller avec le temps d'exposition.
- **Rotation pure** pour l'estimation d'orientation (§ 7.7) : la parallaxe n'est pas modélisée, ce qui devient limitant à basse altitude.
- **Le GPS n'est pas pris en compte** dans les essais actuels (intérieur) ; la séquence extérieure n'a pas de vérité terrain externe, seulement des fermetures entre images.

---

## 9. Annexes

### 9.1 Fichiers sources

| Fichier | Rôle |
|---|---|
| `main.cpp` (vision) | boucle principale, enchaînement réduit → plein, trame 0x42 ou 0x43 |
| `image_process.cpp/.h` | réduction, flous gaussiens 7×7 et 9×9 (le 15×15 est conservé), gradient, extraction des points, envoi de debug |
| `transformation.cpp/.h` | transformation de points, coût de Huber compensé, recherche exhaustive et unicité, descente Gauss-Newton diagonale, ancienne descente par le signe, indicateurs de qualité |
| `gaussian_dual_core.cpp/.h` | filtre gaussien 15×15 réparti sur les deux cœurs (non utilisé dans la boucle actuelle) |

### 9.2 Colonnes de `logs_vision.csv`

Anciennes colonnes (trame 0x42) : `t` (date de réception, s), `theta` (**rad × 256** selon l'ancien décodeur), `tx`, `ty` (pixels QVGA), `div` (0), `cost` (vide).

Avec la trame 0x43, ajouter au décodeur : `frame_id`, `t_capture`, `div`, `flags`, `n_iter`, `uniq_q8`, `cost_norm_q8`, `gain_q8`, `h_tx`, `h_ty`, `n_valid` (§ 4.7), et vérifier l'unité de `theta` (radian × 65536 dans la trame).

### 9.3 Outils associés

- `etude_vision/` (banc d'étude Python, `etude_vision_navychop.zip`) :
  - `vision_core.py` : portage entier de `main.cpp`, `image_process.cpp` et `transformation.cpp`. Comparaison bit à bit avec le C++ compilé sur PC : aucune différence sur des séquences synthétiques, en Gauss-Newton, en descente par le signe, avec et sans 4×4 ;
  - `etude_vision.py` : interface animée (descentes, surfaces de coût, recherches exhaustives), mode `--batch` (CSV, synthèse par condition, indicateurs internes par groupe), option `--gn4` ;
  - `vision_diag.py` : référence OpenCV, flou, histogramme, photométrie après recalage, bandes (rolling shutter), analyse non rigide, catégories de verdict (OK, échec d'initialisation, de descente réduite, de descente pleine résolution, coût qui préfère une mauvaise position, pas de minimum stable, référence non fiable) ;
  - `etude_multiref.py` et `etude_ext.py` : multi-références (§ 7.7) et séquence longue par fermeture ;
  - `verif_cpp.py` : compilation de vos sources avec des bouchons Arduino pour comparer à la trame 0x43.
  Les seuils de signalement du banc sont des valeurs de départ non calibrées sur vos images.
- `navychop_hybrid.py` : recalage des dates, estimation du retard et des gains, détection des mesures aberrantes, rapport JSON et figures.
- `proposition_gn_diag.cpp` : version initiale de la descente Gauss-Newton diagonale (intégrée à `transformation.cpp`).
- `sim_descent.py` et `simulations_estimateur.zip` : simulations du pipeline à deux échelles avec les mouvements issus du gyroscope des logs (§ 6.1).
