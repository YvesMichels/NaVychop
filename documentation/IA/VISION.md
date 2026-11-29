# Estimation de mouvement par vision — fonctionnement et intégration dans l'hybridation multi-capteurs

Projet Navychop — module vision (ESP32-CAM, caméra OV3660, mono8 QVGA 320×240)
Version du 2026-11-23, mise à jour avec les évolutions sans liaison descendante vers la caméra. Basé sur la lecture de `main.cpp` (vision), `image_process.cpp/.h`, `transformation.cpp/.h` et sur l'analyse des logs du salon (`logs_*.csv`) avec `navychop_hybrid.py`.

Légende : **[État actuel]** = ce que fait le code aujourd'hui ; **[Mesuré]** = constaté sur les logs du salon ; **[Proposé]** = piste non encore implémentée ni validée sur la carte.

---

## 1. Ce que le module mesure

Entre deux images successives, le module estime la transformation 2D qui amène l'image précédente (référence) sur l'image courante :

```
q = vp + (1 + div) · R(θ) · (p − vp) + t          p : pixel de l'image de référence
                                                   q : position correspondante dans l'image courante
```

| Paramètre | Signification | Unité dans le code | Unité dans la trame / CSV |
|---|---|---|---|
| `tx`, `ty` | translation de l'image | pixel QVGA (Q16.16) | pixels (int16 en Q8, soit px × 256) |
| `theta` | rotation de l'image autour de `vp` | radian (Q16.16) | radian × 256 (voir § 4.7) |
| `div` | dilatation radiale (zoom) autour de `vp` | sans unité (Q16.16) | **non transmis** |
| `vp` | centre de rotation et de dilatation (« point de fuite ») | pixel, constant | (152, 112) en QVGA, (16, 11) en image réduite |

C'est un mouvement **apparent** de l'image. Il mélange la rotation de la caméra, sa translation et la structure de la scène (voir § 8).

---

## 2. Vue d'ensemble du pipeline [État actuel]

```
 caméra OV3660 (QVGA mono8, 320×240)
        │
        ├─► réduction 8×8 → 40×30 ─► flou gaussien 7×7 ─► im_conv_red
        │                                                      │
        │      points de référence réduits (204)  ◄── image précédente
        │                                                      │
        │            ┌─ recherche exhaustive (125 candidats) ──┤
        │            └─ descente de gradient Huber (25 it.)  ──┤  → tx, ty, θ, div (échelle 1/8)
        │                                                      │
        │      extraction des points réduits pour la trame suivante
        │
        ├─► flou gaussien 9×9 ─► im_conv ─► gradient L1 ─► img (image de gradient)
        │
        │      tx, ty × 8 ; vp mis à l'échelle QVGA
        │      points de référence pleins (266)  ◄── image précédente
        │                                                      │
        │            └─ descente de gradient Huber (25 it.)  ──┤  → tx, ty, θ, div (QVGA)
        │
        │      extraction des 266 points pour la trame suivante (max de gradient par bloc 16×16)
        │
        └─► trame série : θ, tx, ty + 16 mots d'instrumentation (76 octets, 115200 bauds)
```

Principe général : estimation **dense-éparse** (« direct method »). On ne calcule ni descripteurs ni correspondances. On cherche le mouvement qui rend les pixels de la nouvelle image égaux à ceux mémorisés à des endroits choisis de l'ancienne. Le calcul se fait en deux échelles : une estimation approchée sur l'image réduite, puis un raffinement en pleine résolution.

---

## 3. Modèle de mouvement et coût

### 3.1 Coût photométrique de Huber

Pour un jeu de paramètres `p = (tx, ty, θ, div)`, chaque point de référence `(x, y, I_ref)` est transformé en `(xw, yw)`. On lit l'image courante par interpolation bilinéaire (précision 1/256 de pixel) et on forme l'erreur :

```
e = I_cur(xw, yw) − I_ref
coût(p) = moyenne sur les points valides de  ρ(e)

ρ(e) = e²                       si |e| < δ
     = 2δ|e| − δ²               sinon                  δ = 10 niveaux de gris
```

Les points dont la position transformée sort de l'image (marge de 8 ou 16 px) sont ignorés. Le coût de Huber limite l'influence des points aberrants (zones qui bougent, reflets, bords).

### 3.2 Pourquoi les points sont pris sur les forts gradients

Un pixel dans une zone uniforme ne contraint pas le mouvement : le coût y est plat. Le code prend donc, par bloc de 16×16 pixels, le pixel de plus fort gradient L1 (|∂x| + |∂y|, calculé sur l'image floutée 9×9). Il en résulte 14 × 19 = **266 points** répartis presque uniformément. Chaque point est stocké sur 32 bits :

```
bits 31..23 : y (9 bits) | 22..14 : x (9 bits) | 13..6 : valeur du pixel (8 bits) | 5..0 : gradient (6 bits, saturé à 63)
```

Sur l'image réduite, les points sont pris sur une grille régulière (un point sur deux, de 0 à 22 en y et de 0 à 32 en x), soit 12 × 17 = **204 points**. Le gradient n'est pas utilisé.

---

## 4. Étapes de l'algorithme [État actuel]

### 4.1 Acquisition

Capture en niveaux de gris `PIXFORMAT_GRAYSCALE`, `FRAMESIZE_QVGA`, deux tampons caméra (`fb_count = 2`). La période mesurée entre deux estimations est d'environ **120 ms** (8 Hz) **[Mesuré]**.

### 4.2 Prétraitement

- **Réduction** : moyenne de blocs 8×8 → image 40×30.
- **Flou gaussien** : 7×7 (σ = 2) sur l'image réduite, 9×9 (σ = 3) en pleine résolution. Il élargit le bassin de convergence de la descente de gradient et réduit le bruit.
- Les filtres ne calculent que la zone valide : la sortie est **décalée d'un demi-noyau** et ses derniers pixels sont à zéro. Ce décalage est le même pour la référence et l'image courante. Il s'annule dans les translations, mais il fixe la place de `vp`.

### 4.3 Estimation approchée sur l'image réduite : recherche exhaustive

`exhaustive_init` évalue le coût de Huber sur une grille de candidats (`div` = 0) :

- `theta` ∈ {−0,2 ; −0,1 ; 0 ; +0,1 ; +0,2} rad,
- `tx`, `ty` ∈ {−4, −2, 0, +2, +4} px de l'image réduite.

Soit 5 × 5 × 5 = **125 candidats**, en n'utilisant qu'un point de référence sur deux. Le meilleur sert de point de départ.

**Conséquence importante :** le pas de 2 px sur l'image réduite vaut **16 px en QVGA**, et 0,1 rad vaut environ 20 px au bord de l'image. Une erreur d'une case de la grille produit un saut de ±16 px (voir § 5).

### 4.4 Raffinement : descente de gradient

`optim_huber_grad_q16` fait 25 itérations. À chaque itération, le gradient du coût par rapport à `(div, θ, tx, ty)` est accumulé sur tous les points. Les dérivées géométriques sont analytiques, et le gradient d'image est une différence finie sur le pixel entier. Les paramètres bougent ensuite d'un pas fixe dans la direction du signe du gradient. Le pas décroît à chaque itération (`alpha *= 0.9`).

| Étape | Pas initiaux (tx, ty, θ, div) en Q16 | Équivalent |
|---|---|---|
| Image réduite | 10000, 10000, 1000, 500 | 0,15 px, 0,15 px, 0,015 rad, 0,008 |
| Image pleine | 30000, 30000, 500, 200 | 0,46 px, 0,46 px, 0,008 rad, 0,003 |

### 4.5 Passage à l'échelle supérieure

`tx` et `ty` sont multipliés par 8, `vp` est recalculé en QVGA, `theta` et `div` sont inchangés. La descente se poursuit sur l'image pleine, avec les 266 points.

### 4.6 Préparation de la trame suivante

Une fois l'image courante traitée, ses points sont extraits (204 réduits, 266 pleins) et deviennent la référence de l'image suivante. Le module ne garde donc qu'**une image de mémoire**.

### 4.7 Trame envoyée au module principal

76 octets : synchro `AA 55 CC 33`, format `0x42`, puis :

- `theta` : 16 bits de poids faible du Q16.16, soit radian × 65536 modulo 65536. D'après les valeurs observées dans les logs, le CSV exprime `theta` en **radian × 256** (le décodeur divise l'entier 16 bits par 256, ce que je n'ai pas relu). Le champ est borné à **±0,5 rad** (±128 dans le CSV) ;
- `tx`, `ty` : octets 1 et 2 du Q16.16, soit pixel × 256 sur 16 bits, borné à ±128 px ;
- 16 mots int32 d'instrumentation (horodatages `millis()` des étapes, 11 utilisés) ;
- checksum XOR.

Ni `div`, ni le coût, ni un numéro ou une date de capture ne sont transmis. Le coût `init_cost` est passé à la fonction d'envoi mais n'est pas écrit dans la trame. La colonne `cost` de `logs_vision.csv` est donc vide.

---

## 5. Limites constatées sur les logs du salon

Essai : avion déplacé à la main à 1–2 m du sol dans un salon. Caméra, gyroscope, accéléromètre, magnétomètre et baromètre sont solidaires. Analyse avec `navychop_hybrid.py`.

**[Mesuré]**

- **Estimations exploitables :** en mouvement, seulement environ 25 % des mesures de `tx`, 24 % de `ty` et 44 % de `theta` concordent avec le gyroscope. Environ 4 % des images sont perdues (17 sur 398) et la date de réception a une gigue d'environ 32 ms RMS.
- **Retard :** la vision est en retard d'environ **160 ms** sur le gyroscope (à re-mesurer à chaque modification de l'algorithme).
- **Focale :** le canal `ty` suit la rotation autour de l'axe x de l'IMU avec un gain de −281 px/rad, soit une focale d'environ 281 px et un champ horizontal d'environ 59°. 70 % de sa variance s'explique par le gyroscope quand l'estimation est correcte. `theta` suit l'axe z avec un gain de −283 en rad × 256 (théorie : 256). `tx` n'a pas pu être identifié (corrélation 0,37) : il faudra une rotation autour de cet axe.
- **Valeurs répétées :** `tx` et `ty` retombent sur ±1,56 et ±0,71 px, ainsi que sur ces valeurs décalées de ±14,4 / 15,3 / 17,6 / 30,4 px. `theta` retombe sur ±20,05, ±5,55 et ±1,82 (en rad × 256).

**[Analyse du code]**

- **Descente de gradient quasi inactive :** dans `optim_huber_grad_q16`, `alpha_q16 * 58982` déborde en `int32` dès la première itération. `alpha_q16` devient négatif (−0,1, −0,09, …) et la descente bouge au total de moins d'un pas initial (environ ±0,14 px sur l'image réduite, ±0,43 px sur l'image pleine). Une émulation en entier 32 bits retrouve les valeurs répétées observées : 1,136 ± 0,426 = 1,562 et 0,710 pour `tx`/`ty`, 3,684 + 1,867 = 5,551 pour `theta`.
- **Sens de la mise à jour :** le code fait `p += pas` quand `g > 0`, alors que `g` est le vrai gradient du coût (vérifié en simulation sur des scènes synthétiques). Il monte. Ce sens est compensé par le signe négatif d'`alpha` : **corriger le débordement seul aggraverait le problème**.
- **Grille exhaustive trop grossière :** un pas de 2 px réduit équivaut à 16 px en QVGA, ce qui correspond aux sauts de ±14,4 / 15,3 / 17,6 px observés.
- **Pas de mesure de qualité** (coût, `div`, nombre de points, texture) transmise.

---

## 6. Évolutions proposées [Proposé]

**Contrainte :** aucune liaison descendante vers l'ESP32-CAM n'est possible (plus de port série disponible). Le module principal ne peut rien lui envoyer, ni rotation gyroscope, ni altitude. L'estimateur doit donc fonctionner **seul**, et toute la fusion se fait côté module principal avec ce que la caméra transmet.

### 6.1 Ce que montrent les simulations

Méthode : simulation en flottant du pipeline à deux échelles (grille exhaustive, descente réduite, descente pleine résolution), sur des textures synthétiques. Les mouvements imposés sont les **rotations réellement mesurées par le gyroscope dans les logs du salon**, converties en pixels avec f ≈ 281 px. Scripts : `sim_descent.py`, `sim_pipeline.py`, `sim_hard.py`, `sim_hard2.py`, `sim_final.py`. Ces résultats donnent des ordres de grandeur et un classement, pas des performances : ils sont à confirmer sur images réelles (§ 6.3, E8).

| Constat | Valeur |
|---|---|
| Amplitude du mouvement image à absorber (main, salon) | médiane 5 px/image, 90 % < 14 px, 99 % < 29 px, maximum 47 px ; rotation θ : 99 % < 0,106 rad (≈ 21 px au bord) |
| Prédire le mouvement avec la trame précédente | erreur médiane 5,1 px, soit 0,96 × l'amplitude : **inutilisable** pour des mouvements de main à 8 Hz (à revérifier sur des vols) |
| Scène texturée, photométrie stable | le code actuel **corrigé** (alpha et sens) réussit à 100 % |
| Scène difficile (grandes zones unies, flou de bougé, gain 0,8–1,25 et décalage ±8 niveaux entre images) | code actuel **avec bug** (émulé) : 3 % ; code corrigé : 32 % ; Gauss-Newton diagonal : 48 % ; Gauss-Newton + compensation gain/offset : **100 %** |
| Écart de gain entre deux images (×1,05 / ×1,1 / ×1,2) | code corrigé : 100 / 8 / 0 % ; Gauss-Newton : 100 / 77 / 0 % ; avec compensation : 100 / 100 / 100 % |
| Grille plus fine (pas 1 px), 3 candidats testés en parallèle | aucun gain (48–49 % contre 48 %) |
| Sélection des points par seuil de gradient | aucun gain (47 % contre 48 %) |
| Rejet des mesures par coût final normalisé (config. qui échoue encore) | précision 92 % en gardant la moitié des mesures, contre 47 % sans rejet |

Limite importante : l'écart de gain/offset entre images est **une hypothèse de ma simulation**, pas une mesure. Le comportement réel de l'exposition automatique est inconnu. E1 et E2 permettent de le mesurer.

### 6.2 Feuille de route priorisée

| # | Évolution | Effet attendu | Coût calcul | Statut |
|---|---|---|---|---|
| E0 | Corriger `alpha_q16` (Q15) **et** le sens de mise à jour | 3 % → 32 % (scène difficile) | nul | simulé |
| E1 | Compensation photométrique gain + offset | 32–48 % → 100 % si l'exposition varie ≥ 10 % entre images | +4 MAC par point et par itération | simulé |
| E2 | Indicateurs de qualité et trame étendue | rejet fiable des mesures fausses ; permet de mesurer E1 sur le terrain | négligeable | simulé |
| E3 | Descente Gauss-Newton diagonale, 32 bits, arrêt anticipé | +16 points sans compensation ; 4 à 10 itérations au lieu de 50 | réduit | simulé (flottant) |
| E4 | Réduire la période d'image (profilage, objectif < 100 ms) | mouvement par image réduit d'autant | réduit la charge | à mesurer |
| E5 | Réglage de la caméra (exposition, gain, scintillement) | moins de flou, photométrie stable | nul | à mesurer |
| E6 | Géométrie : centre de rotation = point principal, effet d'obturateur roulant | supprime un biais systématique | faible | exploratoire |
| E7 | Datation sans liaison descendante | supprime la gigue de 32 ms | nul | à implémenter |
| E8 | Banc de validation sur images réelles | confirme ou infirme tout ce qui précède | hors ligne | prioritaire |

**Écartés (aucun gain en simulation) :** grille plus fine, multi-hypothèses, sélection des points par gradient, prédiction par la trame précédente. Un niveau supplémentaire 1/16 (20×15) serait à reconsidérer si des vols montrent un mouvement supérieur à ±30 px par image.

### 6.3 Détail

**E0 : corriger alpha et le sens**

```c
int32_t alpha_q15 = 1 << 15;
alpha_q15 = (alpha_q15 * 29491) >> 15;           // x0,9, produit < 2^31
int32_t step_tx = (step0_tx * alpha_q15) >> 15;  // step0 < 72 000
// sens : descente  =>  p -= pas  quand g > 0
```

Vérifier avec une image décalée de +3 px : le `g.tx` du premier tour doit être négatif.

**E1 : compensation photométrique gain + offset**

Le coût compare des niveaux de gris. Si l'exposition ou le gain automatique change entre deux images, le coût ne peut plus tendre vers zéro à la bonne position, et la descente dérive. On modélise `I_cur ≈ a · I_ref + b`, avec `a` et `b` estimés en forme fermée sur les points valides, à chaque itération et pour chaque candidat de la grille :

```
n, Sp = Σ I_ref, Spp = Σ I_ref², Sc = Σ I_cur, Spc = Σ I_ref · I_cur      (points valides)
a = (n·Spc − Sp·Sc) / (n·Spp − Sp²)        borné à [0,5 ; 2]
b = (Sc − a·Sp) / n
e = I_cur − (a · I_ref + b)                 résidu utilisé par le coût de Huber
```

- Jacobienne inchangée (on néglige la dépendance de `a` et `b` aux paramètres, comme dans la simulation).
- 32 bits : `I_cur` en Q4 (≤ 4080) donne `Spc` ≤ 2,8·10⁸. Les divisions et les produits finaux sont faits une fois par itération, en `int64` ou en `float`.
- Si on stocke les `I_cur` lus dans un tableau de 266 `int16`, une seule lecture bilinéaire par point suffit : une première passe fait les sommes, une seconde calcule résidus et jacobienne.
- Simulé avec gain et offset conjoints. Un offset seul (centrage par la moyenne) est moins cher mais n'a pas été testé.
- Le gain `a` estimé est lui-même un excellent indicateur de qualité et de variation d'exposition (voir E2).

**E2 : indicateurs de qualité et trame étendue**

Champs à ajouter à la trame (en remplacement d'une partie des 16 mots d'instrumentation) :

| Champ | Rôle |
|---|---|
| `div` | dilatation, déjà estimée |
| coût final normalisé = coût moyen / variance des `I_ref` | indicateur de qualité principal |
| nombre de points valides, nombre d'itérations | non-convergence, sortie d'image |
| `h_tx`, `h_ty` (diagonale de Σ J²) | texture disponible, covariance de la translation |
| unicité de la grille = coût du 2ᵉ meilleur candidat / coût du meilleur | ambiguïté (texture répétitive) |
| gain `a` et offset `b` de E1, `cam_param` (`aec_value`, `agc_gain`, `ae_level`) | cause d'un échec photométrique |
| numéro d'image (8 bits) | détection des images perdues |

Le module principal utilise le coût normalisé et le nombre de points pour le rejet, et `h_tx`, `h_ty` pour la covariance de la mesure dans le filtre (§ 7). Les seuils sont à calibrer sur le banc E8.

**E3 : descente Gauss-Newton diagonale**

Voir `proposition_gn_diag.cpp`. Dans le pipeline complet, elle gagne 16 points sur le code corrigé sans compensation (32 % → 48 %). Une fois la photométrie compensée, le code corrigé suffit en simulation : le gain de E3 devient surtout la **vitesse** (arrêt dès que le pas passe sous 1/32 px, soit 4 à 10 itérations au lieu de 2 × 25), l'absence de réglage manuel des pas, et la tolérance à une grille plus approximative. Option non testée : refuser un pas qui augmente le coût (le coût est déjà accumulé dans la boucle) et diviser le facteur de pas par deux.

**E4 : période d'image**

La période mesurée est d'environ 120 ms. Si elle est dominée par le traitement et non par la caméra, chaque division par deux de cette période divise par deux le mouvement par image, le flou et l'erreur d'obturateur, et double la cadence des mesures. Les 11 horodatages `millis()` déjà présents dans la trame permettent de la décomposer : à décoder et à ajouter dans `logs_vision.csv`. Leviers : E3 (arrêt anticipé, 32 bits), flou gaussien sur les deux cœurs (`gaussian_dual_core`), moins d'itérations à l'échelle réduite.

**E5 : réglage de la caméra**

- Mesurer d'abord : transmettre `cam_param` (calculé mais non envoyé aujourd'hui) pour voir si les échecs coïncident avec des changements d'exposition ou de gain.
- Essai à faire : exposition et gain manuels (`set_exposure_ctrl(0)`, `set_gain_ctrl(0)`, `set_aec_value`, `set_agc_gain`), pour comparer.
- Les essais en salon sont sous éclairage secteur : choisir un temps d'exposition multiple de 10 ms pour éviter les bandes de scintillement.
- Un temps d'exposition court réduit le flou de bougé, au prix de plus de bruit.

**E6 : géométrie**

- Le centre `vp = (152, 112)` est le centre de la grille de points, pas le point principal de l'optique (environ (160, 120), à décaler du demi-noyau des filtres). Une rotation θ autour du mauvais centre ajoute une translation parasite `t' = t + (I − sR)·(vp − c)`, soit environ `4·θ` px : 0,4 px pour θ = 0,1 rad. Choisir `vp` = point principal calibré, ou corriger côté principal.
- L'obturateur de la caméra est probablement de type rolling shutter : pendant une rotation rapide, l'image est cisaillée. Mesurer le temps de lecture de l'image, puis ajouter si besoin un ou deux paramètres de cisaillement (jacobienne `Ix · (y − vp_y)`). Exploratoire.

**E7 : datation sans liaison descendante**

Le module principal date la réception à 25 Hz, d'où une gigue de 32 ms RMS. Sans uplink, la caméra peut envoyer le numéro d'image, son horodatage de capture (`millis()` sur 32 bits) et sa durée de traitement. Le principal reconstruit alors `t_capture` avec l'écart exact entre images, sans la gigue de réception. Le retard moyen (≈ 160 ms) reste mesuré avec `navychop_hybrid.py`.

**E8 : banc de validation**

1. Enregistrer environ 30 s d'images brutes avec la fonction `send_motion_data` (déjà présente) pendant un essai à la main, avec les logs IMU en parallèle.
2. Rejouer hors ligne : le même estimateur en Python (celui de `sim_pipeline.py`) et le code C compilé sur PC pour vérifier le calcul en virgule fixe.
3. Comparer au gyroscope avec les mêmes indicateurs que `navychop_hybrid.py` : taux d'estimations exploitables, variance expliquée, retard.
4. Critère de succès : taux exploitable en mouvement nettement supérieur aux 24–44 % actuels, et rejet qui garde une précision supérieure à 90 % pour une couverture d'au moins 50 %.

Ces évolutions n'ont été ni compilées ni mesurées sur la carte.

---

## 7. Intégration dans le système hybridé

### 7.1 Ce que la vision apporte par rapport au gyroscope

Le mouvement image mesuré est la somme de deux contributions :

```
(tx, ty, θ)_mesuré  =  A · φ           +   flux de translation
                       (rotation caméra)   (vitesse / profondeur)
```

- Pour une **rotation caméra** φ (rad), le déplacement image vaut environ `f · φ` pour les axes perpendiculaires à l'axe optique, avec `f ≈ 281 px`. La rotation autour de l'axe optique donne `θ ≈ φ`. Cette partie est déjà connue par le gyroscope : elle est **redondante**, et sert à calibrer et à valider.
- La **translation** de la caméra donne un déplacement image proportionnel à `v / Z` (vitesse divisée par la distance à la scène). C'est la seule information **nouvelle** de la vision.
- La **dilatation** `div` est liée à `v_axiale / Z` (temps avant contact). Elle est actuellement estimée mais pas transmise.

Il faut donc **dérotater** : retirer la contribution du gyroscope, puis exploiter le résidu.

### 7.2 Chaîne de traitement côté module principal [Proposé]

```
trame vision (tx, ty, θ, [div, qualité])
   │
   ├─ 1. datation : t_capture = t_réception − τ_vision      (τ ≈ 160 ms, à calibrer)
   │                ou date de capture envoyée par l'ESP32-CAM
   ├─ 2. rotation gyroscope φ entre t_capture − T et t_capture     (interpolation des quaternions)
   ├─ 3. dérotation : r = y − A · φ        (A : gains et axes identifiés, § 7.5)
   ├─ 4. porte de validité (§ 7.3)
   └─ 5. mise à jour du filtre : r → mesure de vitesse / profondeur (§ 7.4)
```

Les étapes 1 à 3 sont déjà réalisées dans `navychop_hybrid.py` (recalage des dates, estimation du retard, ajustement robuste des gains). Elles peuvent être reprises telles quelles dans le code embarqué.

### 7.3 Porte de validité

Une mesure est rejetée si l'une de ces conditions est vraie :

- valeur **répétée** (même valeur à 1e-6 près au moins 3 fois et |v| > 0,5) : signature d'une estimation non convergée ;
- résidu `|r| > 3 σ` (σ robuste par canal, estimé à partir de la médiane des écarts) ;
- qualité faible : `h_tx` ou `h_ty` sous un seuil (peu de texture, problème d'ouverture), coût moyen élevé, peu de points valides ;
- rotation gyroscope trop forte entre deux images (flou de bougé, sortie de la zone de capture) : seuil à mesurer en fonction de la vitesse de rotation ;
- image perdue (numéro d'image non consécutif) : la rotation gyroscope doit couvrir l'intervalle réel.

### 7.4 Modèle de mesure pour un filtre (ESKF/EKF) [Proposé]

On suppose ici une caméra regardant vers le bas, au-dessus d'un sol à peu près plan. L'orientation réelle de la caméra sur l'avion est à renseigner.

```
flux_xy (px)  ≈  − f · dt · (R_cam←corps · v_corps)_xy / Z
Z             =  altitude sol / cos(inclinaison)        (baromètre + attitude)
```

- **État** : attitude (déjà issue du GRV hybridé avec le magnétomètre), vitesse (3), position, biais accéléromètre.
- **Prédiction** : accéléromètre et gyroscope à 25 Hz.
- **Correction vision** : mesure `flux_xy` de covariance `σ²` (champ `σ` du rapport, ou fonction de `h_tx`, `h_ty`), avec rejet par test de l'innovation (χ²).
- **Correction baromètre** : altitude et vitesse verticale, ce qui fournit `Z`.
- **Retard** : la mesure arrive environ 160 ms après la capture. Garder un historique des états (environ 13 échantillons à 25 Hz), appliquer la correction à l'état daté de `t_capture`, puis repropager jusqu'à l'instant courant.
- **GPS** : en extérieur, mesure de position et de vitesse absolues. La vision comble les trous et améliore la vitesse à courte échelle.
- **Asservissement d'attitude** : ne pas le boucler sur la vision. La rotation vient du gyroscope et du magnétomètre, la vision n'intervient que sur vitesse et position.

**Résolution en vitesse (ordre de grandeur, à vérifier) :** `δv ≈ σ_flux · Z / (f · dt)`. Avec σ_flux = 0,3 px, f = 281 px, dt = 0,12 s : δv ≈ 0,02 m/s à Z = 2 m et ≈ 0,27 m/s à Z = 30 m. Plus l'avion vole haut, moins la vision est informative.

**Capture :** à 15 m/s et Z = 30 m, le flux est d'environ 0,5 rad/s soit 140 px/s, donc environ 17 px par image de 120 ms. Cela reste dans la plage de la grille exhaustive (±32 px en QVGA). Comme aucune donnée ne peut être envoyée à la caméra, l'estimateur doit absorber seul ce mouvement : descente corrigée et réduction de la période d'image (§ 6, E0, E3, E4).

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

Procédure d'essai conseillée :

1. rotation pure autour de chacun des trois axes (identifie les gains, en particulier `tx` qui n'est pas identifié aujourd'hui) ;
2. translation pure à vitesse et hauteur connues (valide le modèle `v / Z`) ;
3. mouvement libre à la main (mesure du taux d'estimations exploitables avant / après chaque amélioration du § 6).

### 7.6 Interface proposée entre les deux modules

| Sens | Champ | Rôle |
|---|---|---|
| vision → principal | `tx`, `ty`, `θ` (actuel) | mouvement image |
| vision → principal | `div` | dilatation (temps avant contact) |
| vision → principal | coût final normalisé, nombre de points, nombre d'itérations, `h_tx`, `h_ty`, unicité de la grille | qualité, rejet et covariance |
| vision → principal | gain `a`, offset `b`, `cam_param` | diagnostic photométrique |
| vision → principal | numéro d'image, horodatage de capture, durée de traitement | datation, détection des pertes |

La liaison descendante vers l'ESP32-CAM n'existe pas (plus de port série disponible) : toute l'information circule dans le sens vision → principal.

---

## 8. Hypothèses et domaine de validité

- **Scène texturée** : les points sont pris sur les forts gradients, mais une scène sans texture (ciel uniforme, mur lisse) rend l'estimation indéterminée. Le critère `h_tx`, `h_ty` doit le détecter.
- **Scène rigide et à peu près plane** pour le modèle `v / Z`. Un sol très accidenté ou des objets proches violent cette hypothèse.
- **Éclairage stable** : le coût compare des niveaux de gris, donc un changement de gain ou d'exposition entre deux images biaise l'estimation. Le module relève déjà `aec_value`, `agc_gain` et `ae_level` (variable `cam_param`, non transmise aujourd'hui), qui pourraient servir à compenser ou à rejeter.
- **Mouvement par image borné** : la grille exhaustive couvre ±32 px (±4 px sur l'image réduite) et la descente affine ensuite ; au-delà, l'estimation échoue. Sur les logs du salon, 99 % des images restent sous 29 px. Sans liaison descendante, la marge se gagne en réduisant la période d'image (§ 6, E4).
- **Flou de bougé** à fort mouvement : à surveiller avec le temps d'exposition.
- **Le GPS n'est pas pris en compte** dans les essais actuels (aucun satellite en intérieur).

---

## 9. Annexes

### 9.1 Fichiers sources

| Fichier | Rôle |
|---|---|
| `main.cpp` (vision) | boucle principale, enchaînement réduit → plein, envoi de la trame |
| `image_process.cpp/.h` | réduction, flous gaussiens, gradient, extraction des points, envoi de debug |
| `transformation.cpp/.h` | transformation de points, coût de Huber, recherche exhaustive, gradient, descente |

### 9.2 Colonnes de `logs_vision.csv`

| Colonne | Contenu |
|---|---|
| `t` | date de réception (s) sur le module principal |
| `theta` | rotation de l'image, **rad × 256** |
| `tx`, `ty` | translation de l'image, pixels QVGA |
| `div` | actuellement 0 (non transmis) |
| `cost` | actuellement vide (non transmis) |

### 9.3 Outils associés

- `navychop_hybrid.py` : recalage des dates, estimation du retard et des gains, détection des mesures aberrantes, rapport JSON et figures.
- `proposition_gn_diag.cpp` : descente Gauss-Newton diagonale en 32 bits, avec indicateur de qualité.
- `sim_descent.py` : simulation en flottant qui compare les stratégies de pas (signe, `grad·λ`, Rprop, Gauss-Newton).
- `simulations_estimateur.zip` : simulations du pipeline complet à deux échelles avec les mouvements issus du gyroscope des logs, scène difficile, sensibilité à l'écart de gain, rejet par indicateur de qualité (§ 6.1).
