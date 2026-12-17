/* Suivi du mouvement image à image avec a priori (étape 3a).
 *
 *  - grille de départ : la grille d'origine (125 candidats, zoom nul) PLUS une mini-grille 3x3x3 centrée sur le
 *    mouvement de l'image précédente (translation, rotation ET zoom) ; le meilleur coût gagne.
 *  - remplissage de la trame 0x44 (vision_frame.h) à partir de l'estimation courante.
 *
 * Entiers uniquement (pas de flottant). Aucun fichier existant n'est modifié : voir main_v3.patch pour le raccordement.
 */
#ifndef MOTION_TRACKER_H
#define MOTION_TRACKER_H

#include <stdint.h>
#include "transformation.h"
#include "vision_frame.h"

#define MT_PRIOR_GRID        1            /* 1 : mini-grille sur le mouvement précédent */
#define MT_USABLE_NVALID     80           /* estimation jugée utilisable si n_valid >= ... */
#define MT_USABLE_COST_Q16   22938        /* ... et coût normalisé <= 0,35 (Q16) */
#define MT_GRID_STEP_PX_Q16  65536        /* pas de translation de la mini-grille : 1 px de l'image réduite (8 px QVGA) */
#define MT_GRID_STEP_TH_Q16  1966         /* pas d'angle : 0,03 rad */
#define MT_DIV_MIN_Q16       (-26214)     /* zoom prédit borné à [-0,4 ; 0,8] */
#define MT_DIV_MAX_Q16       52429
#define MT_LOST_AFTER        3            /* images consécutives inutilisables avant drapeau « perdu » */

typedef struct {
    transform_param_q16_t prev;   /* dernière estimation utilisable (pleine résolution) */
    uint8_t  prior_valid;         /* 1 si prev est utilisable comme a priori */
    uint8_t  used_prior;          /* la mini-grille a gagné à la dernière image */
    uint8_t  n_bad;               /* images consécutives inutilisables */
    int32_t  psi_cdeg;            /* cap interne : somme des theta utilisables, 0,01° */
    uint64_t psi_var;             /* somme des variances, (0,02°)² */
    uint8_t  ok;                  /* dernière estimation utilisable */
} mt_state_t;

extern mt_state_t mt_state;

void mt_reset(void);

/* Remplace exhaustive_init_ex() pour l'image réduite. p_red : vp réduit renseigné par l'appelant, sortie : meilleur
   candidat (div compris). Retourne le coût du meilleur candidat ; uniq_q8 : ambiguïté de la grille d'origine. */
uint32_t mt_init_reduced(uint32_t *points_ref_red, uint16_t nb_points, uint8_t *im_conv_red,
                         uint16_t jdim, uint16_t idim, transform_param_q16_t *p_red,
                         int32_t huber_delta_q16, uint16_t *uniq_q8);

/* À appeler après l'estimation en pleine résolution : met à jour l'a priori et le cap interne. */
void mt_update(const transform_param_q16_t *p_full, const motion_quality_t *q);

/* Remplit la trame 0x44 (1 estimation : image précédente). */
void mt_fill_frame(vf_frame_t *f, uint16_t frame_id, uint32_t t_capture_ms,
                   const transform_param_q16_t *p_full, const motion_quality_t *q);

#endif
