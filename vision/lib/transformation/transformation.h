#ifndef TRANSFORMATON_H
#define TRANSFORMATON_H

#include <stdint.h>

/* Paramètres de transformation (Q16.16) */
typedef struct {
    int32_t div;
    int32_t theta;
    int32_t tx;
    int32_t ty;
    int32_t vp_x;
    int32_t vp_y;
} transform_param_q16_t;
/* Gradient des paramètres de transformation (Q16.16) */
typedef struct {
    int32_t div;
    int32_t theta;
    int32_t tx;
    int32_t ty;
} transform_grad_q16_t;

#define COST_NORM_BITS 16   /* format de cost_norm_q8 (>= 8) */

/* Indicateurs de qualité de l'estimation (remplis par optim_gn_diag_q16) */
typedef struct {
    uint32_t cost_norm_q8;  /* coût de Huber moyen / variance des pixels de référence.
                               ATTENTION : format Q(COST_NORM_BITS), 65536 = 1,0 (nom conservé).
                               Petit = bon. Seuil de rejet à calibrer. */
    uint16_t n_valid;       /* nombre de points utilisés dans la dernière itération */
    uint8_t  n_iter;        /* itérations effectuées */
    uint8_t  flags;         /* bit0 : convergé (pas < 1/32 px) ; bit1 : moins de 24 points valides */
    int32_t  h_tx;          /* Σ Jx²  (information sur tx, niveaux²/px²) : texture disponible */
    int32_t  h_ty;          /* Σ Jy² */
    int16_t  gain_q8;       /* gain photométrique a estimé (256 = 1,0) */
    int16_t  offset_q4;     /* décalage photométrique b estimé (niveaux de gris x 16) */
    uint16_t uniq_q8;       /* ambiguïté de la grille : coût du 2e candidat distinct / meilleur, Q8
                               (renseigné par l'appelant à partir de exhaustive_init_ex ; 0 = inconnu) */
} motion_quality_t;

int32_t q16_sin(int32_t theta);
int32_t q16_cos(int32_t theta);
uint32_t transform_point(uint32_t p, int32_t vp_x, int32_t vp_y, int32_t tx, int32_t ty, int32_t sin_theta, int32_t cos_theta, int32_t div);
void transform_points(uint32_t *points_in, uint32_t *points_out, uint16_t nb_points, int32_t vp_x, int32_t vp_y, int32_t tx, int32_t ty, int32_t theta, int32_t div);

/* Coût de Huber moyen avec compensation gain/offset, un point sur deux.
   Unité du retour : niveaux de gris² x 1024 (UINT32_MAX si moins de 8 points valides). */
uint32_t huber_cost_q16(uint32_t *points_ref, uint16_t nb_points, uint8_t *img_cur, uint16_t width, uint16_t height, transform_param_q16_t *p, int32_t huber_delta_q16);

/* Recherche exhaustive sur l'image réduite 40x30 (125 candidats). Compatible avec l'ancienne signature. */
uint32_t exhaustive_init(uint32_t *points_ref, uint16_t nb_points, uint8_t *img_cur, transform_param_q16_t *p_init, int32_t huber_delta_q16);
/* Version avec dimensions explicites et mesure d'ambiguïté (uniq_q8 peut être NULL). */
uint32_t exhaustive_init_ex(uint32_t *points_ref, uint16_t nb_points, uint8_t *img_cur, uint16_t jdim, uint16_t idim, transform_param_q16_t *p_init, int32_t huber_delta_q16, uint16_t *uniq_q8);

void huber_gradient_q16(uint32_t *points_ref, int nb_points, uint8_t *img_cur, int jdim, int idim, transform_param_q16_t *p, int32_t huber_delta_q16, transform_grad_q16_t *g_out);

/* Ancienne descente par le signe (alpha et sens corrigés). Conservée pour comparaison / repli. */
void optim_huber_grad_q16(uint8_t *img_cur, int idim, int jdim, uint32_t *points_ref, int nb_points, transform_param_q16_t *p, int nb_iter, int32_t step0_tx, int32_t step0_ty, int32_t step0_theta, int32_t step0_div, int32_t huber_delta_q16, int32_t *logs);

/* Descente Gauss-Newton diagonale, 32 bits dans la boucle des points, compensation gain/offset,
   arrêt anticipé. lever_sh : 7 en QVGA (levier 128 px), 4 sur l'image réduite 40x30 (levier 16 px).
   q peut être NULL. */
void optim_gn_diag_q16(uint8_t *img_cur, int idim, int jdim, uint32_t *points_ref, int nb_points, transform_param_q16_t *p, int nb_iter_max, int lever_sh, int32_t huber_delta_q16, motion_quality_t *q);
#endif
