/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#ifndef THP_INTERNO_H
#define THP_INTERNO_H
#include "thp_sys.h"

typedef struct thp_vista {
    const uint8_t *ptr;
    size_t tam;
} thp_vista;

thp_vista thp_resolver_objeto(const thp_documento *doc, int oid);
uint8_t *thp_extraer_flujo_objeto(const thp_documento *doc, int oid, size_t *tam_out, thp_vista *dicc_out);
const uint8_t *thp_buscar_clave(thp_vista v, const char *clave);
long thp_leer_entero_clave(const thp_documento *doc, thp_vista v, const char *clave, long def_v);
int thp_leer_ref_clave(thp_vista v, const char *clave);
int thp_leer_vector_reales(const thp_documento *doc, thp_vista v, const char *clave, double *out_arr, int max_n);
int thp_renderizar_sombreado_t1(const thp_documento *doc, int id_sh, const double ctm[6], thp_lienzo_rgb *lienzo);

uint8_t *thp_leer_contenidos_pagina(const thp_documento *doc, thp_vista vpag, size_t *tam_total_out);
int thp_ejecutar_contenido_2d(const thp_documento *doc, thp_vista vpag, const uint8_t *flujo, size_t tam, double escala_px, thp_lienzo_rgb *lienzo);
int thp_renderizar_patron_pagina(const thp_documento *doc, thp_vista vpag, int id_pat_raiz, thp_lienzo_rgb *lienzo);
int thp_es_xobject_fractal(const thp_documento *doc, int id_xobj_raiz);
int thp_renderizar_xobject_grupo_xobj(const thp_documento *doc, thp_vista vpag, int id_xobj_raiz, thp_lienzo_rgb *lienzo);
int thp_renderizar_reticula_t5_pagina(const thp_documento *doc, thp_vista vpag, thp_lienzo_rgb *lienzo);
int thp_renderizar_imagen_raster_masivo(const thp_documento *doc, thp_vista vpag, int id_img, thp_lienzo_rgb *lienzo);
int thp_cs_exec_vector_grid(const thp_documento *doc, const uint8_t *flujo, size_t tam, double escala_px, thp_lienzo_rgb *lienzo);
void thp_ps4_exec_tokens(const char *ini, const char *fin, double *st, int *sp_io);
void thp_obtener_caja_rot_actual(const thp_documento *doc, double *pw, double *ph, int *rot);
size_t thp_descifrar_objeto(const thp_documento *doc, int oid, uint8_t *buf, size_t len);
int thp_motor_general_2d_ejecutar(const thp_documento *doc, thp_vista vpag, thp_vista vres, const uint8_t *flujo, size_t tam, const double caja[4], int rot_grados, double escala_px, thp_lienzo_rgb *lienzo_out);
int thp_motor_general_2d_ejecutar_clip(const thp_documento *doc, thp_vista vpag, thp_vista vres, const uint8_t *flujo, size_t tam, const double caja[4], int rot_grados, double escala_px, thp_lienzo_rgb *lienzo_out, uint8_t *clip_out_px);
uint8_t *thp_t4_g3_1d_decode(const uint8_t *src, size_t slen, int cols, int rows);
uint8_t *thp_t6_bitstream_decode(const uint8_t *src, size_t slen, int cols, int rows);
uint8_t *thp_jbig2_decode(const uint8_t *glob, size_t glen, const uint8_t *src, size_t slen, int w_def, int h_def);
#endif

void thp_detectar_envoltorio_ini_fin(const uint8_t *fl, size_t tam, size_t *len_ini_out, size_t *off_fin_out);
