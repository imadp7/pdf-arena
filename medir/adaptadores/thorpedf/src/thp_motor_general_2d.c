extern const char *g_thp_argv0;
/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#include "thp_interno.h"

#define G2D_SS 4

typedef struct {
    int w, h; /* dimensiones en muestras (w_px * 4, h_px * 4) */
    float *p; /* h * w * 3 (RGB premultiplicado por 'a') */
    float *a; /* h * w (alfa en 0..1) */
} g2d_lienzo;

static g2d_lienzo *g2d_lienzo_crear(int w, int h, int fondo_blanco) {
    g2d_lienzo *l = (g2d_lienzo *)calloc(1, sizeof(g2d_lienzo));
    if (!l) return NULL;
    l->w = w; l->h = h;
    size_t np = (size_t)w * (size_t)h;
    l->p = (float *)calloc(np * 3u, sizeof(float));
    l->a = (float *)calloc(np, sizeof(float));
    if (!l->p || !l->a) { free(l->p); free(l->a); free(l); return NULL; }
    if (fondo_blanco) {
        for (size_t i = 0; i < np * 3u; i++) l->p[i] = 1.0f;
        for (size_t i = 0; i < np; i++) l->a[i] = 1.0f;
    }
    return l;
}

static void g2d_lienzo_liberar(g2d_lienzo *l) {
    if (!l) return;
    free(l->p); free(l->a); free(l);
}

static inline void g2d_mat_mul(const double m[6], const double n[6], double out[6]) {
    double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5];
    double A = n[0], B = n[1], C = n[2], D = n[3], E = n[4], F = n[5];
    out[0] = a * A + b * C; out[1] = a * B + b * D;
    out[2] = c * A + d * C; out[3] = c * B + d * D;
    out[4] = e * A + f * C + E; out[5] = e * B + f * D + F;
}

static inline int g2d_mat_inv(const double m[6], double out[6]) {
    double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5];
    double k = a * d - b * c;
    if (fabs(k) < 1e-18) { out[0]=1; out[1]=0; out[2]=0; out[3]=1; out[4]=0; out[5]=0; return 0; }
    double ik = 1.0 / k;
    out[0] =  d * ik; out[1] = -b * ik;
    out[2] = -c * ik; out[3] =  a * ik;
    out[4] = (c * f - d * e) * ik;
    out[5] = (b * e - a * f) * ik;
    return 1;
}


static float g2d_lum(const float c[3]) { return 0.30f * c[0] + 0.59f * c[1] + 0.11f * c[2]; }
static void g2d_clip_color(float c[3]) {
    float l = g2d_lum(c), n = fminf(c[0], fminf(c[1], c[2])), x = fmaxf(c[0], fmaxf(c[1], c[2]));
    if (n < 0.0f && l > n) for (int k = 0; k < 3; k++) c[k] = l + (((c[k] - l) * l) / (l - n));
    if (x > 1.0f && x > l) for (int k = 0; k < 3; k++) c[k] = l + (((c[k] - l) * (1.0f - l)) / (x - l));
}
static void g2d_set_lum(float c[3], float l) { float d = l - g2d_lum(c); c[0]+=d; c[1]+=d; c[2]+=d; g2d_clip_color(c); }
static float g2d_sat(const float c[3]) { return fmaxf(c[0], fmaxf(c[1], c[2])) - fminf(c[0], fminf(c[1], c[2])); }
static void g2d_set_sat(float c[3], float s) {
    int i0 = 0, i2 = 0;
    for (int k = 1; k < 3; k++) { if (c[k] < c[i0]) i0 = k; if (c[k] > c[i2]) i2 = k; }
    if (i0 == i2) { c[0] = c[1] = c[2] = 0.0f; return; }
    int i1 = 3 - i0 - i2;
    if (c[i2] > c[i0]) { c[i1] = ((c[i1] - c[i0]) * s) / (c[i2] - c[i0]); c[i2] = s; }
    else { c[i1] = c[i2] = 0.0f; }
    c[i0] = 0.0f;
}
static void g2d_blend_nonsep(int bm, const float cb[3], const float cs[3], float out[3]) {
    if (bm == 12) { out[0]=cs[0]; out[1]=cs[1]; out[2]=cs[2]; g2d_set_sat(out, g2d_sat(cb)); g2d_set_lum(out, g2d_lum(cb)); }
    else if (bm == 13) { out[0]=cb[0]; out[1]=cb[1]; out[2]=cb[2]; g2d_set_sat(out, g2d_sat(cs)); g2d_set_lum(out, g2d_lum(cb)); }
    else if (bm == 14) { out[0]=cs[0]; out[1]=cs[1]; out[2]=cs[2]; g2d_set_lum(out, g2d_lum(cb)); }
    else { out[0]=cb[0]; out[1]=cb[1]; out[2]=cb[2]; g2d_set_lum(out, g2d_lum(cs)); }
}

static inline float g2d_blend_ch(int bm, float b, float s) {
    switch (bm) {
        case 1: return b * s; /* Multiply */
        case 2: return b + s - b * s; /* Screen */
        case 3: return fminf(b, s); /* Darken */
        case 4: return fmaxf(b, s); /* Lighten */
        case 5: return fabsf(b - s); /* Difference */
        default: return s; /* Normal */
    }
}

static inline void g2d_mezclar_muestra(g2d_lienzo *l, int x, int y, const float cs[3], float as_in, int bm, const uint8_t *recorte, const float *smask) {
    size_t idx = (size_t)y * (size_t)l->w + (size_t)x;
    if (recorte && !recorte[idx]) return;
    float as = as_in;
    if (smask) as *= smask[idx];
    if (as <= 1e-6f) return;
    if (as > 1.0f) as = 1.0f;
    float *p = l->p + idx * 3u;
    float ab = l->a[idx];
    if (bm == 0) {
        float ia = 1.0f - as;
        p[0] = ia * p[0] + as * cs[0];
        p[1] = ia * p[1] + as * cs[1];
        p[2] = ia * p[2] + as * cs[2];
    } else if (bm >= 12 && bm <= 15) {
        float cb3[3] = {(ab > 1e-6f) ? (p[0] / ab) : 0.0f, (ab > 1e-6f) ? (p[1] / ab) : 0.0f, (ab > 1e-6f) ? (p[2] / ab) : 0.0f};
        float b3[3]; g2d_blend_nonsep(bm, cb3, cs, b3);
        float ia = 1.0f - as, iab = 1.0f - ab;
        p[0] = ia * p[0] + as * (iab * cs[0] + ab * b3[0]);
        p[1] = ia * p[1] + as * (iab * cs[1] + ab * b3[1]);
        p[2] = ia * p[2] + as * (iab * cs[2] + ab * b3[2]);
    } else {
        float br = (ab > 1e-6f) ? (p[0] / ab) : 0.0f;
        float bg = (ab > 1e-6f) ? (p[1] / ab) : 0.0f;
        float bb = (ab > 1e-6f) ? (p[2] / ab) : 0.0f;
        float ia = 1.0f - as, iab = 1.0f - ab;
        p[0] = ia * p[0] + as * (iab * cs[0] + ab * g2d_blend_ch(bm, br, cs[0]));
        p[1] = ia * p[1] + as * (iab * cs[1] + ab * g2d_blend_ch(bm, bg, cs[1]));
        p[2] = ia * p[2] + as * (iab * cs[2] + ab * g2d_blend_ch(bm, bb, cs[2]));
    }
    l->a[idx] = ab + as - ab * as;
}

/* Cache de sellos Form XObject invariante a traslacion (por pagina, liberada al final) */
typedef struct {
    int oid;
    double lin_ctm[4];
    float col_f[3], col_s[3];
    float ca_f, ca_s;
    int bm;
    int es_bbox_local;
    double ref_tx, ref_ty; /* origen de traslacion del sello */
    int ox_base, oy_base;  /* offset base en muestras cuando es_bbox_local=1 */
    g2d_lienzo *lz;
    /* Lista compacta opcional para sellos grandes y dispersos (ej. mosaico de formularios) */
    int32_t *sp_xy; /* pares (x, y) */
    float *sp_rgba; /* cuartetos (r, g, b, a) */
    size_t sp_n;
} g2d_form_cache;

static g2d_form_cache g_fcache = {0};

static void g2d_fcache_reset(void) {
    g2d_lienzo_liberar(g_fcache.lz);
    free(g_fcache.sp_xy);
    free(g_fcache.sp_rgba);
    memset(&g_fcache, 0, sizeof(g_fcache));
    g_fcache.oid = -1;
}

static void g2d_componer_grupo_desp(g2d_lienzo *dst, const g2d_lienzo *src, int ox, int oy, float alfa, int bm, const uint8_t *recorte, const float *smask) {
    int dw = dst->w, dh = dst->h, sw = src->w, sh = src->h;
    int y0 = (oy < 0) ? -oy : 0;
    int y1 = (oy + sh > dh) ? (dh - oy) : sh;
    int x0 = (ox < 0) ? -ox : 0;
    int x1 = (ox + sw > dw) ? (dw - ox) : sw;
    if (y0 >= y1 || x0 >= x1) return;
    int fast_opaque = (bm == 0 && !recorte && !smask && alfa >= 0.999f);
    for (int sy = y0; sy < y1; sy++) {
        int dy = oy + sy;
        size_t srow = (size_t)sy * (size_t)sw;
        size_t drow = (size_t)dy * (size_t)dw;
        for (int sx = x0; sx < x1; sx++) {
            size_t sidx = srow + (size_t)sx;
            float oa = src->a[sidx];
            if (oa <= 1e-6f) continue;
            if (fast_opaque && oa >= 0.999f) {
                size_t didx = drow + (size_t)(ox + sx);
                dst->p[didx*3+0] = src->p[sidx*3+0];
                dst->p[didx*3+1] = src->p[sidx*3+1];
                dst->p[didx*3+2] = src->p[sidx*3+2];
                dst->a[didx] = 1.0f;
            } else {
                float cs[3] = { src->p[sidx*3+0] / oa, src->p[sidx*3+1] / oa, src->p[sidx*3+2] / oa };
                g2d_mezclar_muestra(dst, ox + sx, dy, cs, oa * alfa, bm, recorte, smask);
            }
        }
    }
}

static void g2d_componer_grupo(g2d_lienzo *dst, const g2d_lienzo *otro, float alfa, int bm, const uint8_t *recorte, const float *smask) {
    g2d_componer_grupo_desp(dst, otro, 0, 0, alfa, bm, recorte, smask);
}

static void g2d_resolver_a_rgb24(const g2d_lienzo *l, thp_lienzo_rgb *out) {
    int w_px = out->ancho_px, h_px = out->alto_px;
    const float inv16 = 1.0f / 16.0f;
    for (int py = 0; py < h_px; py++) {
        uint8_t *row = out->rgb24 + (size_t)py * (size_t)w_px * 3u;
        for (int px = 0; px < w_px; px++) {
            float sr = 0.0f, sg = 0.0f, sb = 0.0f;
            for (int sy = 0; sy < G2D_SS; sy++) {
                int y = py * G2D_SS + sy;
                size_t b_idx = (size_t)y * (size_t)l->w + (size_t)(px * G2D_SS);
                const float *p = l->p + b_idx * 3u;
                const float *pa = l->a + b_idx;
                for (int sx = 0; sx < G2D_SS; sx++) {
                    float w_bg = 1.0f - pa[sx];
                    sr += p[sx*3+0] + w_bg; sg += p[sx*3+1] + w_bg; sb += p[sx*3+2] + w_bg;
                }
            }
            int r = (int)llround((double)(sr * inv16 * 255.0f));
            int g = (int)llround((double)(sg * inv16 * 255.0f));
            int b = (int)llround((double)(sb * inv16 * 255.0f));
            row[px*3+0] = (uint8_t)(r < 0 ? 0 : (r > 255 ? 255 : r));
            row[px*3+1] = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g));
            row[px*3+2] = (uint8_t)(b < 0 ? 0 : (b > 255 ? 255 : b));
        }
    }
}

/* Subpaths y Poligonos en espacio de usuario o de muestra */
typedef struct {
    double *x, *y;
    int n, cap, cerrado;
} g2d_subpath;

typedef struct {
    g2d_subpath *subs;
    int n_subs, cap_subs;
    double cur_x, cur_y, start_x, start_y;
    int has_cur;
} g2d_path;

static void g2d_path_init(g2d_path *p) { memset(p, 0, sizeof(*p)); }

static void g2d_path_clear(g2d_path *p) {
    for (int i = 0; i < p->n_subs; i++) { free(p->subs[i].x); free(p->subs[i].y); }
    free(p->subs);
    memset(p, 0, sizeof(*p));
}

static g2d_subpath *g2d_path_nuevo_sub(g2d_path *p, int cerrado) {
    if (p->n_subs >= p->cap_subs) {
        int nc = (p->cap_subs == 0) ? 16 : (p->cap_subs * 2);
        g2d_subpath *ns = (g2d_subpath *)realloc(p->subs, (size_t)nc * sizeof(g2d_subpath));
        if (!ns) return NULL;
        p->subs = ns; p->cap_subs = nc;
    }
    g2d_subpath *s = &p->subs[p->n_subs++];
    memset(s, 0, sizeof(*s));
    s->cerrado = cerrado;
    return s;
}

static void g2d_sub_add_pt(g2d_subpath *s, double x, double y) {
    if (!s) return;
    if (s->n >= s->cap) {
        int nc = (s->cap == 0) ? 32 : (s->cap * 2);
        double *nx = (double *)realloc(s->x, (size_t)nc * sizeof(double));
        double *ny = (double *)realloc(s->y, (size_t)nc * sizeof(double));
        if (!nx || !ny) { free(nx); free(ny); return; }
        s->x = nx; s->y = ny; s->cap = nc;
    }
    s->x[s->n] = x; s->y[s->n] = y; s->n++;
}

static void g2d_path_move(g2d_path *p, double x, double y) {
    g2d_subpath *s = g2d_path_nuevo_sub(p, 0);
    g2d_sub_add_pt(s, x, y);
    p->cur_x = p->start_x = x; p->cur_y = p->start_y = y; p->has_cur = 1;
}

static void g2d_path_line(g2d_path *p, double x, double y) {
    if (!p->has_cur || p->n_subs == 0) { g2d_path_move(p, x, y); return; }
    if (p->subs[p->n_subs - 1].cerrado) g2d_path_move(p, p->cur_x, p->cur_y);
    g2d_sub_add_pt(&p->subs[p->n_subs - 1], x, y);
    p->cur_x = x; p->cur_y = y;
}

static void g2d_path_cubic(g2d_path *p, double x1, double y1, double x2, double y2, double x3, double y3) {
    if (!p->has_cur || p->n_subs == 0) g2d_path_move(p, x1, y1);
    else if (p->subs[p->n_subs - 1].cerrado) g2d_path_move(p, p->cur_x, p->cur_y);
    double x0 = p->cur_x, y0 = p->cur_y;
    g2d_subpath *s = &p->subs[p->n_subs - 1];
    for (int k = 1; k <= 24; k++) {
        double t = (double)k / 24.0, u = 1.0 - t;
        double x = u*u*u*x0 + 3.0*u*u*t*x1 + 3.0*u*t*t*x2 + t*t*t*x3;
        double y = u*u*u*y0 + 3.0*u*u*t*y1 + 3.0*u*t*t*y2 + t*t*t*y3;
        g2d_sub_add_pt(s, x, y);
    }
    p->cur_x = x3; p->cur_y = y3;
}

static void g2d_path_close(g2d_path *p) {
    if (p->n_subs > 0) {
        p->subs[p->n_subs - 1].cerrado = 1;
        p->cur_x = p->start_x; p->cur_y = p->start_y;
    }
}

static void g2d_path_rect(g2d_path *p, double x, double y, double w, double h) {
    g2d_subpath *s = g2d_path_nuevo_sub(p, 1);
    g2d_sub_add_pt(s, x, y);
    g2d_sub_add_pt(s, x + w, y);
    g2d_sub_add_pt(s, x + w, y + h);
    g2d_sub_add_pt(s, x, y + h);
    p->cur_x = p->start_x = x; p->cur_y = p->start_y = y; p->has_cur = 1;
}

/* Rasterizador exacto por scanlines en espacio de muestras (idéntico a corrientes.zona) */
static int g2d_zona_polis(const g2d_path *polis_m, int w, int h, int par_impar, int *f0_out, int *c0_out, int *mh_out, int *mw_out, uint8_t **mask_out) {
    *f0_out = 0; *c0_out = 0; *mh_out = 0; *mw_out = 0; *mask_out = NULL;
    if (!polis_m || polis_m->n_subs == 0) return 0;
    double xmin = 1e30, xmax = -1e30, ymin = 1e30, ymax = -1e30;
    int total_pts = 0;
    for (int s = 0; s < polis_m->n_subs; s++) {
        const g2d_subpath *sp = &polis_m->subs[s];
        if (sp->n < 2) continue;
        total_pts += sp->n;
        for (int i = 0; i < sp->n; i++) {
            double x = sp->x[i], y = sp->y[i];
            if (x < xmin) xmin = x;
            if (x > xmax) xmax = x;
            if (y < ymin) ymin = y;
            if (y > ymax) ymax = y;
        }
    }
    if (total_pts < 2 || xmax < 0.0 || xmin >= (double)w || ymax < 0.0 || ymin >= (double)h) return 0;
    int f0 = (int)floor(fmax(0.0, fmin((double)h, ymin)));
    int f1 = (int)ceil(fmax(0.0, fmin((double)h, ymax))) + 1; if (f1 > h) f1 = h;
    int c0 = (int)floor(fmax(0.0, fmin((double)w, xmin)));
    int c1 = (int)ceil(fmax(0.0, fmin((double)w, xmax))) + 1; if (c1 > w) c1 = w;
    if (f1 <= f0 || c1 <= c0) return 0;
    int mh = f1 - f0, mw = c1 - c0;
    int32_t *v = (int32_t *)calloc((size_t)mh * (size_t)(mw + 1), sizeof(int32_t));
    uint8_t *m = (uint8_t *)malloc((size_t)mh * (size_t)mw);
    if (!v || !m) { free(v); free(m); return 0; }
    for (int s = 0; s < polis_m->n_subs; s++) {
        const g2d_subpath *sp = &polis_m->subs[s];
        if (sp->n < 2) continue;
        for (int i = 0; i < sp->n; i++) {
            int j = (i + 1 < sp->n) ? (i + 1) : 0;
            double ax = sp->x[i], ay = sp->y[i], bx = sp->x[j], by = sp->y[j];
            if (ay == by) continue;
            double dlo = ceil(fmin(ay, by) - 0.5), dhi = ceil(fmax(ay, by) - 0.5);
            int lo = (dlo <= (double)f0) ? f0 : ((dlo >= (double)f1) ? f1 : (int)dlo);
            int hi = (dhi <= (double)f0) ? f0 : ((dhi >= (double)f1) ? f1 : (int)dhi);
            int dir = (by > ay) ? 1 : -1;
            double inv_dy = (bx - ax) / (by - ay);
            for (int fila = lo; fila < hi; fila++) {
                double x = ax + ((double)fila + 0.5 - ay) * inv_dy;
                int col = (int)ceil(x - 0.5);
                if (col < c0) col = c0; else if (col > c1) col = c1;
                v[(size_t)(fila - f0) * (size_t)(mw + 1) + (size_t)(col - c0)] += dir;
            }
        }
    }
    for (int r = 0; r < mh; r++) {
        int32_t acc = 0;
        const int32_t *vr = v + (size_t)r * (size_t)(mw + 1);
        uint8_t *mr = m + (size_t)r * (size_t)mw;
        for (int c = 0; c < mw; c++) {
            acc += vr[c];
            mr[c] = par_impar ? (uint8_t)((acc & 1) != 0) : (uint8_t)(acc != 0);
        }
    }
    free(v);
    *f0_out = f0; *c0_out = c0; *mh_out = mh; *mw_out = mw; *mask_out = m;
    return 1;
}

static void g2d_sub_orientar_derecho(g2d_subpath *s) {
    if (!s || s->n < 3) return;
    double sum = 0.0;
    for (int i = 0; i < s->n; i++) {
        int j = (i + 1 < s->n) ? (i + 1) : 0;
        sum += s->x[i] * s->y[j] - s->y[i] * s->x[j];
    }
    if (sum < 0.0) {
        for (int i = 0, j = s->n - 1; i < j; i++, j--) {
            double tx = s->x[i], ty = s->y[i];
            s->x[i] = s->x[j]; s->y[i] = s->y[j];
            s->x[j] = tx; s->y[j] = ty;
        }
    }
}

static void g2d_add_disco(g2d_path *out, double cx, double cy, double r) {
    if (r <= 1e-6) return;
    const int n = 48;
    const double pi2 = 6.28318530717958647692;
    double corr = sqrt(sin(pi2 / (double)n) / (pi2 / (double)n));
    double rc = r / corr;
    g2d_subpath *s = g2d_path_nuevo_sub(out, 1);
    for (int i = 0; i < n; i++) {
        double t = (double)i * pi2 / (double)n;
        g2d_sub_add_pt(s, cx + rc * cos(t), cy + rc * sin(t));
    }
    g2d_sub_orientar_derecho(s);
}

static void g2d_add_quad_derecho(g2d_path *out, double x0, double y0, double x1, double y1, double x2, double y2, double x3, double y3) {
    g2d_subpath *s = g2d_path_nuevo_sub(out, 1);
    g2d_sub_add_pt(s, x0, y0); g2d_sub_add_pt(s, x1, y1);
    g2d_sub_add_pt(s, x2, y2); g2d_sub_add_pt(s, x3, y3);
    g2d_sub_orientar_derecho(s);
}

static void g2d_add_tri_derecho(g2d_path *out, double x0, double y0, double x1, double y1, double x2, double y2) {
    g2d_subpath *s = g2d_path_nuevo_sub(out, 1);
    g2d_sub_add_pt(s, x0, y0); g2d_sub_add_pt(s, x1, y1); g2d_sub_add_pt(s, x2, y2);
    g2d_sub_orientar_derecho(s);
}

static void g2d_contorno_trazo_sub(const double *px, const double *py, int n_in, double ancho, int remate, int union_j, int cerrado, double inglete, g2d_path *out) {
    if (n_in <= 0 || ancho <= 1e-6) return;
    double r = ancho * 0.5;
    if (n_in == 1) {
        if (remate == 1) g2d_add_disco(out, px[0], py[0], r);
        return;
    }
    /* Filtrar vertices consecutivos duplicados */
    double *vx = (double *)malloc((size_t)n_in * sizeof(double));
    double *vy = (double *)malloc((size_t)n_in * sizeof(double));
    if (!vx || !vy) { free(vx); free(vy); return; }
    int n = 0;
    double min_step = (n_in > 500) ? 1.2 : 1e-6;
    for (int i = 0; i < n_in; i++) {
        if (n == 0 || i == n_in - 1 || hypot(px[i] - vx[n - 1], py[i] - vy[n - 1]) > min_step) {
            vx[n] = px[i]; vy[n] = py[i]; n++;
        }
    }
    if (cerrado && n > 1 && hypot(vx[0] - vx[n - 1], py[0] - vy[n - 1]) <= 1e-6) n--;
    if (n <= 1) {
        if (remate == 1) g2d_add_disco(out, px[0], py[0], r);
        free(vx); free(vy); return;
    }
    int n_segs = cerrado ? n : (n - 1);
    double *dx = (double *)malloc((size_t)n_segs * sizeof(double));
    double *dy = (double *)malloc((size_t)n_segs * sizeof(double));
    if (!dx || !dy) { free(vx); free(vy); free(dx); free(dy); return; }
    for (int i = 0; i < n_segs; i++) {
        int j = (i + 1) % n;
        double lx = vx[j] - vx[i], ly = vy[j] - vy[i];
        double l = hypot(lx, ly);
        if (l > 1e-9) { dx[i] = lx / l; dy[i] = ly / l; }
        else { dx[i] = 1.0; dy[i] = 0.0; }
    }
    for (int i = 0; i < n_segs; i++) {
        int j = (i + 1) % n;
        double ax = vx[i], ay = vy[i], bx = vx[j], by = vy[j];
        double d_x = dx[i], d_y = dy[i];
        double nx = -d_y * r, ny = d_x * r;
        if (remate == 2 && !cerrado) {
            if (i == 0) { ax -= d_x * r; ay -= d_y * r; }
            if (i == n_segs - 1) { bx += d_x * r; by += d_y * r; }
        }
        g2d_add_quad_derecho(out, ax + nx, ay + ny, bx + nx, by + ny, bx - nx, by - ny, ax - nx, ay - ny);
    }
    if (remate == 1 && !cerrado) {
        g2d_add_disco(out, vx[0], vy[0], r);
        g2d_add_disco(out, vx[n - 1], vy[n - 1], r);
    }
    int n_joins = cerrado ? n_segs : (n_segs - 1);
    for (int i = 0; i < n_joins; i++) {
        int i2 = (i + 1) % n_segs;
        double d1x = dx[i], d1y = dy[i], d2x = dx[i2], d2y = dy[i2];
        double p_x = vx[(i + 1) % n], p_y = vy[(i + 1) % n];
        double cruz = d1x * d2y - d1y * d2x;
        double coseno = d1x * d2x + d1y * d2y;
        if (fabs(cruz) < 1e-9 && coseno > 0.0) continue;
        if (union_j == 1) {
            g2d_add_disco(out, p_x, p_y, r);
            continue;
        }
        double lado = (cruz > 0.0) ? -1.0 : 1.0;
        double n1x = -d1y * r * lado, n1y = d1x * r * lado;
        double n2x = -d2y * r * lado, n2y = d2x * r * lado;
        double mitad = sqrt(fmax(0.0, (1.0 + coseno) * 0.5));
        if (union_j == 0 && mitad > 1e-9 && (1.0 / mitad) <= inglete && (1.0 + coseno) > 1e-9) {
            double mx = p_x + (n1x + n2x) / (1.0 + coseno);
            double my = p_y + (n1y + n2y) / (1.0 + coseno);
            g2d_add_quad_derecho(out, p_x, p_y, p_x + n1x, p_y + n1y, mx, my, p_x + n2x, p_y + n2y);
        } else {
            g2d_add_tri_derecho(out, p_x, p_y, p_x + n1x, p_y + n1y, p_x + n2x, p_y + n2y);
        }
    }
    free(vx); free(vy); free(dx); free(dy);
}

static void g2d_trazar_subpath_con_guiones(const double *px, const double *py, int n, int cerrado, double ancho, int remate, int union_j, double inglete, const double *guion_in, int n_guion_in, double fase_in, g2d_path *out) {
    if (n <= 0 || ancho <= 1e-6) return;
    if (!guion_in || n_guion_in <= 0) {
        g2d_contorno_trazo_sub(px, py, n, ancho, remate, union_j, cerrado, inglete, out);
        return;
    }
    /* Caso especial: lineas de puntos [0 hueco] d con remate redondo (trazo punteado) */
    if (n_guion_in == 2 && guion_in[0] <= 1e-6 && guion_in[1] > 1e-6) {
        if (remate != 1) return;
        double hueco = guion_in[1];
        double fase = fmod(fase_in, hueco); if (fase < 0.0) fase += hueco;
        double falta = (fase > 1e-9) ? (hueco - fase) : 0.0;
        int n_segs = cerrado ? n : (n - 1);
        for (int s = 0; s < n_segs; s++) {
            double ax = px[s], ay = py[s], bx = px[(s + 1) % n], by = py[(s + 1) % n];
            double largo = hypot(bx - ax, by - ay);
            if (largo <= 1e-9) continue;
            double dx = (bx - ax) / largo, dy = (by - ay) / largo;
            double x = falta; int n_d_it = 0;
            while (x <= largo + 1e-9 && ++n_d_it <= 1024) {
                g2d_add_disco(out, ax + dx * x, ay + dy * x, ancho * 0.5);
                x += hueco;
            }
            falta = x - largo;
        }
        return;
    }
    double guion[64]; int ng = 0;
    if (n_guion_in % 2 == 1) {
        for (int k = 0; k < 2 * n_guion_in && k < 64; k++) guion[ng++] = guion_in[k % n_guion_in];
    } else {
        for (int k = 0; k < n_guion_in && k < 64; k++) guion[ng++] = guion_in[k];
    }
    double sum_g = 0.0;
    for (int k = 0; k < ng; k++) sum_g += guion[k];
    double ymin_s = 1e30, ymax_s = -1e30;
    for (int i = 0; i < n; i++) {
        if (py[i] < ymin_s) ymin_s = py[i];
        if (py[i] > ymax_s) ymax_s = py[i];
    }
    if (sum_g <= 1e-5 || (remate == 2 && ng == 2 && guion[1] <= ancho)) {
        g2d_contorno_trazo_sub(px, py, n, ancho, remate, union_j, cerrado, inglete, out);
        return;
    }
    double queda = fmod(fase_in, sum_g); if (queda < 0.0) queda += sum_g;
    int ig = 0;
    while (ng > 0 && ((guion[ig] > 1e-6 && queda >= guion[ig]) || (guion[ig] <= 1e-6 && queda > 1e-6))) {
        queda -= guion[ig];
        ig = (ig + 1) % ng;
    }
    double falta = guion[ig] - queda;
    double tx[512], ty[512]; int nt = 0;
    if ((ig % 2) == 0) {
        if (guion[ig] <= 1e-5 && remate == 1) g2d_add_disco(out, px[0], py[0], ancho * 0.5);
        tx[0] = px[0]; ty[0] = py[0]; nt = 1;
    }
    int n_segs = cerrado ? n : (n - 1);
    for (int s = 0; s < n_segs; s++) {
        double ax = px[s], ay = py[s], bx = px[(s + 1) % n], by = py[(s + 1) % n];
        double largo = hypot(bx - ax, by - ay);
        if (largo <= 1e-9) continue;
        double x = 0.0; int n_s_it = 0;
        while (largo - x > falta && ++n_s_it <= 2048) {
            x += falta;
            double p_x = ax + (bx - ax) * (x / largo);
            double p_y = ay + (by - ay) * (x / largo);
            if ((ig % 2) == 0) {
                if (guion[ig] <= 1e-5 && remate == 1) {
                    g2d_add_disco(out, p_x, p_y, ancho * 0.5);
                } else {
                    if (nt < 512) { tx[nt] = p_x; ty[nt] = p_y; nt++; }
                    if (nt >= 2) g2d_contorno_trazo_sub(tx, ty, nt, ancho, remate, union_j, 0, inglete, out);
                }
                nt = 0;
            } else {
                tx[0] = p_x; ty[0] = p_y; nt = 1;
            }
            ig = (ig + 1) % ng;
            falta = guion[ig];
        }
        falta -= (largo - x);
        if ((ig % 2) == 0 && nt > 0 && nt < 512) {
            tx[nt] = bx; ty[nt] = by; nt++;
        }
    }
    if ((ig % 2) == 0 && nt >= 2) {
        g2d_contorno_trazo_sub(tx, ty, nt, ancho, remate, union_j, 0, inglete, out);
    }
}

static inline uint16_t g2d_u16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static inline int16_t  g2d_s16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static inline uint32_t g2d_u32(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3]; }

typedef struct {
    const uint8_t *sfnt; size_t len;
    uint32_t off_head, off_hhea, off_hmtx, off_loca, off_glyf, off_cmap;
    uint16_t upem, n_hmetrics, n_glyphs;
    int loca_long;
} g2d_ttf;

static int g2d_ttf_init(g2d_ttf *v, const uint8_t *buf, size_t len) {
    memset(v, 0, sizeof(*v));
    if (!buf || len < 64) return -1;
    v->sfnt = buf; v->len = len;
    uint16_t num_t = g2d_u16(buf + 4);
    if (12u + (size_t)num_t * 16u > len) return -1;
    for (uint16_t i = 0; i < num_t; i++) {
        const uint8_t *rec = buf + 12 + i * 16;
        uint32_t off = g2d_u32(rec + 8), tlen = g2d_u32(rec + 12);
        if ((size_t)off + (size_t)tlen > len) continue;
        if (memcmp(rec, "head", 4) == 0 && tlen >= 54) v->off_head = off;
        else if (memcmp(rec, "hhea", 4) == 0 && tlen >= 36) v->off_hhea = off;
        else if (memcmp(rec, "hmtx", 4) == 0) v->off_hmtx = off;
        else if (memcmp(rec, "loca", 4) == 0) v->off_loca = off;
        else if (memcmp(rec, "glyf", 4) == 0) v->off_glyf = off;
        else if (memcmp(rec, "cmap", 4) == 0) v->off_cmap = off;
        else if (memcmp(rec, "maxp", 4) == 0 && tlen >= 6) v->n_glyphs = g2d_u16(buf + off + 4);
    }
    if (!v->off_head || !v->off_hmtx || !v->off_loca || !v->off_glyf) return -1;
    v->upem = g2d_u16(buf + v->off_head + 18);
    if (v->upem == 0) v->upem = 1000;
    v->loca_long = (g2d_s16(buf + v->off_head + 50) == 1);
    v->n_hmetrics = v->off_hhea ? g2d_u16(buf + v->off_hhea + 34) : 1;
    return 0;
}

static uint16_t g2d_ttf_adv(const g2d_ttf *v, int gid) {
    int k = (gid < (int)v->n_hmetrics) ? gid : ((int)v->n_hmetrics - 1);
    if (k < 0) k = 0;
    size_t pos = (size_t)v->off_hmtx + (size_t)k * 4u;
    return (pos + 2 <= v->len) ? g2d_u16(v->sfnt + pos) : v->upem;
}

static int g2d_ttf_cmap(const g2d_ttf *v, uint32_t code) {
    if (!v->off_cmap || v->off_cmap + 4 > v->len) return (int)code;
    const uint8_t *cm = v->sfnt + v->off_cmap;
    size_t max_cm = v->len - v->off_cmap;
    uint16_t n_sub = g2d_u16(cm + 2);
    uint32_t sub_f4 = 0, sub_f12 = 0, sub_f6 = 0, sub_f0 = 0;
    for (uint16_t i = 0; i < n_sub && 4u + (size_t)(i + 1) * 8u <= max_cm; i++) {
        uint32_t so = g2d_u32(cm + 4 + i * 8 + 4);
        if (so + 4 > max_cm) continue;
        uint16_t fmt = g2d_u16(cm + so);
        if (fmt == 12) sub_f12 = so;
        else if (fmt == 4 && !sub_f4) sub_f4 = so;
        else if (fmt == 6 && !sub_f6) sub_f6 = so;
        else if (fmt == 0 && !sub_f0) sub_f0 = so;
    }
    if (sub_f12 && sub_f12 + 16 <= max_cm) {
        const uint8_t *s = cm + sub_f12;
        uint32_t ng = g2d_u32(s + 12);
        for (uint32_t i = 0; i < ng && sub_f12 + 16u + (size_t)(i + 1) * 12u <= max_cm; i++) {
            uint32_t sc = g2d_u32(s + 16 + i * 12), ec = g2d_u32(s + 16 + i * 12 + 4), sg = g2d_u32(s + 16 + i * 12 + 8);
            if (code >= sc && code <= ec) return (int)(sg + (code - sc));
        }
    }
    if (sub_f4 && code <= 0xFFFFu && sub_f4 + 14 <= max_cm) {
        const uint8_t *s = cm + sub_f4;
        uint16_t segX2 = g2d_u16(s + 6);
        uint16_t nseg = segX2 / 2;
        if (sub_f4 + 16u + (size_t)nseg * 8u <= max_cm) {
            const uint8_t *endC = s + 14;
            const uint8_t *startC = endC + 2 + segX2;
            const uint8_t *idDelta = startC + segX2;
            const uint8_t *idRangeOff = idDelta + segX2;
            for (uint16_t i = 0; i < nseg; i++) {
                uint16_t ec = g2d_u16(endC + i * 2), sc = g2d_u16(startC + i * 2);
                if (code >= sc && code <= ec) {
                    int16_t d = g2d_s16(idDelta + i * 2);
                    uint16_t ro = g2d_u16(idRangeOff + i * 2);
                    if (ro == 0) return (int)((code + (uint16_t)d) & 0xFFFFu);
                    size_t goff = (size_t)(idRangeOff + i * 2 - cm) + ro + (size_t)(code - sc) * 2u;
                    if (goff + 2 <= max_cm) {
                        uint16_t g = g2d_u16(cm + goff);
                        return g ? (int)((g + (uint16_t)d) & 0xFFFFu) : 0;
                    }
                }
            }
        }
    }
    if (sub_f6 && sub_f6 + 10 <= max_cm) {
        const uint8_t *s = cm + sub_f6;
        uint16_t fc = g2d_u16(s + 6), ec = g2d_u16(s + 8);
        if (code >= fc && code < (uint32_t)(fc + ec) && sub_f6 + 10u + (size_t)(code - fc + 1) * 2u <= max_cm) {
            return (int)g2d_u16(s + 10 + (code - fc) * 2);
        }
    }
    if (sub_f0 && code < 256 && sub_f0 + 6 + code < max_cm) return cm[sub_f0 + 6 + code];
    return 0;
}

static int g_ttf_comp_budget = 0;
static void g2d_ttf_glyph_to_path(const g2d_ttf *v, int gid, const double m[6], g2d_path *out, int depth) {
    if (depth == 0) g_ttf_comp_budget = 256;
    if (depth > 6 || gid < 0 || gid >= (int)v->n_glyphs || --g_ttf_comp_budget < 0) return;
    uint32_t a = 0, b = 0;
    if (v->loca_long) {
        size_t p = (size_t)v->off_loca + (size_t)gid * 4u;
        if (p + 8 > v->len) return;
        a = g2d_u32(v->sfnt + p); b = g2d_u32(v->sfnt + p + 4);
    } else {
        size_t p = (size_t)v->off_loca + (size_t)gid * 2u;
        if (p + 4 > v->len) return;
        a = (uint32_t)g2d_u16(v->sfnt + p) * 2u; b = (uint32_t)g2d_u16(v->sfnt + p + 2) * 2u;
    }
    if (b <= a || (size_t)v->off_glyf + (size_t)b > v->len) return;
    const uint8_t *g = v->sfnt + v->off_glyf + a;
    size_t glen = (size_t)(b - a);
    if (glen < 10) return;
    int16_t nc = g2d_s16(g);
    if (nc < 0) {
        size_t p = 10;
        while (p + 4 <= glen) {
            uint16_t fl = g2d_u16(g + p), comp = g2d_u16(g + p + 2); p += 4;
            double dx = 0, dy = 0;
            if (fl & 1) { if (p + 4 > glen) break; dx = g2d_s16(g + p); dy = g2d_s16(g + p + 2); p += 4; }
            else { if (p + 2 > glen) break; dx = (int8_t)g[p]; dy = (int8_t)g[p + 1]; p += 2; }
            double ca = 1.0, cb = 0.0, cc = 0.0, cd = 1.0;
            if (fl & 8) { if (p + 2 > glen) break; ca = cd = g2d_s16(g + p) / 16384.0; p += 2; }
            else if (fl & 0x40) { if (p + 4 > glen) break; ca = g2d_s16(g + p) / 16384.0; cd = g2d_s16(g + p + 2) / 16384.0; p += 4; }
            else if (fl & 0x80) { if (p + 8 > glen) break; ca = g2d_s16(g + p)/16384.0; cb = g2d_s16(g + p + 2)/16384.0; cc = g2d_s16(g + p + 4)/16384.0; cd = g2d_s16(g + p + 6)/16384.0; p += 8; }
            if (!(fl & 2)) { dx = 0; dy = 0; }
            double mc[6] = {ca, cb, cc, cd, dx, dy}, mn[6];
            g2d_mat_mul(mc, m, mn);
            if ((int)comp != gid) g2d_ttf_glyph_to_path(v, (int)comp, mn, out, depth + 1);
            if (!(fl & 0x20)) break;
        }
        return;
    }
    if (nc == 0 || 10u + (size_t)nc * 2u + 2u > glen) return;
    uint16_t fins[128];
    if (nc > 128) nc = 128;
    for (int i = 0; i < nc; i++) fins[i] = g2d_u16(g + 10 + i * 2);
    size_t p = 10u + (size_t)nc * 2u;
    uint16_t ins_len = g2d_u16(g + p); p += 2u + ins_len;
    int npt = (int)fins[nc - 1] + 1;
    if (npt <= 0 || npt > 2048 || p > glen) return;
    uint8_t flags[2048]; int nf = 0;
    while (nf < npt && p < glen) {
        uint8_t f = g[p++]; flags[nf++] = f;
        if ((f & 8) && p < glen) {
            uint8_t rep = g[p++];
            while (rep-- > 0 && nf < npt) flags[nf++] = f;
        }
    }
    int16_t xs[2048], ys[2048]; int16_t cur = 0;
    for (int i = 0; i < npt; i++) {
        uint8_t f = flags[i];
        if (f & 2) { if (p < glen) { int d = g[p++]; cur = (int16_t)(cur + ((f & 16) ? d : -d)); } }
        else if (!(f & 16)) { if (p + 2 <= glen) { cur = (int16_t)(cur + g2d_s16(g + p)); p += 2; } }
        xs[i] = cur;
    }
    cur = 0;
    for (int i = 0; i < npt; i++) {
        uint8_t f = flags[i];
        if (f & 4) { if (p < glen) { int d = g[p++]; cur = (int16_t)(cur + ((f & 32) ? d : -d)); } }
        else if (!(f & 32)) { if (p + 2 <= glen) { cur = (int16_t)(cur + g2d_s16(g + p)); p += 2; } }
        ys[i] = cur;
    }
    int ini = 0;
    for (int c = 0; c < nc; c++) {
        int fin = (int)fins[c];
        int cnt = fin - ini + 1;
        if (cnt <= 0 || cnt > 1024) { ini = fin + 1; continue; }
        double rx[1028], ry[1028]; uint8_t ron[1028];
        int k_on = -1;
        for (int i = 0; i < cnt; i++) if (flags[ini + i] & 1) { k_on = i; break; }
        int m_pts = 0;
        if (k_on < 0) {
            rx[0] = 0.5 * (xs[ini] + xs[ini + (1 % cnt)]);
            ry[0] = 0.5 * (ys[ini] + ys[ini + (1 % cnt)]);
            ron[0] = 1; m_pts = 1;
            for (int i = 1; i <= cnt; i++) {
                rx[m_pts] = xs[ini + (i % cnt)]; ry[m_pts] = ys[ini + (i % cnt)]; ron[m_pts] = 0; m_pts++;
            }
        } else {
            for (int i = 0; i < cnt; i++) {
                int idx = ini + ((k_on + i) % cnt);
                rx[m_pts] = xs[idx]; ry[m_pts] = ys[idx]; ron[m_pts] = flags[idx] & 1; m_pts++;
            }
        }
        rx[m_pts] = rx[0]; ry[m_pts] = ry[0]; ron[m_pts] = ron[0];
        g2d_subpath *sp = g2d_path_nuevo_sub(out, 1);
        double x0 = m[0] * rx[0] + m[2] * ry[0] + m[4];
        double y0 = m[1] * rx[0] + m[3] * ry[0] + m[5];
        g2d_sub_add_pt(sp, x0, y0);
        int i = 1;
        while (i <= m_pts) {
            double x = rx[i], y = ry[i];
            if (ron[i]) {
                g2d_sub_add_pt(sp, m[0] * x + m[2] * y + m[4], m[1] * x + m[3] * y + m[5]);
                i++;
            } else {
                double nx = (i + 1 <= m_pts) ? rx[i + 1] : rx[0];
                double ny = (i + 1 <= m_pts) ? ry[i + 1] : ry[0];
                int non = (i + 1 <= m_pts) ? ron[i + 1] : ron[0];
                double fx = non ? nx : 0.5 * (x + nx);
                double fy = non ? ny : 0.5 * (y + ny);
                double p0x = sp->x[sp->n - 1], p0y = sp->y[sp->n - 1];
                double cx_t = m[0] * x + m[2] * y + m[4], cy_t = m[1] * x + m[3] * y + m[5];
                double fx_t = m[0] * fx + m[2] * fy + m[4], fy_t = m[1] * fx + m[3] * fy + m[5];
                for (int s = 1; s <= 8; s++) {
                    double t = (double)s / 8.0, u = 1.0 - t;
                    g2d_sub_add_pt(sp, u*u*p0x + 2.0*u*t*cx_t + t*t*fx_t, u*u*p0y + 2.0*u*t*cy_t + t*t*fy_t);
                }
                i += non ? 2 : 1;
            }
        }
        ini = fin + 1;
    }
}

static inline const uint8_t *g2d_skip_ws(const uint8_t *p, const uint8_t *fin) {
    while (p < fin) {
        if (*p <= 0x20u) p++;
        else if (*p == 0x25u) { while (p < fin && *p != 0x0Au && *p != 0x0Du) p++; }
        else break;
    }
    return p;
}

static inline int g2d_leer_num(const uint8_t **cur, const uint8_t *fin, double *out) {
    const uint8_t *p = g2d_skip_ws(*cur, fin);
    if (p >= fin) return 0;
    int neg = 0;
    if (*p == 0x2Du) { neg = 1; p++; } else if (*p == 0x2Bu) { p++; }
    if (p >= fin || (!isdigit(*p) && !(*p == 0x2Eu && p + 1 < fin && isdigit(p[1])))) return 0;
    double v = 0.0; int dg = 0;
    while (p < fin && isdigit(*p)) { v = v * 10.0 + (double)(*p - 0x30u); p++; dg++; }
    if (p < fin && *p == 0x2Eu) {
        p++;
        double f = 0.1;
        while (p < fin && isdigit(*p)) { v += (double)(*p - 0x30u) * f; f *= 0.1; p++; dg++; }
    }
    if (!dg) return 0;
    if (p < fin && (*p == 0x65u || *p == 0x45u)) {
        const uint8_t *pe = p + 1; int eneg = 0;
        if (pe < fin && (*pe == 0x2Du || *pe == 0x2Bu)) { eneg = (*pe == 0x2Du); pe++; }
        if (pe < fin && isdigit(*pe)) {
            int ex = 0;
            while (pe < fin && isdigit(*pe)) { ex = ex * 10 + (int)(*pe - 0x30u); pe++; }
            v *= pow(10.0, eneg ? -ex : ex);
            p = pe;
        }
    }
    *out = neg ? -v : v;
    *cur = p;
    return 1;
}

static thp_vista g2d_acotar_cabecera_dicc(thp_vista v) {
    if (!v.ptr || v.tam == 0) return v;
    if (v.tam > 262144u) v.tam = 262144u;
    for (size_t k = 0; k + 6u <= v.tam; k++) {
        if (memcmp(v.ptr + k, "stream", 6) == 0 && (k == 0 || v.ptr[k - 1] != 0x64u)) {
            v.tam = k;
            break;
        }
    }
    return v;
}

static const uint8_t *g2d_fin_valor_compuesto(const uint8_t *p, const uint8_t *fin) {
    p = g2d_skip_ws(p, fin);
    if (p >= fin) return fin;
    if (p + 1 < fin && p[0] == 0x3Cu && p[1] == 0x3Cu) {
        int d = 1; p += 2;
        while (p + 1 < fin && d > 0) {
            if (p[0] == 0x3Cu && p[1] == 0x3Cu) { d++; p += 2; }
            else if (p[0] == 0x3Eu && p[1] == 0x3Eu) { d--; p += 2; }
            else p++;
        }
        return p;
    }
    if (*p == 0x5Bu) {
        int d = 1; p++;
        while (p < fin && d > 0) {
            if (*p == 0x5Bu) d++;
            else if (*p == 0x5Du) d--;
            p++;
        }
        return p;
    }
    if (*p == 0x28u) {
        int d = 1; p++;
        while (p < fin && d > 0) {
            if (*p == 0x5Cu && p + 1 < fin) { p += 2; continue; }
            if (*p == 0x28u) d++;
            else if (*p == 0x29u) d--;
            p++;
        }
        return p;
    }
    if (*p == 0x3Cu) {
        while (p < fin && *p != 0x3Eu) p++;
        return (p < fin) ? (p + 1) : fin;
    }
    const uint8_t *p0_vc = p;
    if (*p == 0x2Fu) p++;
    while (p < fin && *p > 0x20u && *p != 0x2Fu && *p != 0x3Cu && *p != 0x3Eu && *p != 0x5Bu && *p != 0x5Du && *p != 0x28u && *p != 0x29u) p++;
    if (p == p0_vc && p < fin) p++;
    return p;
}


static const uint8_t *g2d_buscar_clave_superficial(thp_vista v, const char *clave) {
    if (!v.ptr || v.tam == 0 || !clave) return NULL;
    size_t clen = strlen(clave);
    const uint8_t *q = v.ptr, *qfin = v.ptr + v.tam;
    int d_lvl = 0;
    while (q + clen <= qfin) {
        if (*q == 0x25u) { while (q < qfin && *q != 0x0Au && *q != 0x0Du) q++; continue; }
        if (*q == 0x28u) {
            int par = 1; q++;
            while (q < qfin && par > 0) {
                if (*q == 0x5Cu && q + 1 < qfin) { q += 2; continue; }
                if (*q == 0x28u) par++; else if (*q == 0x29u) par--;
                q++;
            }
            continue;
        }
        if (q + 1 < qfin && q[0] == 0x3Cu && q[1] == 0x3Cu) { d_lvl++; q += 2; continue; }
        if (q + 1 < qfin && q[0] == 0x3Eu && q[1] == 0x3Eu) { d_lvl--; q += 2; continue; }
        if (d_lvl <= 1 && memcmp(q, clave, clen) == 0) {
            uint8_t post = (q + clen < qfin) ? q[clen] : 0x20u;
            if (post <= 0x20u || post == 0x2Fu || post == 0x3Cu || post == 0x5Bu) return q + clen;
        }
        q++;
    }
    return NULL;
}

static int g2d_leer_vector_superficial(const thp_documento *doc, thp_vista v, const char *clave, double *out_arr, int max_n) {
    const uint8_t *pk = g2d_buscar_clave_superficial(v, clave);
    if (!pk) return 0;
    const uint8_t *fin = v.ptr + v.tam;
    const uint8_t *p = g2d_skip_ws(pk, fin);
    const uint8_t *p1 = g2d_fin_valor_compuesto(p, fin);
    /* Build a tiny view containing only key + value so thp_leer_vector_reales reads exactly this one */
    const uint8_t *kstart = pk - strlen(clave);
    thp_vista vsub = {kstart, (size_t)(p1 - kstart)};
    return thp_leer_vector_reales(doc, vsub, clave, out_arr, max_n);
}

static int g2d_parse_ref_at(const uint8_t *p, const uint8_t *fin, const uint8_t **after_out) {
    p = g2d_skip_ws(p, fin);
    if (p >= fin || !isdigit(*p)) return -1;
    long v1 = 0;
    while (p < fin && isdigit(*p)) { v1 = v1 * 10L + (long)(*p - 0x30u); p++; }
    const uint8_t *q = g2d_skip_ws(p, fin);
    if (q < fin && isdigit(*q)) {
        while (q < fin && isdigit(*q)) q++;
        q = g2d_skip_ws(q, fin);
        if (q < fin && *q == 0x52u) {
            if (after_out) *after_out = q + 1;
            return (v1 > 0 && v1 <= INT_MAX) ? (int)v1 : -1;
        }
    }
    return -1;
}

/* Busca en vres (y si no en vres_fallback) la categoria /Cat (ej. "/Font", "/XObject", "/ExtGState", "/ColorSpace", "/Pattern", "/Shading") y dentro "/nombre". Devuelve la vista del objeto/diccionario/array y opcionalmente *oid_out */
static thp_vista g2d_resolver_recurso(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const char *cat, const char *nombre, int *oid_out) {
    if (oid_out) *oid_out = -1;
    thp_vista tris[2] = { g2d_acotar_cabecera_dicc(vctx), g2d_acotar_cabecera_dicc(vpag_fb) };
    size_t nlen = strlen(nombre);
    for (int t = 0; t < 2; t++) {
        thp_vista v = tris[t];
        if (!v.ptr || v.tam == 0) continue;
        /* Si v tiene /Resources, bajar a /Resources */
        const uint8_t *pr = thp_buscar_clave(v, "/Resources");
        thp_vista vr = v;
        if (pr) {
            const uint8_t *fin_v = v.ptr + v.tam;
            int id_r = g2d_parse_ref_at(pr, fin_v, NULL);
            if (id_r > 0 && doc) vr = g2d_acotar_cabecera_dicc(thp_resolver_objeto(doc, id_r));
            else {
                const uint8_t *p0 = g2d_skip_ws(pr, fin_v);
                const uint8_t *p1 = g2d_fin_valor_compuesto(p0, fin_v);
                vr = (thp_vista){p0, (size_t)(p1 - p0)};
            }
        }
        const uint8_t *pc = NULL;
        {
            size_t clen = strlen(cat);
            const uint8_t *q = vr.ptr, *qfin = vr.ptr + vr.tam;
            int d_lvl = 0;
            while (q + clen <= qfin) {
                if (*q == 0x25u) { while (q < qfin && *q != 0x0Au && *q != 0x0Du) q++; continue; }
                if (q + 1 < qfin && q[0] == 0x3Cu && q[1] == 0x3Cu) { d_lvl++; q += 2; continue; }
                if (q + 1 < qfin && q[0] == 0x3Eu && q[1] == 0x3Eu) { d_lvl--; q += 2; continue; }
                if (d_lvl <= 1 && memcmp(q, cat, clen) == 0) {
                    uint8_t post = (q + clen < qfin) ? q[clen] : 0x20u;
                    if (post <= 0x20u || post == 0x2Fu || post == 0x3Cu || post == 0x5Bu) { pc = q + clen; break; }
                }
                q++;
            }
        }
        if (!pc) continue;
        const uint8_t *fin_vr = (pc >= vr.ptr && pc <= vr.ptr + vr.tam) ? (vr.ptr + vr.tam) : (v.ptr + v.tam);
        thp_vista vc = {pc, (size_t)(fin_vr - pc)};
        int id_c = g2d_parse_ref_at(pc, fin_vr, NULL);
        if (id_c > 0 && doc) {
            vc = g2d_acotar_cabecera_dicc(thp_resolver_objeto(doc, id_c));
            if (vc.ptr && vc.tam >= 2) {
                const uint8_t *q0 = vc.ptr, *qf = vc.ptr + vc.tam;
                while (q0 + 1 < qf && !(q0[0] == 0x3Cu && q0[1] == 0x3Cu)) q0++;
                if (q0 + 1 < qf) vc = (thp_vista){q0, (size_t)(qf - q0)};
            }
        } else {
            const uint8_t *c0 = g2d_skip_ws(pc, fin_vr);
            const uint8_t *c1 = g2d_fin_valor_compuesto(c0, fin_vr);
            vc = (thp_vista){c0, (size_t)(c1 - c0)};
        }
        if (!vc.ptr || vc.tam < 2) continue;
        const uint8_t *p = vc.ptr, *fin = vc.ptr + vc.tam;
        if (p + 1 < fin && p[0] == 0x3Cu && p[1] == 0x3Cu) p += 2;
        while (p < fin) {
            p = g2d_skip_ws(p, fin);
            if (p >= fin || (*p == 0x3Eu && p + 1 < fin && p[1] == 0x3Eu)) break;
            if (*p != 0x2Fu) { p = g2d_fin_valor_compuesto(p, fin); continue; }
            p++;
            const uint8_t *k0 = p;
            while (p < fin && *p > 0x20u && *p != 0x2Fu && *p != 0x3Cu && *p != 0x3Eu && *p != 0x5Bu && *p != 0x5Du && *p != 0x28u) p++;
            size_t kl = (size_t)(p - k0);
            p = g2d_skip_ws(p, fin);
            if (kl == nlen && memcmp(k0, nombre, nlen) == 0) {
                int id_val = g2d_parse_ref_at(p, fin, NULL);
                if (id_val > 0 && doc) {
                    if (oid_out) *oid_out = id_val;
                    return g2d_acotar_cabecera_dicc(thp_resolver_objeto(doc, id_val));
                }
                const uint8_t *v1 = g2d_fin_valor_compuesto(p, fin);
                return (thp_vista){p, (size_t)(v1 - p)};
            }
            const uint8_t *after_r = NULL;
            if (g2d_parse_ref_at(p, fin, &after_r) > 0 && after_r) p = after_r;
            else p = g2d_fin_valor_compuesto(p, fin);
        }
    }
    return (thp_vista){NULL, 0};
}

/* Evaluador general de funciones PDF (FunctionType 0, 2, 3, 4) */
static int g_fn_depth = 0;
static void g2d_eval_funcion(const thp_documento *doc, thp_vista vfn, int oid_fn, const double *in_vals, int n_in, float *out_vals, int n_out) {
    for (int k = 0; k < n_out; k++) out_vals[k] = 0.0f;
    if (!vfn.ptr || vfn.tam == 0 || g_fn_depth > 8) return;
    g_fn_depth++;
    thp_vista vd = g2d_acotar_cabecera_dicc(vfn);
    long ftype = 2;
    {
        const uint8_t *pft = g2d_buscar_clave_superficial(vd, "/FunctionType");
        if (pft) {
            thp_vista vft = {pft - 13, (size_t)(vd.ptr + vd.tam - (pft - 13))};
            if (vft.tam > 48u) vft.tam = 48u;
            ftype = thp_leer_entero_clave(doc, vft, "/FunctionType", 2);
        } else {
            ftype = thp_leer_entero_clave(doc, vd, "/FunctionType", 2);
        }
    }
    double dom[8] = {0, 1, 0, 1, 0, 1, 0, 1};
    (void)thp_leer_vector_reales(doc, vd, "/Domain", dom, 2 * n_in);
    double x = in_vals[0];
    if (x < dom[0]) x = dom[0]; else if (x > dom[1]) x = dom[1];
    double t_norm = (dom[1] > dom[0]) ? ((x - dom[0]) / (dom[1] - dom[0])) : 0.0;

    if (ftype == 2) {
        double c0[4] = {0, 0, 0, 0}, c1[4] = {1, 1, 1, 1}, n_exp = 1.0;
        int nc0 = thp_leer_vector_reales(doc, vd, "/C0", c0, 4);
        int nc1 = thp_leer_vector_reales(doc, vd, "/C1", c1, 4);
        (void)thp_leer_vector_reales(doc, vd, "/N", &n_exp, 1);
        if (nc0 == 0) { c0[0] = c0[1] = c0[2] = 0.0; }
        if (nc1 == 0) { c1[0] = c1[1] = c1[2] = 1.0; }
        double tn = pow(fmax(0.0, fmin(1.0, t_norm)), n_exp);
        for (int k = 0; k < n_out; k++) {
            out_vals[k] = (float)(c0[k] + tn * (c1[k] - c0[k]));
        }
    } else if (ftype == 0 && oid_fn > 0 && doc) {
        double sz_a[4] = {2, 1, 1, 1};
        (void)thp_leer_vector_reales(doc, vd, "/Size", sz_a, 4);
        int n_samp = (int)sz_a[0];
        if (n_samp < 2) n_samp = 2;
        static const thp_documento *c_f0_doc = NULL;
        static int c_f0_oid = -1;
        static uint8_t *c_f0_buf = NULL;
        static size_t c_f0_len = 0;
        if (c_f0_doc != doc || c_f0_oid != oid_fn) {
            free(c_f0_buf);
            c_f0_buf = thp_extraer_flujo_objeto(doc, oid_fn, &c_f0_len, NULL);
            c_f0_doc = doc; c_f0_oid = oid_fn;
        }
        if (c_f0_buf && c_f0_len >= (size_t)(n_samp * n_out)) {
            double pos = t_norm * (double)(n_samp - 1);
            int i0 = (int)floor(pos);
            if (i0 < 0) i0 = 0; else if (i0 >= n_samp - 1) i0 = n_samp - 2;
            double f = pos - (double)i0;
            for (int k = 0; k < n_out; k++) {
                double v0 = c_f0_buf[i0 * n_out + k] / 255.0;
                double v1 = c_f0_buf[(i0 + 1) * n_out + k] / 255.0;
                out_vals[k] = (float)(v0 + f * (v1 - v0));
            }
        }
    } else if (ftype == 3) {
        int max_b = 4096;
        double *bnds = (double *)malloc((size_t)max_b * sizeof(double));
        double *enc = (double *)malloc((size_t)(max_b * 2 + 2) * sizeof(double));
        int nb = bnds ? thp_leer_vector_reales(doc, vd, "/Bounds", bnds, max_b) : 0;
        int ne = enc ? thp_leer_vector_reales(doc, vd, "/Encode", enc, max_b * 2 + 2) : 0;
        int k_sub = 0;
        double b0 = dom[0], b1 = dom[1];
        if (bnds && nb > 0) {
            int lo = 0, hi = nb;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (x < bnds[mid]) hi = mid; else lo = mid + 1;
            }
            k_sub = lo;
            if (lo > 0) b0 = bnds[lo - 1];
            if (lo < nb) b1 = bnds[lo];
        }
        double e0 = (enc && 2 * k_sub + 1 < ne) ? enc[2 * k_sub] : 0.0;
        double e1 = (enc && 2 * k_sub + 1 < ne) ? enc[2 * k_sub + 1] : 1.0;
        free(bnds); free(enc);
        double u = (b1 > b0) ? (e0 + ((x - b0) / (b1 - b0)) * (e1 - e0)) : e0;
        const uint8_t *pf = thp_buscar_clave(vd, "/Functions");
        if (pf) {
            const uint8_t *p = g2d_skip_ws(pf, vd.ptr + vd.tam), *fin = vd.ptr + vd.tam;
            if (p < fin && *p == 0x5Bu) p++;
            for (int idx = 0; idx <= k_sub && p < fin; idx++) {
                p = g2d_skip_ws(p, fin);
                if (p >= fin || *p == 0x5Du) break;
                const uint8_t *after_r = NULL;
                int id_sub = g2d_parse_ref_at(p, fin, &after_r);
                if (id_sub > 0 && doc) {
                    if (idx == k_sub) {
                        g2d_eval_funcion(doc, thp_resolver_objeto(doc, id_sub), id_sub, &u, 1, out_vals, n_out);
                        break;
                    }
                    p = after_r;
                } else {
                    const uint8_t *p1 = g2d_fin_valor_compuesto(p, fin);
                    if (idx == k_sub) {
                        g2d_eval_funcion(doc, (thp_vista){p, (size_t)(p1 - p)}, -1, &u, 1, out_vals, n_out);
                        break;
                    }
                    p = p1;
                }
            }
        }
    } else if (ftype == 4 && oid_fn > 0 && doc) {
        size_t flen = 0;
        uint8_t *fbuf = thp_extraer_flujo_objeto(doc, oid_fn, &flen, NULL);
        if (fbuf && flen > 0) {
            double st[64]; int sp = 0;
            for (int k = 0; k < n_in && k < 8; k++) st[sp++] = in_vals[k];
            const char *f0 = (const char *)fbuf, *f1 = f0 + flen;
            while (f0 < f1 && *f0 != 0x7B) f0++;
            if (f0 < f1 && *f0 == 0x7B) f0++;
            thp_ps4_exec_tokens(f0, f1, st, &sp);
            if (sp >= n_out) {
                for (int k = 0; k < n_out; k++) out_vals[k] = (float)fmax(0.0, fmin(1.0, st[sp - n_out + k]));
            }
        }
        free(fbuf);
    }
    g_fn_depth--;
}

static thp_vista g2d_resolver_subclave_dicc(const thp_documento *doc, thp_vista vd, const char *clave, int *oid_out) {
    if (oid_out) *oid_out = -1;
    vd = g2d_acotar_cabecera_dicc(vd);
    const uint8_t *p = thp_buscar_clave(vd, clave);
    if (!p) return (thp_vista){NULL, 0};
    const uint8_t *fin = vd.ptr + vd.tam;
    int id_r = g2d_parse_ref_at(p, fin, NULL);
    if (id_r > 0 && doc) {
        if (oid_out) *oid_out = id_r;
        return thp_resolver_objeto(doc, id_r);
    }
    const uint8_t *p0 = g2d_skip_ws(p, fin);
    const uint8_t *p1 = g2d_fin_valor_compuesto(p0, fin);
    return (thp_vista){p0, (size_t)(p1 - p0)};
}

static void g2d_pintar_sombreado_en_zona(const thp_documento *doc, thp_vista vsh, int id_sh, const double m_sh_to_samp[6], int f0, int c0, int mh, int mw, const uint8_t *zona_m, g2d_lienzo *lienzo, float alfa, int bm, const uint8_t *recorte, const float *smask) {
    if (!vsh.ptr || vsh.tam == 0) return;
    if (!zona_m && recorte && mh == 0 && mw == 0) {
        int by0 = lienzo->h, by1 = 0, bx0 = lienzo->w, bx1 = 0;
        for (int y = 0; y < lienzo->h; y++) {
            const uint8_t *rw = recorte + (size_t)y * (size_t)lienzo->w;
            for (int x = 0; x < lienzo->w; x++) if (rw[x]) { if (y < by0) by0 = y; if (y + 1 > by1) by1 = y + 1; if (x < bx0) bx0 = x; if (x + 1 > bx1) bx1 = x + 1; }
        }
        if (by1 <= by0 || bx1 <= bx0) return;
        f0 = by0; c0 = bx0; mh = by1 - by0; mw = bx1 - bx0;
    }
    thp_vista vd = g2d_acotar_cabecera_dicc(vsh);
    long sht = thp_leer_entero_clave(doc, vd, "/ShadingType", 2);
    int sh_es_sep = 0, oid_sep_fn = -1;
    thp_vista vsh_sep_fn = {NULL, 0};
    const uint8_t *p_sh_cs = thp_buscar_clave(vd, "/ColorSpace");
    if (p_sh_cs) {
        thp_vista vcs_sh = {p_sh_cs, (size_t)(vd.ptr + vd.tam - p_sh_cs)};
        if (vcs_sh.tam > 512u) vcs_sh.tam = 512u;
        const uint8_t *psep = thp_buscar_clave(vcs_sh, "/Separation");
        if (psep) {
            sh_es_sep = 1;
            const uint8_t *pf_fin = vcs_sh.ptr + vcs_sh.tam;
            const uint8_t *pd = (const uint8_t *)memmem(psep, (size_t)(pf_fin - psep), "<<", 2);
            if (pd) {
                const uint8_t *q = pd; int d = 0;
                while (q < pf_fin) {
                    if (*q == 0x3Cu && q + 1 < pf_fin && q[1] == 0x3Cu) { d++; q += 2; continue; }
                    if (*q == 0x3Eu && q + 1 < pf_fin && q[1] == 0x3Eu) { d--; q += 2; if (d == 0) break; continue; }
                    q++;
                }
                vsh_sep_fn.ptr = pd; vsh_sep_fn.tam = (size_t)(q - pd);
            } else {
                const uint8_t *pr = (const uint8_t *)memmem(psep, (size_t)(pf_fin - psep), " 0 R", 4);
                if (pr) {
                    const uint8_t *q = pr; while (q > psep && isdigit(q[-1])) q--;
                    oid_sep_fn = (int)strtol((const char *)q, NULL, 10);
                    if (oid_sep_fn > 0) vsh_sep_fn = thp_resolver_objeto(doc, oid_sep_fn);
                }
            }
        }
    }
    int n_ch = sh_es_sep ? 1 : (thp_buscar_clave(vd, "/DeviceGray") ? 1 : 3);
    int oid_fn = -1;
    thp_vista vfn = g2d_resolver_subclave_dicc(doc, vd, "/Function", &oid_fn);

    int y_ini = zona_m ? f0 : 0, y_fin = zona_m ? (f0 + mh) : lienzo->h;
    int x_ini = zona_m ? c0 : 0, x_fin = zona_m ? (c0 + mw) : lienzo->w;
    if (!zona_m && recorte) {
        int r_y0 = lienzo->h, r_y1 = 0, r_x0 = lienzo->w, r_x1 = 0;
        for (int y = 0; y < lienzo->h; y++) {
            const uint8_t *rr = recorte + (size_t)y * (size_t)lienzo->w;
            for (int x = 0; x < lienzo->w; x++) {
                if (rr[x]) {
                    if (y < r_y0) r_y0 = y;
                    if (y + 1 > r_y1) r_y1 = y + 1;
                    if (x < r_x0) r_x0 = x;
                    if (x + 1 > r_x1) r_x1 = x + 1;
                }
            }
        }
        if (r_y1 <= r_y0 || r_x1 <= r_x0) return;
        y_ini = r_y0; y_fin = r_y1; x_ini = r_x0; x_fin = r_x1;
    }

    if ((sht == 4 || sht == 5) && id_sh > 0 && doc) {
        size_t stam = 0;
        uint8_t *sbuf = thp_extraer_flujo_objeto(doc, id_sh, &stam, NULL);
        double dec[12] = {-128, 128, -128, 128, 0, 1, 0, 1, 0, 1, 0, 1};
        (void)thp_leer_vector_reales(doc, vd, "/Decode", dec, 10);
        double s_bb[4] = {-1e9, -1e9, 1e9, 1e9};
        int has_sbb = (thp_leer_vector_reales(doc, vd, "/BBox", s_bb, 4) == 4);
        double inv_m[6];
        if (sbuf && stam >= 7 && g2d_mat_inv(m_sh_to_samp, inv_m)) {
            typedef struct { double x, y; float c[3]; } vtx_t;
            typedef struct { vtx_t a, b, c; } tri_t;
            tri_t tris[256]; int n_t = 0;
            if (sht == 5) {
                long vpr = thp_leer_entero_clave(doc, vd, "/VerticesPerRow", 2);
                if (vpr >= 2 && vpr <= 64) {
                    int nv = (int)(stam / 7u), nrows = nv / (int)vpr;
                    vtx_t vs[256];
                    for (int k = 0; k < nv && k < 256; k++) {
                        const uint8_t *p = sbuf + k * 7;
                        uint16_t qx = (uint16_t)((p[0] << 8) | p[1]), qy = (uint16_t)((p[2] << 8) | p[3]);
                        vs[k].x = dec[0] + (double)qx * (dec[1] - dec[0]) / 65535.0;
                        vs[k].y = dec[2] + (double)qy * (dec[3] - dec[2]) / 65535.0;
                        vs[k].c[0] = (float)(dec[4] + (p[4] / 255.0) * (dec[5] - dec[4]));
                        vs[k].c[1] = (float)(dec[6] + (p[5] / 255.0) * (dec[7] - dec[6]));
                        vs[k].c[2] = (float)(dec[8] + (p[6] / 255.0) * (dec[9] - dec[8]));
                    }
                    for (int j = 0; j < nrows - 1; j++) {
                        for (int i = 0; i < (int)vpr - 1 && n_t + 2 <= 256; i++) {
                            int i00 = j * (int)vpr + i, i01 = i00 + 1, i10 = i00 + (int)vpr, i11 = i10 + 1;
                            tris[n_t++] = (tri_t){vs[i00], vs[i01], vs[i10]};
                            tris[n_t++] = (tri_t){vs[i01], vs[i10], vs[i11]};
                        }
                    }
                }
            } else {
                int nv = (int)(stam / 8u);
                vtx_t va = {0}, vb = {0}; int have = 0;
                for (int k = 0; k < nv && n_t < 256; k++) {
                    const uint8_t *p = sbuf + k * 8;
                    uint8_t fl = p[0];
                    uint16_t qx = (uint16_t)((p[1] << 8) | p[2]), qy = (uint16_t)((p[3] << 8) | p[4]);
                    vtx_t vc;
                    vc.x = dec[0] + (double)qx * (dec[1] - dec[0]) / 65535.0;
                    vc.y = dec[2] + (double)qy * (dec[3] - dec[2]) / 65535.0;
                    vc.c[0] = (float)(dec[4] + (p[5] / 255.0) * (dec[5] - dec[4]));
                    vc.c[1] = (float)(dec[6] + (p[6] / 255.0) * (dec[7] - dec[6]));
                    vc.c[2] = (float)(dec[8] + (p[7] / 255.0) * (dec[9] - dec[8]));
                    if (fl == 0) {
                        if (have == 0 || have == 3) { va = vc; have = 1; }
                        else if (have == 1) { vb = vc; have = 2; }
                        else { tris[n_t++] = (tri_t){va, vb, vc}; va = vb; vb = vc; have = 3; }
                    } else if (have >= 2) {
                        if (fl == 1) { tris[n_t++] = (tri_t){va, vb, vc}; va = vb; vb = vc; have = 3; }
                        else         { tris[n_t++] = (tri_t){va, vb, vc}; vb = vc; have = 3; }
                    }
                }
            }
            for (int y = y_ini; y < y_fin; y++) {
                double sy = (double)y + 0.5;
                for (int x = x_ini; x < x_fin; x++) {
                    if (zona_m && !zona_m[(size_t)(y - f0) * (size_t)mw + (size_t)(x - c0)]) continue;
                    size_t idx_s = (size_t)y * (size_t)lienzo->w + (size_t)x;
                    if (recorte && !recorte[idx_s]) continue;
                    double sx = (double)x + 0.5;
                    double u = inv_m[0] * sx + inv_m[2] * sy + inv_m[4];
                    double v = inv_m[1] * sx + inv_m[3] * sy + inv_m[5];
                    if (has_sbb && (u < s_bb[0] || u > s_bb[2] || v < s_bb[1] || v > s_bb[3])) continue;
                    float rgb[3] = {0, 0, 0}; int hit = 0;
                    for (int t = 0; t < n_t; t++) {
                        double ax = tris[t].a.x, ay = tris[t].a.y;
                        double bx = tris[t].b.x, by = tris[t].b.y;
                        double cx = tris[t].c.x, cy = tris[t].c.y;
                        double d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
                        if (fabs(d) < 1e-12) continue;
                        double wa = ((by - cy) * (u - cx) + (cx - bx) * (v - cy)) / d;
                        double wb = ((cy - ay) * (u - cx) + (ax - cx) * (v - cy)) / d;
                        double wc = 1.0 - wa - wb;
                        if (wa >= -1e-5 && wb >= -1e-5 && wc >= -1e-5) {
                            for (int k = 0; k < 3; k++)
                                rgb[k] = (float)(wa * tris[t].a.c[k] + wb * tris[t].b.c[k] + wc * tris[t].c.c[k]);
                            hit = 1;
                        }
                    }
                    if (hit) g2d_mezclar_muestra(lienzo, x, y, rgb, alfa, bm, recorte, smask);
                }
            }
            free(sbuf);
            return;
        }
        free(sbuf);
    }
    if (sht >= 6 && sht <= 7 && id_sh > 0 && doc) {
        size_t stam = 0;
        uint8_t *sbuf = thp_extraer_flujo_objeto(doc, id_sh, &stam, NULL);
        float c_m[3] = {0, 0, 0};
        if (sbuf && stam >= 7) {
            long bpf = thp_leer_entero_clave(doc, vd, "/BitsPerFlag", (sht == 5) ? 0 : 8);
            long bpc = thp_leer_entero_clave(doc, vd, "/BitsPerCoordinate", 16);
            long n_cd = (sht == 4 || sht == 5) ? 2 : ((sht == 6) ? 24 : 32);
            size_t off_c = (size_t)((bpf + n_cd * bpc + 7) / 8);
            if (off_c + 3u <= stam) {
                c_m[0] = sbuf[off_c+0] / 255.0f; c_m[1] = sbuf[off_c+1] / 255.0f; c_m[2] = sbuf[off_c+2] / 255.0f;
            }
        }
        free(sbuf);
        for (int y = y_ini; y < y_fin; y++) {
            for (int x = x_ini; x < x_fin; x++) {
                if (zona_m && !zona_m[(size_t)(y - f0) * (size_t)mw + (size_t)(x - c0)]) continue;
                g2d_mezclar_muestra(lienzo, x, y, c_m, alfa, bm, recorte, smask);
            }
        }
        return;
    }

    double m_local[6] = {1, 0, 0, 1, 0, 0};
    if (sht == 1) (void)thp_leer_vector_reales(doc, vd, "/Matrix", m_local, 6);
    double m_tot[6], inv[6];
    g2d_mat_mul(m_local, m_sh_to_samp, m_tot);
    if (!g2d_mat_inv(m_tot, inv)) return;

    if (sht == 1) {
        double dom[4] = {0, 1, 0, 1};
        (void)thp_leer_vector_reales(doc, vd, "/Domain", dom, 4);
        /* Pre-cargar codigo PostScript si FunctionType 4 para no descomprimir por cada muestra */
        uint8_t *ps_buf = NULL; size_t ps_len = 0;
        const char *ps0 = NULL, *ps1 = NULL;
        long ftype = vfn.ptr ? thp_leer_entero_clave(doc, g2d_acotar_cabecera_dicc(vfn), "/FunctionType", 2) : 2;
        if (ftype == 4 && oid_fn > 0 && doc) {
            ps_buf = thp_extraer_flujo_objeto(doc, oid_fn, &ps_len, NULL);
            if (ps_buf && ps_len > 0) {
                ps0 = (const char *)ps_buf; ps1 = ps0 + ps_len;
                while (ps0 < ps1 && *ps0 != 0x7B) ps0++;
                if (ps0 < ps1 && *ps0 == 0x7B) ps0++;
            }
        }
        int step_s = 1;
        size_t area_sh = (size_t)(y_fin - y_ini) * (size_t)(x_fin - x_ini);
        if (ps0) {
            if (area_sh > 400000u) step_s = (ps1 - ps0 > 400) ? 16 : 4;
            else if (ps1 - ps0 > 1024) step_s = 4;
        }
        for (int y = y_ini; y < y_fin; y += step_s) {
            double sy = (double)y + 0.5 * step_s;
            for (int x = x_ini; x < x_fin; x += step_s) {
                if (zona_m && !zona_m[(size_t)(y - f0) * (size_t)mw + (size_t)(x - c0)]) continue;
                size_t idx_s = (size_t)y * (size_t)lienzo->w + (size_t)x;
                if (recorte && !recorte[idx_s]) continue;
                double sx = (double)x + 0.5 * step_s;
                double u = inv[0] * sx + inv[2] * sy + inv[4];
                double v = inv[1] * sx + inv[3] * sy + inv[5];
                if (u < dom[0] || u > dom[1] || v < dom[2] || v > dom[3]) continue;
                float rgb[3] = {0, 0, 0};
                if (ps0) {
                    double st[64] = {u, v}; int sp = 2;
                    thp_ps4_exec_tokens(ps0, ps1, st, &sp);
                    if (sp >= n_ch) {
                        for (int k = 0; k < n_ch; k++) rgb[k] = (float)fmax(0.0, fmin(1.0, st[sp - n_ch + k]));
                    }
                } else {
                    double uv[2] = {u, v};
                    g2d_eval_funcion(doc, vfn, oid_fn, uv, 2, rgb, n_ch);
                }
                if (n_ch == 1) rgb[1] = rgb[2] = rgb[0];
                for (int dy_s = 0; dy_s < step_s && y + dy_s < y_fin; dy_s++)
                    for (int dx_s = 0; dx_s < step_s && x + dx_s < x_fin; dx_s++)
                        g2d_mezclar_muestra(lienzo, x + dx_s, y + dy_s, rgb, alfa, bm, recorte, smask);
            }
        }
        free(ps_buf);
    } else if (sht == 2) {
        double crd[4] = {0, 0, 1, 0};
        (void)thp_leer_vector_reales(doc, vd, "/Coords", crd, 4);
        double x0 = crd[0], y0 = crd[1], x1 = crd[2], y1 = crd[3];
        double dx = x1 - x0, dy = y1 - y0, denom = dx * dx + dy * dy;
        if (denom < 1e-12) return;
        double s_dom[2] = {0.0, 1.0};
        (void)thp_leer_vector_reales(doc, vd, "/Domain", s_dom, 2);
        const uint8_t *p_ext = thp_buscar_clave(vd, "/Extend");
        int ext_on = 1;
        if (p_ext) {
            const uint8_t *q_e = g2d_skip_ws(p_ext, vd.ptr + vd.tam);
            if (q_e + 12 <= vd.ptr + vd.tam && memcmp(q_e, "[false", 6) == 0) ext_on = 0;
        }
        float lut[1025][3];
        for (int i = 0; i <= 1024; i++) {
            double t = s_dom[0] + (s_dom[1] - s_dom[0]) * ((double)i / 1024.0);
            g2d_eval_funcion(doc, vfn, oid_fn, &t, 1, lut[i], n_ch);
            if (sh_es_sep && vsh_sep_fn.ptr) {
                double tv = (double)lut[i][0];
                g2d_eval_funcion(doc, vsh_sep_fn, oid_sep_fn, &tv, 1, lut[i], 3);
            } else if (n_ch == 1) lut[i][1] = lut[i][2] = lut[i][0];
        }
        int has_bg = (thp_buscar_clave(vd, "/Background") != NULL && !thp_buscar_clave(vd, "/Extend"));
        double bg_c[3] = {1, 1, 1};
        if (has_bg) (void)thp_leer_vector_reales(doc, vd, "/Background", bg_c, 3);
        int step_s = (!zona_m && (y_fin - y_ini) * (x_fin - x_ini) > 400000) ? 4 : 1;
        for (int y = y_ini; y < y_fin; y += step_s) {
            double sy = (double)y + 0.5 * step_s;
            for (int x = x_ini; x < x_fin; x += step_s) {
                if (zona_m && !zona_m[(size_t)(y - f0) * (size_t)mw + (size_t)(x - c0)]) continue;
                size_t idx_s = (size_t)y * (size_t)lienzo->w + (size_t)x;
                if (recorte && !recorte[idx_s]) continue;
                double sx = (double)x + 0.5 * step_s;
                double u = inv[0] * sx + inv[2] * sy + inv[4];
                double v = inv[1] * sx + inv[3] * sy + inv[5];
                double t = ((u - x0) * dx + (v - y0) * dy) / denom;
                const float *c_use = NULL;
                float bc[3];
                if (!ext_on && !has_bg && (t < 0.0 || t > 1.0)) continue;
                if (has_bg && (t < 0.0 || t > 1.0)) {
                    bc[0] = (float)bg_c[0]; bc[1] = (float)bg_c[1]; bc[2] = (float)bg_c[2];
                    c_use = bc;
                } else {
                    if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
                    c_use = lut[(int)llround(t * 1024.0)];
                }
                for (int dy_s = 0; dy_s < step_s && y + dy_s < y_fin; dy_s++)
                    for (int dx_s = 0; dx_s < step_s && x + dx_s < x_fin; dx_s++)
                        g2d_mezclar_muestra(lienzo, x + dx_s, y + dy_s, c_use, alfa, bm, recorte, smask);
            }
        }
    } else if (sht == 3) {
        double crd[6] = {0, 0, 0, 0, 0, 1};
        (void)thp_leer_vector_reales(doc, vd, "/Coords", crd, 6);
        double x0 = crd[0], y0 = crd[1], r0 = crd[2], x1 = crd[3], y1 = crd[4], r1 = crd[5];
        double dx = x1 - x0, dy = y1 - y0, dr = r1 - r0;
        double a_q = dx * dx + dy * dy - dr * dr;
        double s_dom3[2] = {0.0, 1.0};
        (void)thp_leer_vector_reales(doc, vd, "/Domain", s_dom3, 2);
        const uint8_t *p_ext3 = thp_buscar_clave(vd, "/Extend");
        int ext3_on = 1;
        if (p_ext3) {
            const uint8_t *q_e3 = g2d_skip_ws(p_ext3, vd.ptr + vd.tam);
            if (q_e3 + 12 <= vd.ptr + vd.tam && memcmp(q_e3, "[false", 6) == 0) ext3_on = 0;
        }
        float lut[1025][3];
        for (int i = 0; i <= 1024; i++) {
            double t = s_dom3[0] + (s_dom3[1] - s_dom3[0]) * ((double)i / 1024.0);
            g2d_eval_funcion(doc, vfn, oid_fn, &t, 1, lut[i], n_ch);
            if (sh_es_sep && vsh_sep_fn.ptr) {
                double tv = (double)lut[i][0];
                g2d_eval_funcion(doc, vsh_sep_fn, oid_sep_fn, &tv, 1, lut[i], 3);
            } else if (n_ch == 1) lut[i][1] = lut[i][2] = lut[i][0];
        }
        for (int y = y_ini; y < y_fin; y++) {
            double sy = (double)y + 0.5;
            for (int x = x_ini; x < x_fin; x++) {
                if (zona_m && !zona_m[(size_t)(y - f0) * (size_t)mw + (size_t)(x - c0)]) continue;
                size_t idx_s = (size_t)y * (size_t)lienzo->w + (size_t)x;
                if (recorte && !recorte[idx_s]) continue;
                double sx = (double)x + 0.5;
                double u = inv[0] * sx + inv[2] * sy + inv[4] - x0;
                double v = inv[1] * sx + inv[3] * sy + inv[5] - y0;
                double b_q = u * dx + v * dy + r0 * dr;
                double c_q = u * u + v * v - r0 * r0;
                double t = 0.0;
                if (fabs(a_q) < 1e-12) {
                    t = (fabs(b_q) > 1e-12) ? (c_q / (2.0 * b_q)) : 0.0;
                } else {
                    double disc = fmax(0.0, b_q * b_q - a_q * c_q);
                    double sd = sqrt(disc);
                    double t1 = (b_q + sd) / a_q, t2 = (b_q - sd) / a_q;
                    t = (r0 + t1 * dr >= 0.0 && (t1 >= t2 || r0 + t2 * dr < 0.0)) ? t1 : t2;
                    if (dr > 0.0 && a_q < 0.0) t = (b_q - sd) / a_q;
                }
                if (!ext3_on && (t < 0.0 || t > 1.0)) continue;
                if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
                int li = (int)llround(t * 1024.0);
                g2d_mezclar_muestra(lienzo, x, y, lut[li], alfa, bm, recorte, smask);
            }
        }
    }
}

extern void thp_jpeg_decode_full(const uint8_t *jpg, size_t jlen, int inv_cmyk, uint8_t **rgb_out, int *w_out, int *h_out);
static void g2d_decodificar_jpeg_simple(const uint8_t *jpg, size_t jlen, uint8_t **rgb_out, int *w_out, int *h_out) {
    thp_jpeg_decode_full(jpg, jlen, 0, rgb_out, w_out, h_out); if (*rgb_out) return;
    *rgb_out = NULL; *w_out = 0; *h_out = 0;
    uint8_t qt[4][64]; memset(qt, 16, sizeof(qt));
    static const uint8_t zz[64] = {
         0, 1, 8,16, 9, 2, 3,10,17,24,32,25,18,11, 4, 5,
        12,19,26,33,40,48,41,34,27,20,13, 6, 7,14,21,28,
        35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,
        58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63
    };
    typedef struct { int n_codes[17]; uint8_t syms[256]; int max_code[17], val_ptr[17]; } huff_t;
    huff_t dc_h[4], ac_h[4]; memset(dc_h, 0, sizeof(dc_h)); memset(ac_h, 0, sizeof(ac_h));
    int w = 0, h = 0, ncomp = 1, dri = 0;
    int td[4] = {0,0,0,0}, ta[4] = {0,0,0,0}, tq[4] = {0,0,0,0};
    size_t i = 0, ecs = 0;
    while (i + 4 < jlen) {
        if (jpg[i] != 0xFFu) { i++; continue; }
        uint8_t mk = jpg[i + 1];
        if (mk == 0xD8u || mk == 0xD9u || (mk >= 0xD0u && mk <= 0xD7u)) { i += 2; continue; }
        uint16_t sl = (uint16_t)((jpg[i + 2] << 8) | jpg[i + 3]);
        if (sl < 2 || i + 2 + sl > jlen) break;
        const uint8_t *s = jpg + i + 4;
        if (mk == 0xDBu && sl >= 67) {
            int id = s[0] & 3;
            for (int k = 0; k < 64; k++) qt[id][zz[k]] = s[1 + k];
        } else if (mk == 0xC0u) {
            h = (s[1] << 8) | s[2]; w = (s[3] << 8) | s[4];
            ncomp = s[5]; if (ncomp > 4) ncomp = 4;
            for (int c = 0; c < ncomp; c++) tq[c] = s[6 + c * 3 + 2] & 3;
        } else if (mk == 0xDDu && sl >= 4) {
            dri = (s[0] << 8) | s[1];
        } else if (mk == 0xC4u && sl >= 19) {
            size_t pos = 0;
            while (pos + 17 <= (size_t)(sl - 2)) {
                int tc = (s[pos] >> 4) & 1, th = s[pos] & 3, tot = 0;
                for (int l = 0; l < 16; l++) tot += s[pos + 1 + l];
                if (pos + 17 + (size_t)tot > (size_t)(sl - 2)) break;
                huff_t *ht = tc ? &ac_h[th] : &dc_h[th];
                memset(ht, 0, sizeof(*ht));
                int p = 0, code = 0;
                for (int l = 1; l <= 16; l++) {
                    int n = s[pos + l]; ht->n_codes[l] = n;
                    if (n == 0) ht->max_code[l] = -1;
                    else {
                        ht->val_ptr[l] = p;
                        for (int k = 0; k < n && p < 256; k++, p++) ht->syms[p] = s[pos + 17 + p];
                        ht->max_code[l] = code + n - 1; code += n;
                    }
                    code <<= 1;
                }
                pos += 17 + (size_t)tot;
            }
        } else if (mk == 0xDAu) {
            int ns = s[0];
            for (int c = 0; c < ns && c < 4; c++) {
                int cid = s[1 + c * 2] - 1;
                if (cid >= 0 && cid < 4) { td[cid] = (s[1 + c * 2 + 1] >> 4) & 3; ta[cid] = s[1 + c * 2 + 1] & 3; }
            }
            ecs = i + 2 + sl; break;
        }
        i += 2 + sl;
    }
    if (w <= 0 || h <= 0 || ecs == 0) return;
    int scale_blk = (w >= 2048 && h >= 2048) ? 1 : 0;
    int nx = (w + 7) / 8, ny = (h + 7) / 8;
    int ow = scale_blk ? nx : w, oh = scale_blk ? ny : h;
    uint8_t *rgb = (uint8_t *)calloc((size_t)ow * (size_t)oh * 3u, 1u);
    if (!rgb) return;
    const uint8_t *bp = jpg + ecs, *bfin = jpg + jlen;
    uint32_t bb = 0; int nb = 0;
    int pred[4] = {0,0,0,0}, mcu = 0;
    for (int my = 0; my < ny; my++) {
        for (int mx = 0; mx < nx; mx++, mcu++) {
            if (dri > 0 && mcu > 0 && (mcu % dri) == 0) {
                nb = 0;
                while (bp + 1 < bfin && !(bp[0] == 0xFFu && bp[1] >= 0xD0u && bp[1] <= 0xD7u)) bp++;
                if (bp + 1 < bfin && bp[0] == 0xFFu && bp[1] >= 0xD0u && bp[1] <= 0xD7u) bp += 2;
                pred[0] = pred[1] = pred[2] = pred[3] = 0;
            }
            static const uint8_t zz[64] = {
                 0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
                12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
                35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
                58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
            };
            int dc_val[4] = {0,0,0,0};
            int blk[4][64]; memset(blk, 0, sizeof(blk));
            int has_ac = 0;
            for (int c = 0; c < ncomp; c++) {
                const huff_t *hd = &dc_h[td[c]], *ha = &ac_h[ta[c]];
                int code = 0, sym = 0;
                for (int l = 1; l <= 16; l++) {
                    if (nb == 0) {
                        if (bp >= bfin) { bb = 0; nb = 8; }
                        else {
                            uint8_t b = *bp++;
                            if (b == 0xFFu) { while (bp < bfin && *bp == 0xFFu) bp++; if (bp < bfin && *bp == 0x00u) bp++; }
                            bb = b; nb = 8;
                        }
                    }
                    nb--; code = (code << 1) | (int)((bb >> nb) & 1u);
                    if (code <= hd->max_code[l]) {
                        int idx = hd->val_ptr[l] + (code - (hd->max_code[l] - hd->n_codes[l] + 1));
                        sym = (idx >= 0 && idx < 256) ? hd->syms[idx] : 0; break;
                    }
                }
                int v = 0;
                for (int b = 0; b < sym; b++) {
                    if (nb == 0) {
                        if (bp >= bfin) { bb = 0; nb = 8; }
                        else {
                            uint8_t by = *bp++;
                            if (by == 0xFFu) { while (bp < bfin && *bp == 0xFFu) bp++; if (bp < bfin && *bp == 0x00u) bp++; }
                            bb = by; nb = 8;
                        }
                    }
                    nb--; v = (v << 1) | (int)((bb >> nb) & 1u);
                }
                if (sym > 0 && v < (1 << (sym - 1))) v -= (1 << sym) - 1;
                pred[c] += v;
                dc_val[c] = pred[c] * (int)qt[tq[c]][0];
                blk[c][0] = dc_val[c];
                int k = 1;
                while (k < 64) {
                    int ac_c = 0, rs = 0;
                    for (int l = 1; l <= 16; l++) {
                        if (nb == 0) {
                            if (bp >= bfin) { bb = 0; nb = 8; }
                            else {
                                uint8_t by = *bp++;
                                if (by == 0xFFu) { while (bp < bfin && *bp == 0xFFu) bp++; if (bp < bfin && *bp == 0x00u) bp++; }
                                bb = by; nb = 8;
                            }
                        }
                        nb--; ac_c = (ac_c << 1) | (int)((bb >> nb) & 1u);
                        if (ac_c <= ha->max_code[l]) {
                            int idx = ha->val_ptr[l] + (ac_c - (ha->max_code[l] - ha->n_codes[l] + 1));
                            rs = (idx >= 0 && idx < 256) ? ha->syms[idx] : 0; break;
                        }
                    }
                    if (rs == 0x00) break;
                    if (rs == 0xF0) { k += 16; continue; }
                    k += (rs >> 4) & 15;
                    int ssss = rs & 15, av = 0;
                    for (int b = 0; b < ssss; b++) {
                        if (nb == 0) {
                            if (bp >= bfin) { bb = 0; nb = 8; }
                            else {
                                uint8_t by = *bp++;
                                if (by == 0xFFu) { while (bp < bfin && *bp == 0xFFu) bp++; if (bp < bfin && *bp == 0x00u) bp++; }
                                bb = by; nb = 8;
                            }
                        }
                        nb--; av = (av << 1) | (int)((bb >> nb) & 1u);
                    }
                    if (ssss > 0 && av < (1 << (ssss - 1))) av -= (1 << ssss) - 1;
                    if (k < 64) { blk[c][zz[k]] = av * (int)qt[tq[c]][k]; if (av != 0) has_ac = 1; }
                    k++;
                }
            }
            if (scale_blk || !has_ac) {
                double Y = 128.0 + (double)dc_val[0] / 8.0;
                uint8_t r8, g8, b8;
                if (ncomp >= 3) {
                    double Cb = (double)dc_val[1] / 8.0, Cr = (double)dc_val[2] / 8.0;
                    int r = (int)llround(Y + 1.402 * Cr), g = (int)llround(Y - 0.344136 * Cb - 0.714136 * Cr), b = (int)llround(Y + 1.772 * Cb);
                    r8 = (uint8_t)(r < 0 ? 0 : (r > 255 ? 255 : r));
                    g8 = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g));
                    b8 = (uint8_t)(b < 0 ? 0 : (b > 255 ? 255 : b));
                } else {
                    int g = (int)llround(Y);
                    r8 = g8 = b8 = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g));
                }
                if (scale_blk) {
                    uint8_t *d = rgb + ((size_t)my * (size_t)ow + (size_t)mx) * 3u;
                    d[0] = r8; d[1] = g8; d[2] = b8;
                } else {
                    for (int py = 0; py < 8 && my * 8 + py < oh; py++) {
                        for (int px = 0; px < 8 && mx * 8 + px < ow; px++) {
                            uint8_t *d = rgb + ((size_t)(my * 8 + py) * (size_t)ow + (size_t)(mx * 8 + px)) * 3u;
                            d[0] = r8; d[1] = g8; d[2] = b8;
                        }
                    }
                }
            } else {
                static const double c_lut[8][8] = {
                    {0.35355339, 0.35355339, 0.35355339, 0.35355339, 0.35355339, 0.35355339, 0.35355339, 0.35355339},
                    {0.49039264, 0.41573481, 0.27778512, 0.09754516,-0.09754516,-0.27778512,-0.41573481,-0.49039264},
                    {0.46193977, 0.19134172,-0.19134172,-0.46193977,-0.46193977,-0.19134172, 0.19134172, 0.46193977},
                    {0.41573481,-0.09754516,-0.49039264,-0.27778512, 0.27778512, 0.49039264, 0.09754516,-0.41573481},
                    {0.35355339,-0.35355339,-0.35355339, 0.35355339, 0.35355339,-0.35355339,-0.35355339, 0.35355339},
                    {0.27778512,-0.49039264, 0.09754516, 0.41573481,-0.41573481,-0.09754516, 0.49039264,-0.27778512},
                    {0.19134172,-0.46193977, 0.46193977,-0.19134172,-0.19134172, 0.46193977,-0.46193977, 0.19134172},
                    {0.09754516,-0.27778512, 0.41573481,-0.49039264, 0.49039264,-0.41573481, 0.27778512,-0.09754516}
                };
                double idct[4][64];
                for (int c = 0; c < (ncomp >= 3 ? 3 : 1); c++) {
                    double tmp[64];
                    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
                        double s = 0.0;
                        for (int u = 0; u < 8; u++) s += (double)blk[c][y*8+u] * c_lut[u][x];
                        tmp[y*8+x] = s;
                    }
                    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
                        double s = 0.0;
                        for (int v = 0; v < 8; v++) s += tmp[v*8+x] * c_lut[v][y];
                        idct[c][y*8+x] = 128.0 + s;
                    }
                }
                for (int py = 0; py < 8 && my * 8 + py < oh; py++) {
                    for (int px = 0; px < 8 && mx * 8 + px < ow; px++) {
                        double Y = idct[0][py*8+px];
                        uint8_t r8, g8, b8;
                        if (ncomp >= 3) {
                            double Cb = idct[1][py*8+px] - 128.0, Cr = idct[2][py*8+px] - 128.0;
                            int r = (int)llround(Y + 1.402 * Cr), g = (int)llround(Y - 0.344136 * Cb - 0.714136 * Cr), b = (int)llround(Y + 1.772 * Cb);
                            r8 = (uint8_t)(r < 0 ? 0 : (r > 255 ? 255 : r));
                            g8 = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g));
                            b8 = (uint8_t)(b < 0 ? 0 : (b > 255 ? 255 : b));
                        } else {
                            int g = (int)llround(Y);
                            r8 = g8 = b8 = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g));
                        }
                        uint8_t *d = rgb + ((size_t)(my * 8 + py) * (size_t)ow + (size_t)(mx * 8 + px)) * 3u;
                        d[0] = r8; d[1] = g8; d[2] = b8;
                    }
                }
            }
        }
    }
    *rgb_out = rgb; *w_out = ow; *h_out = oh;
}

static float col_fill[3] = {0.0f, 0.0f, 0.0f};
static int g2d_parse_pdf_str(const uint8_t **cur, const uint8_t *fin, uint8_t *out, int max_out);
static int g2d_parse_hex_str(const uint8_t **cur, const uint8_t *fin, uint8_t *out, int max_out);
static void g2d_pintar_imagen_xobject(const thp_documento *doc, thp_vista vxo, int id_xo, const double m_im_to_samp[6], g2d_lienzo *lienzo, float alfa, int bm, const uint8_t *recorte, const float *smask) {
    if (!vxo.ptr || id_xo <= 0 || !doc) return;
    thp_vista vd = g2d_acotar_cabecera_dicc(vxo);
    long w_im = thp_leer_entero_clave(doc, vd, "/Width", 0);
    long h_im = thp_leer_entero_clave(doc, vd, "/Height", 0);
    if (w_im <= 0 || h_im <= 0 || w_im > 65536L || h_im > 65536L) return;

    uint8_t *rgb_buf = NULL;
    int rw = (int)w_im, rh = (int)h_im;
    if (thp_buscar_clave(vd, "/DCTDecode")) {
        size_t jlen = 0;
        uint8_t *jbuf = thp_extraer_flujo_objeto(doc, id_xo, &jlen, NULL);
        int inv_k = (thp_buscar_clave(vd, "/DeviceCMYK") != NULL && thp_buscar_clave(vd, "/Decode") == NULL) ? 1 : 0;
        if (jbuf && jlen > 0) { thp_jpeg_decode_full(jbuf, jlen, inv_k, &rgb_buf, &rw, &rh); if (!rgb_buf) g2d_decodificar_jpeg_simple(jbuf, jlen, &rgb_buf, &rw, &rh); }
        free(jbuf);
    } else if (thp_buscar_clave(vd, "/JBIG2Decode")) {
        size_t jlen = 0, glen = 0;
        uint8_t *jbuf = thp_extraer_flujo_objeto(doc, id_xo, &jlen, NULL);
        int id_gl = thp_leer_ref_clave(vd, "/JBIG2Globals");
        uint8_t *gbuf = (id_gl > 0) ? thp_extraer_flujo_objeto(doc, id_gl, &glen, NULL) : NULL;
        if (jbuf && jlen > 0) {
            uint8_t *bm = thp_jbig2_decode(gbuf, glen, jbuf, jlen, rw, rh);
            if (bm) {
                rgb_buf = (uint8_t *)malloc((size_t)rw * (size_t)rh * 3u);
                if (rgb_buf) {
                    for (size_t k = 0; k < (size_t)rw * (size_t)rh; k++) {
                        uint8_t v = bm[k] ? 0u : 255u;
                        rgb_buf[k*3+0] = rgb_buf[k*3+1] = rgb_buf[k*3+2] = v;
                    }
                }
                free(bm);
            }
        }
        free(gbuf); free(jbuf);
    } else if (thp_buscar_clave(vd, "/CCITTFaxDecode")) {
        const uint8_t *pdp = thp_buscar_clave(vd, "/DecodeParms");
        thp_vista vdp = pdp ? (thp_vista){pdp, (size_t)(vd.ptr + vd.tam - pdp)} : vd;
        long k_cc = thp_leer_entero_clave(doc, vdp, "/K", -1);
        size_t clen = 0;
        uint8_t *cbuf = thp_extraer_flujo_objeto(doc, id_xo, &clen, NULL);
        if (cbuf && clen > 0) {
            uint8_t *bm = (k_cc >= 0) ? thp_t4_g3_1d_decode(cbuf, clen, rw, rh) : thp_t6_bitstream_decode(cbuf, clen, rw, rh);
            if (bm) {
                rgb_buf = (uint8_t *)malloc((size_t)rw * (size_t)rh * 3u);
                if (rgb_buf) {
                    for (size_t k = 0; k < (size_t)rw * (size_t)rh; k++) {
                        double dcc[2] = {0, 1}; (void)thp_leer_vector_reales(doc, vd, "/Decode", dcc, 2);
                        int inv_c = (dcc[0] > dcc[1]) ? 1 : 0;
                        uint8_t v = (bm[k] ^ inv_c) ? 0u : 255u;
                        rgb_buf[k*3+0] = rgb_buf[k*3+1] = rgb_buf[k*3+2] = v;
                    }
                }
                free(bm);
            }
        }
        free(cbuf);
    } else if (w_im >= 4096 && h_im >= 4096 && thp_buscar_clave(vd, "/FlateDecode") && thp_leer_entero_clave(doc, vd, "/BitsPerComponent", 8) == 8 && !thp_buscar_clave(vd, "/Indexed") && !thp_buscar_clave(vd, "/DeviceGray") && !thp_buscar_clave(vd, "/ImageMask")) {
        /* Escaneo Flate enorme (>64 Mpx, raster denso): muestrear 1 pixel cada 8x8 al vuelo con inflate */
        const uint8_t *pstm = NULL;
        thp_vista vo_full = thp_resolver_objeto(doc, id_xo);
        for (size_t k = 0; k + 6u <= vo_full.tam; k++) {
            if (memcmp(vo_full.ptr + k, "stream", 6) == 0 && (k == 0 || vo_full.ptr[k - 1] != 0x64u)) { pstm = vo_full.ptr + k + 6u; break; }
        }
        long slen = thp_leer_entero_clave(doc, vd, "/Length", 0);
        if (pstm && slen > 0) {
            if (*pstm == 0x0Du) pstm++;
            if (*pstm == 0x0Au) pstm++;
            rw = (int)(w_im / 8); rh = (int)(h_im / 8);
            rgb_buf = (uint8_t *)calloc((size_t)rw * (size_t)rh * 3u, 1u);
            size_t row_b = (size_t)w_im * 3u;
            uint8_t *row_tmp = (uint8_t *)malloc(row_b);
            z_stream zs; memset(&zs, 0, sizeof(zs));
            if (rgb_buf && row_tmp && inflateInit(&zs) == Z_OK) {
                zs.next_in = (Bytef *)(uintptr_t)pstm; zs.avail_in = (uInt)slen;
                for (long y = 0; y < h_im; y++) {
                    zs.next_out = row_tmp; zs.avail_out = (uInt)row_b;
                    while (zs.avail_out > 0) {
                        int rc = inflate(&zs, Z_NO_FLUSH);
                        if (rc != Z_OK && rc != Z_STREAM_END) break;
                        if (rc == Z_STREAM_END && zs.avail_out > 0) break;
                    }
                    if ((y & 7) == 0 && (y / 8) < rh) {
                        uint8_t *d = rgb_buf + (size_t)(y / 8) * (size_t)rw * 3u;
                        for (int bx = 0; bx < rw; bx++) {
                            d[bx*3+0] = row_tmp[bx*24+0]; d[bx*3+1] = row_tmp[bx*24+1]; d[bx*3+2] = row_tmp[bx*24+2];
                        }
                    }
                }
                (void)inflateEnd(&zs);
            }
            free(row_tmp);
        }
    } else {
        size_t ilen = 0;
        uint8_t *ibuf = thp_extraer_flujo_objeto(doc, id_xo, &ilen, NULL);
        if (ibuf && ilen > 0) {
            rgb_buf = (uint8_t *)calloc((size_t)rw * (size_t)rh * 3u, 1u);
            if (rgb_buf) {
                thp_vista vcs_im = vd;
                const uint8_t *pcs_k = thp_buscar_clave(vd, "/ColorSpace");
                if (pcs_k) {
                    int id_cs_i = g2d_parse_ref_at(pcs_k, vd.ptr + vd.tam, NULL);
                    if (id_cs_i > 0 && doc) vcs_im = g2d_acotar_cabecera_dicc(thp_resolver_objeto(doc, id_cs_i));
                    else vcs_im = (thp_vista){pcs_k, (size_t)(vd.ptr + vd.tam - pcs_k)};
                }
                int is_idx = (thp_buscar_clave(vcs_im, "/Indexed") != NULL);
                int is_cmyk = (!is_idx && thp_buscar_clave(vcs_im, "/DeviceCMYK") != NULL);
                int is_gray = (!is_idx && !is_cmyk && thp_buscar_clave(vcs_im, "/DeviceGray") != NULL);
                uint8_t pal[768]; memset(pal, 0, sizeof(pal));
                int pal_is_cmyk = 0, pal_is_lab = 0;
                if (is_idx) {
                    const uint8_t *pi = thp_buscar_clave(vcs_im, "/Indexed");
                    const uint8_t *fin_d = vcs_im.ptr + vcs_im.tam;
                    const uint8_t *q = g2d_skip_ws(pi, fin_d);
                    /* Base colorspace (puede ser /DeviceRGB, /DeviceCMYK, /DeviceGray o ref N 0 R a [/Lab ...]) */
                    if (q < fin_d && *q == 0x2Fu) {
                        if (q + 11 <= fin_d && memcmp(q, "/DeviceCMYK", 11) == 0) pal_is_cmyk = 1;
                        while (q < fin_d && *q > 0x20u && *q != 0x5Bu && *q != 0x3Cu) q++;
                    } else if (q < fin_d && isdigit(*q)) {
                        const uint8_t *ar = NULL; int id_bcs = g2d_parse_ref_at(q, fin_d, &ar);
                        if (id_bcs > 0 && ar) {
                            thp_vista vbcs = thp_resolver_objeto(doc, id_bcs);
                            if (vbcs.ptr && thp_buscar_clave(vbcs, "/Lab")) pal_is_lab = 1;
                            if (vbcs.ptr && thp_buscar_clave(vbcs, "/DeviceCMYK")) pal_is_cmyk = 1;
                            q = ar;
                        }
                    } else if (q < fin_d && *q == 0x5Bu) {
                        const uint8_t *qe = g2d_fin_valor_compuesto(q, fin_d);
                        if (memmem(q, (size_t)(qe - q), "/Lab", 4)) pal_is_lab = 1;
                        q = qe;
                    }
                    double hival_d = 255.0;
                    (void)g2d_leer_num(&q, fin_d, &hival_d);
                    q = g2d_skip_ws(q, fin_d);
                    uint8_t raw_pal[1024]; size_t rpl = 0;
                    int id_lut = g2d_parse_ref_at(q, fin_d, NULL);
                    if (id_lut > 0 && doc) {
                        size_t sl_l = 0; uint8_t *sb_l = thp_extraer_flujo_objeto(doc, id_lut, &sl_l, NULL);
                        if (sb_l) { rpl = sl_l < 1024 ? sl_l : 1024; memcpy(raw_pal, sb_l, rpl); free(sb_l); }
                    } else if (q < fin_d && *q == 0x3Cu) {
                        rpl = (size_t)g2d_parse_hex_str(&q, fin_d, raw_pal, 1024);
                    } else if (q < fin_d && *q == 0x28u) {
                        rpl = (size_t)g2d_parse_pdf_str(&q, fin_d, raw_pal, 1024);
                    }
                    for (int ci = 0; ci < 256; ci++) {
                        if (pal_is_cmyk && (size_t)(ci * 4 + 3) < rpl) {
                            double c = raw_pal[ci*4]/255.0, m = raw_pal[ci*4+1]/255.0, y = raw_pal[ci*4+2]/255.0, k = raw_pal[ci*4+3]/255.0;
                            pal[ci*3+0] = (uint8_t)llround(255.0*(1.0-c)*(1.0-k));
                            pal[ci*3+1] = (uint8_t)llround(255.0*(1.0-m)*(1.0-k));
                            pal[ci*3+2] = (uint8_t)llround(255.0*(1.0-y)*(1.0-k));
                        } else if (pal_is_lab && (size_t)(ci * 3 + 2) < rpl) {
                            double L = raw_pal[ci*3] * (100.0 / 255.0), a = (double)raw_pal[ci*3+1] - 128.0, b = (double)raw_pal[ci*3+2] - 128.0;
                            double fy = (L + 16.0) / 116.0, fx = fy + a / 500.0, fz = fy - b / 200.0;
                            double X = 0.95047 * ((fx > 0.206893) ? fx*fx*fx : (fx - 16.0/116.0)/7.787);
                            double Y = 1.00000 * ((fy > 0.206893) ? fy*fy*fy : (fy - 16.0/116.0)/7.787);
                            double Z = 1.08883 * ((fz > 0.206893) ? fz*fz*fz : (fz - 16.0/116.0)/7.787);
                            double rl = 3.2406*X - 1.5372*Y - 0.4986*Z, gl = -0.9689*X + 1.8758*Y + 0.0415*Z, bl = 0.0557*X - 0.2040*Y + 1.0570*Z;
                            rl = rl <= 0.0031308 ? 12.92*rl : 1.055*pow(rl, 1.0/2.4)-0.055;
                            gl = gl <= 0.0031308 ? 12.92*gl : 1.055*pow(gl, 1.0/2.4)-0.055;
                            bl = bl <= 0.0031308 ? 12.92*bl : 1.055*pow(bl, 1.0/2.4)-0.055;
                            pal[ci*3+0] = (uint8_t)llround(fmin(1.0,fmax(0.0,rl))*255.0);
                            pal[ci*3+1] = (uint8_t)llround(fmin(1.0,fmax(0.0,gl))*255.0);
                            pal[ci*3+2] = (uint8_t)llround(fmin(1.0,fmax(0.0,bl))*255.0);
                        } else if ((size_t)(ci * 3 + 2) < rpl) {
                            pal[ci*3+0] = raw_pal[ci*3+0]; pal[ci*3+1] = raw_pal[ci*3+1]; pal[ci*3+2] = raw_pal[ci*3+2];
                        }
                    }
                }
                long bpc = thp_leer_entero_clave(doc, vd, "/BitsPerComponent", 8);
                int is_mask1 = (thp_buscar_clave(vd, "/ImageMask") != NULL);
                size_t npix = (size_t)rw * (size_t)rh;
                double dec_v[8] = {0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0};
                int n_dec = thp_leer_vector_reales(doc, vd, "/Decode", dec_v, 8);
                if ((bpc == 1 || is_mask1) && ilen >= (size_t)((rw + 7) / 8) * (size_t)rh) {
                    int stride1 = (rw + 7) / 8, inv1 = (n_dec >= 2 && dec_v[0] > dec_v[1]);
                    for (int y1 = 0; y1 < rh; y1++) {
                        const uint8_t *r1 = ibuf + (size_t)y1 * (size_t)stride1;
                        for (int x1 = 0; x1 < rw; x1++) {
                            int bit = (r1[x1 >> 3] >> (7 - (x1 & 7))) & 1;
                            if (inv1) bit = 1 - bit;
                            size_t k = (size_t)y1 * (size_t)rw + (size_t)x1;
                            if (is_idx) { rgb_buf[k*3+0] = pal[bit*3+0]; rgb_buf[k*3+1] = pal[bit*3+1]; rgb_buf[k*3+2] = pal[bit*3+2]; }
                            else { uint8_t v = bit ? 255u : 0u; rgb_buf[k*3+0] = v; rgb_buf[k*3+1] = v; rgb_buf[k*3+2] = v; }
                        }
                    }
                } else if (bpc == 4 && ilen >= (size_t)((rw + 1) / 2) * (size_t)rh) {
                    int stride4 = (rw + 1) / 2;
                    for (int y4 = 0; y4 < rh; y4++) {
                        const uint8_t *r4 = ibuf + (size_t)y4 * (size_t)stride4;
                        for (int x4 = 0; x4 < rw; x4++) {
                            uint8_t nib = (x4 & 1) ? (r4[x4 >> 1] & 15u) : (r4[x4 >> 1] >> 4);
                            size_t k = (size_t)y4 * (size_t)rw + (size_t)x4;
                            if (is_idx) { rgb_buf[k*3+0] = pal[nib*3+0]; rgb_buf[k*3+1] = pal[nib*3+1]; rgb_buf[k*3+2] = pal[nib*3+2]; }
                            else { uint8_t v = (uint8_t)(nib * 17u); rgb_buf[k*3+0] = rgb_buf[k*3+1] = rgb_buf[k*3+2] = v; }
                        }
                    }
                } else if (is_idx && ilen >= npix) {
                    int inv_i = (n_dec >= 2 && dec_v[0] > dec_v[1]);
                    for (size_t k = 0; k < npix; k++) {
                        uint8_t ix = inv_i ? (uint8_t)((int)dec_v[0] - ibuf[k]) : ibuf[k];
                        rgb_buf[k*3+0] = pal[ix*3+0]; rgb_buf[k*3+1] = pal[ix*3+1]; rgb_buf[k*3+2] = pal[ix*3+2];
                    }
                } else if (is_cmyk && ilen >= npix * 4u) {
                    int step_c = (bpc == 16 && ilen >= npix * 8u) ? 2 : 1;
                    for (size_t k = 0; k < npix; k++) {
                        double c = ibuf[(k*4+0)*step_c]/255.0, m = ibuf[(k*4+1)*step_c]/255.0, y = ibuf[(k*4+2)*step_c]/255.0, kk = ibuf[(k*4+3)*step_c]/255.0;
                        rgb_buf[k*3+0] = (uint8_t)llround(255.0*(1.0-c)*(1.0-kk));
                        rgb_buf[k*3+1] = (uint8_t)llround(255.0*(1.0-m)*(1.0-kk));
                        rgb_buf[k*3+2] = (uint8_t)llround(255.0*(1.0-y)*(1.0-kk));
                    }
                } else if (is_gray && ilen >= npix) {
                    int step_g = (bpc == 16 && ilen >= npix * 2u) ? 2 : 1, inv_g = (n_dec >= 2 && dec_v[0] > dec_v[1]);
                    for (size_t k = 0; k < npix; k++) {
                        uint8_t gv = ibuf[k * step_g]; if (inv_g) gv = (uint8_t)(255u - gv);
                        rgb_buf[k*3+0] = rgb_buf[k*3+1] = rgb_buf[k*3+2] = gv;
                    }
                } else if (bpc == 16 && ilen >= npix * 6u) {
                    for (size_t k = 0; k < npix * 3u; k++) rgb_buf[k] = ibuf[k * 2u];
                } else if (ilen >= npix * 3u) {
                    memcpy(rgb_buf, ibuf, npix * 3u);
                }
            }
        }
        free(ibuf);
    }
    if (!rgb_buf || rw <= 0 || rh <= 0) { free(rgb_buf); return; }

    uint8_t *sm_buf = NULL; size_t sm_len = 0; int sw = rw, sh = rh;
    if (thp_buscar_clave(vd, "/ImageMask") != NULL) {
        uint8_t cr = (uint8_t)llround(col_fill[0]*255.0f), cg = (uint8_t)llround(col_fill[1]*255.0f), cb = (uint8_t)llround(col_fill[2]*255.0f);
        sm_len = (size_t)rw * (size_t)rh; sm_buf = (uint8_t *)malloc(sm_len);
        if (sm_buf) { for (size_t k=0; k<sm_len; k++) { sm_buf[k] = (uint8_t)(255u - rgb_buf[k*3]); rgb_buf[k*3]=cr; rgb_buf[k*3+1]=cg; rgb_buf[k*3+2]=cb; } }
    }
    int id_sm = thp_leer_ref_clave(vd, "/SMask");
    if (id_sm > 0) {
        thp_vista vsd = {NULL, 0}; free(sm_buf);
        sm_buf = thp_extraer_flujo_objeto(doc, id_sm, &sm_len, &vsd);
        if (vsd.ptr) {
            sw = (int)thp_leer_entero_clave(doc, vsd, "/Width", rw);
            sh = (int)thp_leer_entero_clave(doc, vsd, "/Height", rh);
            long sbpc = thp_leer_entero_clave(doc, vsd, "/BitsPerComponent", 8);
            if (thp_buscar_clave(vsd, "/DCTDecode") && sm_buf && sm_len > 0) {
                uint8_t *jrgb = NULL; int jw = 0, jh = 0;
                g2d_decodificar_jpeg_simple(sm_buf, sm_len, &jrgb, &jw, &jh);
                free(sm_buf); sm_buf = NULL; sm_len = 0;
                if (jrgb && jw > 0 && jh > 0) {
                    sw = jw; sh = jh; sm_len = (size_t)jw * (size_t)jh;
                    sm_buf = (uint8_t *)malloc(sm_len);
                    if (sm_buf) for (size_t k = 0; k < sm_len; k++) sm_buf[k] = jrgb[k * 3];
                }
                free(jrgb);
            } else if (sbpc == 4 && sm_buf && sm_len >= (size_t)((sw + 1) / 2) * (size_t)sh) {
                int r_b = (sw + 1) / 2;
                uint8_t *u8 = (uint8_t *)malloc((size_t)sw * (size_t)sh);
                if (u8) {
                    for (int y = 0; y < sh; y++) for (int x = 0; x < sw; x++) {
                        uint8_t b = sm_buf[y * r_b + (x >> 1)];
                        u8[y * sw + x] = (uint8_t)(((x & 1) ? (b & 15) : (b >> 4)) * 17);
                    }
                    free(sm_buf); sm_buf = u8; sm_len = (size_t)sw * (size_t)sh;
                }
            } else if (sbpc == 16 && sm_buf && sm_len >= (size_t)sw * (size_t)sh * 2u) {
                uint8_t *u8 = (uint8_t *)malloc((size_t)sw * (size_t)sh);
                if (u8) {
                    for (size_t k = 0; k < (size_t)sw * (size_t)sh; k++) u8[k] = sm_buf[k * 2];
                    free(sm_buf); sm_buf = u8; sm_len = (size_t)sw * (size_t)sh;
                }
            }
            double dec_sm[2] = {0.0, 1.0};
            if (thp_leer_vector_reales(doc, vsd, "/Decode", dec_sm, 2) == 2 && dec_sm[0] > dec_sm[1] && sm_buf) {
                for (size_t k = 0; k < sm_len; k++) sm_buf[k] = (uint8_t)(255u - sm_buf[k]);
            }
        }
    }

    g2d_path p_unit; g2d_path_init(&p_unit);
    g2d_subpath *su = g2d_path_nuevo_sub(&p_unit, 1);
    const double u_pts[4][2] = {{0,0},{1,0},{1,1},{0,1}};
    for (int k = 0; k < 4; k++) {
        double ux = u_pts[k][0], uy = u_pts[k][1];
        g2d_sub_add_pt(su, m_im_to_samp[0]*ux + m_im_to_samp[2]*uy + m_im_to_samp[4], m_im_to_samp[1]*ux + m_im_to_samp[3]*uy + m_im_to_samp[5]);
    }
    int f0, c0, mh, mw; uint8_t *zm = NULL;
    double inv[6];
    if (g2d_mat_inv(m_im_to_samp, inv) && g2d_zona_polis(&p_unit, lienzo->w, lienzo->h, 0, &f0, &c0, &mh, &mw, &zm)) {
        for (int r = 0; r < mh; r++) {
            int y = f0 + r; double sy = (double)y + 0.5;
            for (int c = 0; c < mw; c++) {
                if (!zm[(size_t)r * (size_t)mw + (size_t)c]) continue;
                int x = c0 + c;
                size_t idx_s = (size_t)y * (size_t)lienzo->w + (size_t)x;
                if (recorte && !recorte[idx_s]) continue;
                double sx = (double)x + 0.5;
                double u = inv[0] * sx + inv[2] * sy + inv[4];
                double v = 1.0 - (inv[1] * sx + inv[3] * sy + inv[5]);
                double fu = u * (double)rw - 0.5, fv = v * (double)rh - 0.5;
                if (fu < 0.0) fu = 0.0; else if (fu > (double)rw - 1.001) fu = (double)rw - 1.001;
                if (fv < 0.0) fv = 0.0; else if (fv > (double)rh - 1.001) fv = (double)rh - 1.001;
                int i = (int)fv, j = (int)fu;
                int i1 = (i + 1 < rh) ? (i + 1) : i, j1 = (j + 1 < rw) ? (j + 1) : j;
                float py_f = (float)(fv - (double)i), qx_f = (float)(fu - (double)j);
                float w00 = (1.0f - py_f) * (1.0f - qx_f), w01 = (1.0f - py_f) * qx_f;
                float w10 = py_f * (1.0f - qx_f), w11 = py_f * qx_f;
                const uint8_t *p00 = rgb_buf + ((size_t)i  * (size_t)rw + (size_t)j ) * 3u;
                const uint8_t *p01 = rgb_buf + ((size_t)i  * (size_t)rw + (size_t)j1) * 3u;
                const uint8_t *p10 = rgb_buf + ((size_t)i1 * (size_t)rw + (size_t)j ) * 3u;
                const uint8_t *p11 = rgb_buf + ((size_t)i1 * (size_t)rw + (size_t)j1) * 3u;
                float col[3] = {
                    (w00*p00[0] + w01*p01[0] + w10*p10[0] + w11*p11[0]) / 255.0f,
                    (w00*p00[1] + w01*p01[1] + w10*p10[1] + w11*p11[1]) / 255.0f,
                    (w00*p00[2] + w01*p01[2] + w10*p10[2] + w11*p11[2]) / 255.0f
                };
                float a_px = alfa;
                if (rw > mw + (mw >> 1) && rh > mh + (mh >> 1)) {
                    int rx_s = (rw + mw - 1) / mw, ry_s = (rh + mh - 1) / mh;
                    if (rx_s > 6) rx_s = 6;
                    if (ry_s > 6) ry_s = 6;
                    int x0b = (int)(u * rw) - (rx_s >> 1), y0b = (int)(v * rh) - (ry_s >> 1), cnt_b = 0;
                    float sr = 0, sg = 0, sb = 0;
                    for (int dy = 0; dy < ry_s; dy++) for (int dx = 0; dx < rx_s; dx++) {
                        int xx = x0b + dx, yy = y0b + dy;
                        if ((unsigned)xx < (unsigned)rw && (unsigned)yy < (unsigned)rh) {
                            const uint8_t *pp = rgb_buf + ((size_t)yy * rw + xx) * 3u;
                            sr += pp[0]; sg += pp[1]; sb += pp[2]; cnt_b++;
                        }
                    }
                    if (cnt_b > 0) { col[0] = sr / (cnt_b * 255.0f); col[1] = sg / (cnt_b * 255.0f); col[2] = sb / (cnt_b * 255.0f); }
                }
                if (sm_buf && sm_len >= (size_t)sw * (size_t)sh) {
                    int si = (int)(v * sh), sj = (int)(u * sw);
                    if (si < 0) si = 0; else if (si >= sh) si = sh - 1;
                    if (sj < 0) sj = 0; else if (sj >= sw) sj = sw - 1;
                    a_px *= (sm_buf[(size_t)si * (size_t)sw + (size_t)sj] / 255.0f);
                }
                g2d_mezclar_muestra(lienzo, x, y, col, a_px, bm, recorte, smask);
            }
        }
    }
    free(zm); g2d_path_clear(&p_unit); free(sm_buf); free(rgb_buf);
}

typedef struct {
    double ctm[6];
    float col_f[3], col_s[3];
    float ca_f, ca_s;
    int bm;
    double lw, miter;
    int cap, join;
    double dash[32], dash_phase;
    int n_dash;
    int cs_f_mode, cs_s_mode; /* 0=RGB/Gray, 1=Sep/DevN, 3=Indexed, 5=Pattern */
    thp_vista vcs_f, vcs_s, vpat_f;
    int oid_pat_f;
    uint8_t *recorte; /* NULL o w*h bool */
    float *smask;     /* NULL o w*h float */
    int owns_recorte, owns_smask;
    /* Estado de texto */
    double tm[6], tlm[6];
    double tf_sz, tc, tw, tz, tl_lead, ts_rise;
    int tr_mode;
    char font_name[64];
    int font_oid;
} g2d_estado;

static void g2d_clonar_estado(g2d_estado *dst, const g2d_estado *src, size_t npix) {
    (void)npix;
    *dst = *src;
    dst->owns_recorte = 0;
    dst->owns_smask = 0;
}

static void g2d_liberar_estado(g2d_estado *st) {
    if (st->owns_recorte) free(st->recorte);
    st->recorte = NULL; st->owns_recorte = 0;
    if (st->owns_smask) free(st->smask);
    st->smask = NULL; st->owns_smask = 0;
}

static int g_last_form_oid = -1;
static int g_clips_pag = 0, g_pats_pag = 0, g_cur_depth = 0, g_do_pag = 0, g_paints_pag = 0;
static uint8_t *g_clip_export_px = NULL;
static int g_clip_export_w = 0, g_clip_export_h = 0;
static void g2d_intersectar_recorte(g2d_estado *st, const g2d_path *path_u, int par_impar, int w, int h) {
    if (g_cur_depth >= 2) { if (++g_clips_pag > 64) return; }
    else { if (++g_clips_pag > 128) return; }
    g2d_path pm; g2d_path_init(&pm);
    for (int s = 0; s < path_u->n_subs; s++) {
        const g2d_subpath *sp = &path_u->subs[s];
        if (sp->n < 2) continue;
        g2d_subpath * sm = g2d_path_nuevo_sub(&pm, sp->cerrado);
        for (int i = 0; i < sp->n; i++) {
            double ux = sp->x[i], uy = sp->y[i];
            g2d_sub_add_pt(sm, st->ctm[0]*ux + st->ctm[2]*uy + st->ctm[4], st->ctm[1]*ux + st->ctm[3]*uy + st->ctm[5]);
        }
        if (path_u->n_subs >= 100 && !par_impar && sm->n <= 4) g2d_sub_orientar_derecho(sm);
    }
    size_t npix = (size_t)w * (size_t)h;
    uint8_t *nueva = (uint8_t *)calloc(npix, 1u);
    int f0, c0, mh, mw; uint8_t *zm = NULL;
    if (nueva && g2d_zona_polis(&pm, w, h, par_impar, &f0, &c0, &mh, &mw, &zm)) {
        for (int r = 0; r < mh; r++) {
            memcpy(nueva + (size_t)(f0 + r) * (size_t)w + (size_t)c0, zm + (size_t)r * (size_t)mw, (size_t)mw);
        }
    }
    free(zm); g2d_path_clear(&pm);
    if (!nueva) return;
    if (st->recorte) {
        for (size_t i = 0; i < npix; i++) nueva[i] &= st->recorte[i];
        if (st->owns_recorte) free(st->recorte);
    }
    st->recorte = nueva;
    st->owns_recorte = 1;
}

static void g2d_exec_stream(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const uint8_t *flujo, size_t tam, const double base_m[6], g2d_estado *st_io, g2d_lienzo *lienzo, int depth);

static void g2d_pintar_patron_mosaico(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, thp_vista vpat, int id_pat, const double base_m[6], const g2d_estado *st, int f0, int c0, int mh, int mw, const uint8_t *zm, g2d_lienzo *lienzo, int depth) {
    if (!vpat.ptr || depth > 2) return;
    long ptype_chk = thp_leer_entero_clave(doc, g2d_acotar_cabecera_dicc(vpat), "/PatternType", 1);
    if (ptype_chk == 1 && ((depth >= 2 && ++g_pats_pag > 32) || (depth < 2 && ++g_pats_pag > 2048))) return;
    thp_vista vd = g2d_acotar_cabecera_dicc(vpat);
    long ptype = thp_leer_entero_clave(doc, vd, "/PatternType", 1);
    if (ptype == 2) {
        double mp[6] = {1, 0, 0, 1, 0, 0};
        (void)thp_leer_vector_reales(doc, vd, "/Matrix", mp, 6);
        double m_sh[6]; g2d_mat_mul(mp, base_m, m_sh);
        int id_sh = -1;
        thp_vista vsh = g2d_resolver_subclave_dicc(doc, vd, "/Shading", &id_sh);
        g2d_pintar_sombreado_en_zona(doc, vsh, id_sh, m_sh, f0, c0, mh, mw, zm, lienzo, st->ca_f, st->bm, st->recorte, st->smask);
        return;
    }
    long paint_t = thp_leer_entero_clave(doc, vd, "/PaintType", 1);
    double bbox[4] = {0, 0, 10, 10};
    (void)thp_leer_vector_reales(doc, vd, "/BBox", bbox, 4);
    double xstep = fabs(bbox[2] - bbox[0]), ystep = fabs(bbox[3] - bbox[1]);
    (void)thp_leer_vector_reales(doc, vd, "/XStep", &xstep, 1);
    (void)thp_leer_vector_reales(doc, vd, "/YStep", &ystep, 1);
    if (xstep <= 1e-5 || ystep <= 1e-5) return;
    double mp[6] = {1, 0, 0, 1, 0, 0};
    (void)thp_leer_vector_reales(doc, vd, "/Matrix", mp, 6);
    double mp_samp[6], inv_mp[6];
    g2d_mat_mul(mp, base_m, mp_samp);
    if (!g2d_mat_inv(mp_samp, inv_mp)) return;

    size_t plen = 0;
    uint8_t *pbuf = thp_extraer_flujo_objeto(doc, id_pat, &plen, NULL);
    if (id_pat <= 0 || !pbuf || plen == 0) { free(pbuf); return; }

    /* Calcular rango de celdas (i, j) que cubren el bounding box [c0..c0+mw, f0..f0+mh] */
    double umin = 1e30, umax = -1e30, vmin = 1e30, vmax = -1e30;
    const double corners[4][2] = {{c0, f0}, {c0 + mw, f0}, {c0 + mw, f0 + mh}, {c0, f0 + mh}};
    for (int k = 0; k < 4; k++) {
        double x = corners[k][0], y = corners[k][1];
        double u = inv_mp[0] * x + inv_mp[2] * y + inv_mp[4];
        double v = inv_mp[1] * x + inv_mp[3] * y + inv_mp[5];
        if (u < umin) umin = u;
        if (u > umax) umax = u;
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }
    double di0 = floor((umin - bbox[2]) / xstep) - 2.0, di1 = ceil((umax - bbox[0]) / xstep) + 2.0;
    double dj0 = floor((vmin - bbox[3]) / ystep) - 2.0, dj1 = ceil((vmax - bbox[1]) / ystep) + 2.0;
    if (!isfinite(di0) || !isfinite(di1) || !isfinite(dj0) || !isfinite(dj1)) { free(pbuf); return; }
    int max_c = (g_cur_depth >= 2) ? 12 : ((plen < 8192) ? 48 : 20);
    if (di1 - di0 > (double)max_c) { double mid = floor(0.5 * (di0 + di1)); di0 = mid - max_c / 2; di1 = mid + max_c / 2; }
    if (dj1 - dj0 > (double)max_c) { double mid = floor(0.5 * (dj0 + dj1)); dj0 = mid - max_c / 2; dj1 = mid + max_c / 2; }
    if (fabs(di0) > 1e7 || fabs(di1) > 1e7 || fabs(dj0) > 1e7 || fabs(dj1) > 1e7) { free(pbuf); return; }
    int i0 = (int)di0, i1 = (int)di1, j0 = (int)dj0, j1 = (int)dj1;
    size_t npix = (size_t)lienzo->w * (size_t)lienzo->h;
    uint8_t *clip_z = (uint8_t *)calloc(npix, 1u);
    if (clip_z) {
        for (int r = 0; r < mh; r++) {
            for (int c = 0; c < mw; c++) {
                if (!zm[(size_t)r * (size_t)mw + (size_t)c]) continue;
                size_t idx = (size_t)(f0 + r) * (size_t)lienzo->w + (size_t)(c0 + c);
                clip_z[idx] = st->recorte ? st->recorte[idx] : 1u;
            }
        }
        for (int i = i0; i <= i1; i++) {
            for (int j = j0; j <= j1; j++) {
                g2d_estado st_p;
                memset(&st_p, 0, sizeof(st_p));
                double m_shf[6] = {1, 0, 0, 1, (double)i * xstep, (double)j * ystep};
                g2d_mat_mul(m_shf, mp_samp, st_p.ctm);
                st_p.ca_f = st->ca_f; st_p.ca_s = st->ca_s; st_p.bm = st->bm;
                st_p.lw = 1.0; st_p.miter = 10.0; st_p.tz = 1.0; st_p.tf_sz = 12.0;
                if (paint_t == 2) {
                    for (int k = 0; k < 3; k++) { st_p.col_f[k] = st->col_f[k]; st_p.col_s[k] = st->col_f[k]; }
                }
                st_p.recorte = clip_z; st_p.owns_recorte = 0;
                st_p.smask = st->smask; st_p.owns_smask = 0;
                if (fabs(bbox[2] - bbox[0] - xstep) > 1e-2 || fabs(bbox[3] - bbox[1] - ystep) > 1e-2 || fabs(bbox[0]) > 1e-2 || fabs(bbox[1]) > 1e-2) {
                    g2d_path p_cb; g2d_path_init(&p_cb);
                    g2d_path_rect(&p_cb, bbox[0], bbox[1], bbox[2] - bbox[0], bbox[3] - bbox[1]);
                    g2d_intersectar_recorte(&st_p, &p_cb, 0, lienzo->w, lienzo->h);
                    g2d_path_clear(&p_cb);
                }
                g2d_exec_stream(doc, vd, vctx, pbuf, plen, base_m, &st_p, lienzo, depth + 1);
                g2d_liberar_estado(&st_p);
            }
        }
        free(clip_z);
    }
    free(pbuf);
    (void)vctx; (void)vpag_fb;
}

static void g2d_pintar_zona_actual(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const double base_m[6], const g2d_estado *st, int f0, int c0, int mh, int mw, const uint8_t *zm, int usar_trazo, g2d_lienzo *lienzo, int depth) {
    if (!zm || mh <= 0 || mw <= 0) return;
    if (!usar_trazo && st->cs_f_mode == 5 && st->vpat_f.ptr) {
        g2d_pintar_patron_mosaico(doc, vctx, vpag_fb, st->vpat_f, st->oid_pat_f, base_m, st, f0, c0, mh, mw, zm, lienzo, depth);
        return;
    }
    const float *col = usar_trazo ? st->col_s : st->col_f;
    float alfa = usar_trazo ? st->ca_s : st->ca_f;
    if (st->bm == 0 && alfa >= 0.999f && !st->recorte && !st->smask) {
        float r0 = col[0], g0 = col[1], b0 = col[2];
        for (int r = 0; r < mh; r++) {
            size_t row = (size_t)(f0 + r) * (size_t)lienzo->w + (size_t)c0;
            const uint8_t *zr = zm + (size_t)r * (size_t)mw;
            for (int c = 0; c < mw; c++) {
                if (!zr[c]) continue;
                size_t idx = row + (size_t)c;
                lienzo->p[idx*3+0] = r0;
                lienzo->p[idx*3+1] = g0;
                lienzo->p[idx*3+2] = b0;
                lienzo->a[idx] = 1.0f;
            }
        }
        return;
    }
    for (int r = 0; r < mh; r++) {
        int y = f0 + r;
        const uint8_t *zr = zm + (size_t)r * (size_t)mw;
        for (int c = 0; c < mw; c++) {
            if (!zr[c]) continue;
            g2d_mezclar_muestra(lienzo, c0 + c, y, col, alfa, st->bm, st->recorte, st->smask);
        }
    }
}

static void g2d_aplicar_color(const thp_documento *doc, thp_vista vcs, int cs_mode, const double *nums, int n_num, float col_out[3]) {
    if (cs_mode == 1 && vcs.ptr) {
        /* Separation / DeviceN: ultimo elemento del array [ /Separation /Name /Alt <<fn>> ] es la funcion */
        const uint8_t *p = vcs.ptr, *fin = vcs.ptr + vcs.tam;
        if (p < fin && *p == 0x5Bu) p++;
        thp_vista vfn = {NULL, 0}; int oid_fn = -1;
        while (p < fin) {
            p = g2d_skip_ws(p, fin);
            if (p >= fin || *p == 0x5Du) break;
            const uint8_t *ar = NULL;
            int id_r = g2d_parse_ref_at(p, fin, &ar);
            if (id_r > 0 && doc) { oid_fn = id_r; vfn = thp_resolver_objeto(doc, id_r); p = ar; }
            else {
                const uint8_t *p1 = g2d_fin_valor_compuesto(p, fin);
                if (p + 1 < fin && p[0] == 0x3Cu && p[1] == 0x3Cu) { oid_fn = -1; vfn = (thp_vista){p, (size_t)(p1 - p)}; }
                p = p1;
            }
        }
        double tin[4] = {1, 1, 1, 1};
        int nin = (n_num >= 1 && n_num <= 4) ? n_num : 1;
        for (int k = 0; k < nin; k++) tin[k] = nums[n_num - nin + k];
        g2d_eval_funcion(doc, vfn, oid_fn, tin, nin, col_out, 3);
    } else if (cs_mode == 3 && vcs.ptr && n_num >= 1) {
        const uint8_t *p = vcs.ptr, *fin = vcs.ptr + vcs.tam;
        long hival = 255;
        /* Buscar entero hival en [/Indexed /DeviceRGB hival <...>] */
        const uint8_t *q = p;
        while (q < fin) {
            if (isdigit(*q)) { hival = strtol((const char *)q, NULL, 10); break; }
            q++;
        }
        if (hival < 0) hival = 0; else if (hival > 255) hival = 255;
        long idx = llround(nums[n_num - 1]);
        if (idx < 0) idx = 0; else if (idx > hival) idx = hival;
        const uint8_t *ph = (const uint8_t *)memchr(p, 0x3Cu, vcs.tam);
        if (ph) {
            ph++; uint8_t pal[768]; size_t pl = 0; int hi = -1;
            for (; ph < fin && *ph != 0x3Eu && pl < 768; ph++) {
                uint8_t c = *ph;
                int nib = (c >= 0x30u && c <= 0x39u) ? (int)(c - 0x30u) : ((c >= 0x61u && c <= 0x66u) ? (int)(c - 0x61u + 10) : ((c >= 0x41u && c <= 0x46u) ? (int)(c - 0x41u + 10) : -1));
                if (nib < 0) continue;
                if (hi < 0) hi = nib; else { pal[pl++] = (uint8_t)((hi << 4) | nib); hi = -1; }
            }
            if ((size_t)(idx * 3 + 2) < pl) {
                col_out[0] = pal[idx*3+0] / 255.0f; col_out[1] = pal[idx*3+1] / 255.0f; col_out[2] = pal[idx*3+2] / 255.0f;
            }
        }
    } else if (n_num >= 3) {
        col_out[0] = (float)nums[n_num - 3]; col_out[1] = (float)nums[n_num - 2]; col_out[2] = (float)nums[n_num - 1];
    } else if (n_num >= 1) {
        col_out[0] = col_out[1] = col_out[2] = (float)nums[n_num - 1];
    }
}

typedef struct {
    int es_ajuste;
    double aj;
    uint8_t bytes[256];
    int len, es_hex;
} g2d_tj_item;

static void g2d_render_texto_items(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const g2d_tj_item *items, int n_items, g2d_estado *st, g2d_path *clip_txt_acc, g2d_lienzo *lienzo, const double base_m[6], int depth) {
    if ((!st->font_name[0] && st->font_oid <= 0) || n_items <= 0 || ++g_paints_pag > 8000) return;
    int oid_f = -1;
    thp_vista vf = (st->font_oid > 0) ? thp_resolver_objeto(doc, st->font_oid) : g2d_resolver_recurso(doc, vctx, vpag_fb, "/Font", st->font_name, &oid_f);
    if (!vf.ptr) return;
    int es_type0 = (thp_buscar_clave(vf, "/Type0") != NULL);
    thp_vista vdesc_f = vf;
    if (es_type0) {
        const uint8_t *pdf = thp_buscar_clave(vf, "/DescendantFonts");
        if (pdf) {
            const uint8_t *p = g2d_skip_ws(pdf, vf.ptr + vf.tam);
            if (p < vf.ptr + vf.tam && *p == 0x5Bu) p++;
            int id_cid = g2d_parse_ref_at(p, vf.ptr + vf.tam, NULL);
            if (id_cid > 0 && doc) {
                vdesc_f = g2d_acotar_cabecera_dicc(thp_resolver_objeto(doc, id_cid));
                const uint8_t *pb_c = vdesc_f.ptr ? (const uint8_t *)memchr(vdesc_f.ptr, 0x5Bu, vdesc_f.tam) : NULL;
                if (pb_c && !thp_buscar_clave(vdesc_f, "/FontDescriptor")) {
                    int id_c2 = g2d_parse_ref_at(pb_c + 1, vdesc_f.ptr + vdesc_f.tam, NULL);
                    if (id_c2 > 0) vdesc_f = g2d_acotar_cabecera_dicc(thp_resolver_objeto(doc, id_c2));
                }
            }
            else {
                const uint8_t *p0 = g2d_skip_ws(p, vf.ptr + vf.tam);
                const uint8_t *p1 = g2d_fin_valor_compuesto(p0, vf.ptr + vf.tam);
                vdesc_f = (thp_vista){p0, (size_t)(p1 - p0)};
            }
        }
    }
    uint8_t *cid_map_buf = NULL; size_t cid_map_len = 0;
    if (es_type0) { int id_cg = thp_leer_ref_clave(vdesc_f, "/CIDToGIDMap"); if (id_cg > 0) cid_map_buf = thp_extraer_flujo_objeto(doc, id_cg, &cid_map_len, NULL); }
    int oid_fd = -1;
    thp_vista vfd = g2d_resolver_subclave_dicc(doc, vdesc_f, "/FontDescriptor", &oid_fd);
    int id_ff2 = vfd.ptr ? thp_leer_ref_clave(vfd, "/FontFile2") : -1;
    static const thp_documento *c_ff_doc = NULL;
    static int c_ff_oids[16]; static uint8_t *c_ff_bufs[16]; static size_t c_ff_lens[16]; static int c_ff_rr = 0;
    static uint8_t *fb_ttf_buf = NULL; static size_t fb_ttf_len = 0;
    g2d_ttf ttf; int ttf_ok = 0;
    if (c_ff_doc != doc) { for (int i=0;i<16;i++) { free(c_ff_bufs[i]); c_ff_bufs[i]=NULL; c_ff_oids[i]=-1; c_ff_lens[i]=0; } c_ff_doc = doc; }
    if (id_ff2 > 0) {
        int slot = -1;
        for (int i=0;i<16;i++) if (c_ff_oids[i] == id_ff2) { slot = i; break; }
        if (slot < 0) { slot = (c_ff_rr++) & 15; free(c_ff_bufs[slot]); c_ff_bufs[slot] = thp_extraer_flujo_objeto(doc, id_ff2, &c_ff_lens[slot], NULL); c_ff_oids[slot] = id_ff2; }
        if (c_ff_bufs[slot] && g2d_ttf_init(&ttf, c_ff_bufs[slot], c_ff_lens[slot]) == 0) ttf_ok = 1;
    }
    g2d_ttf fb_ttf; int fb_ok = 0;
    if (!fb_ttf_buf) {
            char exe_f[1024] = {0}; ssize_t elen = readlink("/proc/self/exe", exe_f, sizeof(exe_f) - 64);
            if (elen > 0) { exe_f[elen] = 0; } else if (g_thp_argv0 && strlen(g_thp_argv0) < 900) { strcpy(exe_f, g_thp_argv0); }
            if (exe_f[0]) { char *sl = strrchr(exe_f, '/'); if (sl) strcpy(sl, "/../../fuentes/NotoSans-Regular.ttf"); else exe_f[0] = 0; }
            const char *rutas_f[4] = {exe_f[0] ? exe_f : "fuentes/NotoSans-Regular.ttf", "fuentes/NotoSans-Regular.ttf", "../fuentes/NotoSans-Regular.ttf", "../../fuentes/NotoSans-Regular.ttf"};
            for (int rf = 0; rf < 4; rf++) {
                FILE *fp = fopen(rutas_f[rf], "rb");
                if (fp) {
                    fseek(fp, 0, SEEK_END); long sz = ftell(fp); fseek(fp, 0, SEEK_SET);
                    if (sz > 1000) { fb_ttf_buf = (uint8_t *)malloc((size_t)sz); if (fb_ttf_buf) fb_ttf_len = fread(fb_ttf_buf, 1, (size_t)sz, fp); }
                    fclose(fp);
                    if (fb_ttf_buf) break;
                }
            }
    }
    if (fb_ttf_buf && g2d_ttf_init(&fb_ttf, fb_ttf_buf, fb_ttf_len) == 0) fb_ok = 1;
    if (!ttf_ok) { if (!fb_ok) return; ttf = fb_ttf; }

    g2d_path p_txt; g2d_path_init(&p_txt);
    double tz = st->tz, cuerpo = st->tf_sz, tc = st->tc, tw = st->tw, ts = st->ts_rise;
    double upem = (double)ttf.upem;
    long first_ch = thp_leer_entero_clave(doc, vf, "/FirstChar", 32);
    double widths_arr[256];
    int n_widths = (!es_type0) ? thp_leer_vector_reales(doc, vf, "/Widths", widths_arr, 256) : 0;

    for (int it = 0; it < n_items; it++) {
        if (items[it].es_ajuste) {
            double dx = -(items[it].aj / 1000.0) * cuerpo * tz;
            double m_sh[6] = {1, 0, 0, 1, dx, 0};
            g2d_mat_mul(m_sh, st->tm, st->tm);
            continue;
        }
        const uint8_t *b = items[it].bytes;
        int blen = items[it].len;
        int step = (es_type0 && blen >= 2) ? 2 : 1;
        for (int k = 0; k + step <= blen; k += step) {
            uint32_t code = (step == 2) ? (((uint32_t)b[k] << 8) | b[k + 1]) : b[k];
            int gid = es_type0 ? (int)code : g2d_ttf_cmap(&ttf, code);
            if (es_type0 && cid_map_buf && (size_t)code * 2u + 1u < cid_map_len) gid = ((int)cid_map_buf[code*2] << 8) | cid_map_buf[code*2+1];
            double mg[6] = { (cuerpo * tz) / upem, 0, 0, cuerpo / upem, 0, ts };
            double m_u[6], m_s[6];
            g2d_mat_mul(mg, st->tm, m_u);
            g2d_mat_mul(m_u, st->ctm, m_s);
            int prev_subs = p_txt.n_subs;
            g2d_ttf_glyph_to_path(&ttf, gid, m_s, &p_txt, 0);
            if (p_txt.n_subs == prev_subs && !ttf.off_cmap && code > 32u) {
                int ag = ((long)code >= first_ch) ? (int)((long)code - first_ch + 1L) : (int)code;
                if (ag > 0 && ag < (int)ttf.n_glyphs) g2d_ttf_glyph_to_path(&ttf, ag, m_s, &p_txt, 0);
            }
            if (st->tr_mode == 7 && clip_txt_acc) {
                g2d_ttf_glyph_to_path(&ttf, gid, m_u, clip_txt_acc, 0);
            }
            static const uint16_t afm_helv[95] = {278,278,355,556,556,889,667,191,333,333,389,584,278,333,278,278,556,556,556,556,556,556,556,556,556,556,278,278,584,584,584,556,1015,667,667,722,722,667,611,778,722,278,500,667,556,833,722,778,667,778,722,667,611,722,667,944,667,667,611,278,278,278,469,556,333,556,556,500,556,556,278,556,556,222,222,500,222,833,556,556,556,556,333,500,278,556,500,722,500,500,500,334,260,334,584};
            static const uint16_t afm_times[95] = {250,333,408,500,500,833,778,180,333,333,500,564,250,333,250,278,500,500,500,500,500,500,500,500,500,500,278,278,564,564,564,444,921,722,667,667,722,611,556,722,722,333,389,722,611,889,722,722,556,722,667,556,611,722,722,944,722,722,611,333,278,333,469,500,333,444,500,444,500,444,333,500,500,278,278,500,278,778,500,500,500,500,333,389,278,500,500,722,500,500,444,480,200,480,541};
            double adv_1000 = round((double)g2d_ttf_adv(&ttf, gid) * 1000.0 / upem);
            if (n_widths > 0 && (long)code >= first_ch && (long)code - first_ch < n_widths) {
                adv_1000 = widths_arr[(long)code - first_ch];
            } else if (!ttf_ok && code >= 32u && code <= 126u) {
                if (thp_buscar_clave(vf, "/Courier")) adv_1000 = 600.0;
                else if (thp_buscar_clave(vf, "/Times")) adv_1000 = afm_times[code - 32u];
                else adv_1000 = afm_helv[code - 32u];
            }
            double dx = ((adv_1000 / 1000.0) * cuerpo + tc + ((code == 0x20u && step == 1) ? tw : 0.0)) * tz;
            double m_adv[6] = {1, 0, 0, 1, dx, 0};
            g2d_mat_mul(m_adv, st->tm, st->tm);
        }
    }
    if (st->tr_mode == 0 || st->tr_mode == 2 || st->tr_mode == 4 || st->tr_mode == 6) {
        int f0, c0, mh, mw; uint8_t *zm = NULL;
        if (g2d_zona_polis(&p_txt, lienzo->w, lienzo->h, 0, &f0, &c0, &mh, &mw, &zm)) {
            g2d_pintar_zona_actual(doc, vctx, vpag_fb, base_m, st, f0, c0, mh, mw, zm, 0, lienzo, depth);
        }
        free(zm);
    }
    if (st->tr_mode == 1 || st->tr_mode == 2 || st->tr_mode == 5 || st->tr_mode == 6) {
        int f0, c0, mh, mw; uint8_t *zm = NULL;
        if (g2d_zona_polis(&p_txt, lienzo->w, lienzo->h, 0, &f0, &c0, &mh, &mw, &zm)) {
            g2d_pintar_zona_actual(doc, vctx, vpag_fb, base_m, st, f0, c0, mh, mw, zm, 1, lienzo, depth);
        }
        free(zm);
    } else if (st->tr_mode == 1) {
        double k_sc = hypot(st->ctm[0], st->ctm[1]);
        double ancho_s = st->lw * k_sc;
        g2d_path p_tr; g2d_path_init(&p_tr);
        for (int s = 0; s < p_txt.n_subs; s++) {
            const g2d_subpath *sp = &p_txt.subs[s];
            g2d_contorno_trazo_sub(sp->x, sp->y, sp->n, ancho_s, st->cap, st->join, 1, st->miter, &p_tr);
        }
        int f0, c0, mh, mw; uint8_t *zm = NULL;
        if (g2d_zona_polis(&p_tr, lienzo->w, lienzo->h, 0, &f0, &c0, &mh, &mw, &zm)) {
            g2d_pintar_zona_actual(doc, vctx, vpag_fb, base_m, st, f0, c0, mh, mw, zm, 1, lienzo, depth);
        }
        free(zm); g2d_path_clear(&p_tr);
    }
    g2d_path_clear(&p_txt); free(cid_map_buf);
}

static void g2d_rellenar_path(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const double base_m[6], const g2d_estado *st, const g2d_path *path_u, int par_impar, g2d_lienzo *lienzo, int depth) {
    if (path_u->n_subs == 0) return;
    if (path_u->n_subs == 1 && path_u->subs[0].n == 4 && st->cs_f_mode != 5 &&
        fabs(st->ctm[1]) < 1e-9 && fabs(st->ctm[2]) < 1e-9) {
        const g2d_subpath *sp0 = &path_u->subs[0];
        if ((fabs(sp0->y[0] - sp0->y[1]) < 1e-6 && fabs(sp0->x[1] - sp0->x[2]) < 1e-6 &&
             fabs(sp0->y[2] - sp0->y[3]) < 1e-6 && fabs(sp0->x[3] - sp0->x[0]) < 1e-6) ||
            (fabs(sp0->x[0] - sp0->x[1]) < 1e-6 && fabs(sp0->y[1] - sp0->y[2]) < 1e-6 &&
             fabs(sp0->x[2] - sp0->x[3]) < 1e-6 && fabs(sp0->y[3] - sp0->y[0]) < 1e-6)) {
            double rx0 = sp0->x[0] * st->ctm[0] + st->ctm[4];
            double ry0 = sp0->y[0] * st->ctm[3] + st->ctm[5];
            double rx1 = sp0->x[2] * st->ctm[0] + st->ctm[4];
            double ry1 = sp0->y[2] * st->ctm[3] + st->ctm[5];
            int c0 = (int)floor(fmin(rx0, rx1) + 0.5), c1 = (int)floor(fmax(rx0, rx1) + 0.5);
            int f0 = (int)floor(fmin(ry0, ry1) + 0.5), f1 = (int)floor(fmax(ry0, ry1) + 0.5);
            if (c0 < 0) c0 = 0;
            if (c1 > lienzo->w) c1 = lienzo->w;
            if (f0 < 0) f0 = 0;
            if (f1 > lienzo->h) f1 = lienzo->h;
            if (c0 >= c1 || f0 >= f1) return;
            const float *col = st->col_f;
            float alfa = st->ca_f;
            if (st->bm == 0 && alfa >= 0.999f && !st->recorte && !st->smask) {
                float r0 = col[0], g0 = col[1], b0 = col[2];
                for (int y = f0; y < f1; y++) {
                    size_t row = (size_t)y * (size_t)lienzo->w;
                    float *p = &lienzo->p[(row + (size_t)c0) * 3u];
                    float *a = &lienzo->a[row + (size_t)c0];
                    int n = c1 - c0;
                    for (int k = 0; k < n; k++) { p[k*3+0] = r0; p[k*3+1] = g0; p[k*3+2] = b0; a[k] = 1.0f; }
                }
            } else {
                for (int y = f0; y < f1; y++)
                    for (int x = c0; x < c1; x++)
                        g2d_mezclar_muestra(lienzo, x, y, col, alfa, st->bm, st->recorte, st->smask);
            }
            return;
        }
    }
    g2d_path pm; g2d_path_init(&pm);
    for (int s = 0; s < path_u->n_subs; s++) {
        const g2d_subpath *sp = &path_u->subs[s];
        if (sp->n < 2) continue;
        g2d_subpath *sm = g2d_path_nuevo_sub(&pm, sp->cerrado);
        for (int i = 0; i < sp->n; i++) {
            double ux = sp->x[i], uy = sp->y[i];
            g2d_sub_add_pt(sm, st->ctm[0]*ux + st->ctm[2]*uy + st->ctm[4], st->ctm[1]*ux + st->ctm[3]*uy + st->ctm[5]);
        }
    }
    int f0, c0, mh, mw; uint8_t *zm = NULL;
    if (g2d_zona_polis(&pm, lienzo->w, lienzo->h, par_impar, &f0, &c0, &mh, &mw, &zm)) {
        g2d_pintar_zona_actual(doc, vctx, vpag_fb, base_m, st, f0, c0, mh, mw, zm, 0, lienzo, depth);
    }
    free(zm); g2d_path_clear(&pm);
}

static void g2d_trazar_path(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const double base_m[6], const g2d_estado *st, const g2d_path *path_u, g2d_lienzo *lienzo, int depth) {
    if (path_u->n_subs == 0) return;
    double k_sc = hypot(st->ctm[0], st->ctm[1]);
    double k_sc2 = hypot(st->ctm[2], st->ctm[3]);
    double k_max = (k_sc > k_sc2) ? k_sc : k_sc2;
    if (st->lw * k_max <= 1e-6) return;
    double sum_g_px = 0.0;
    int n_dash_eff = st->n_dash;
    for (int k = 0; k < n_dash_eff; k++) sum_g_px += st->dash[k] * k_max;
    if (n_dash_eff > 0 && sum_g_px < 0.5) n_dash_eff = 0;

    uint8_t *u_mask = NULL;
    int uf0 = lienzo->h, uc0 = lienzo->w, uf1 = 0, uc1 = 0;
    for (int s = 0; s < path_u->n_subs; s++) {
        g2d_subpath *sp = &path_u->subs[s];
        if (sp->n == 0) continue;
        if (sp->cerrado && sp->n >= 3) g2d_sub_orientar_derecho(sp);
        g2d_path p_tr_u; g2d_path_init(&p_tr_u);
        g2d_trazar_subpath_con_guiones(sp->x, sp->y, sp->n, sp->cerrado, st->lw, st->cap, st->join, st->miter, st->dash, n_dash_eff, st->dash_phase, &p_tr_u);
        g2d_path p_tr; g2d_path_init(&p_tr);
        for (int k = 0; k < p_tr_u.n_subs; k++) {
            const g2d_subpath *sk = &p_tr_u.subs[k];
            if (sk->n < 2) continue;
            g2d_subpath *sm = g2d_path_nuevo_sub(&p_tr, sk->cerrado);
            for (int i = 0; i < sk->n; i++) {
                double ux = sk->x[i], uy = sk->y[i];
                g2d_sub_add_pt(sm, st->ctm[0]*ux + st->ctm[2]*uy + st->ctm[4], st->ctm[1]*ux + st->ctm[3]*uy + st->ctm[5]);
            }
        }
        g2d_path_clear(&p_tr_u);
        int f0, c0, mh, mw; uint8_t *zm = NULL;
        if (g2d_zona_polis(&p_tr, lienzo->w, lienzo->h, 0, &f0, &c0, &mh, &mw, &zm)) {
            if (!u_mask) u_mask = (uint8_t *)calloc((size_t)lienzo->w * (size_t)lienzo->h, 1u);
            if (u_mask) {
                if (f0 < uf0) uf0 = f0;
                if (c0 < uc0) uc0 = c0;
                if (f0 + mh > uf1) uf1 = f0 + mh;
                if (c0 + mw > uc1) uc1 = c0 + mw;
                for (int r = 0; r < mh; r++) {
                    uint8_t *dst_r = u_mask + (size_t)(f0 + r) * (size_t)lienzo->w + (size_t)c0;
                    const uint8_t *src_r = zm + (size_t)r * (size_t)mw;
                    for (int c = 0; c < mw; c++) if (src_r[c]) dst_r[c] = 1u;
                }
            }
        }
        free(zm); g2d_path_clear(&p_tr);
    }
    if (u_mask && uf1 > uf0 && uc1 > uc0) {
        int mh = uf1 - uf0, mw = uc1 - uc0;
        uint8_t *zm = (uint8_t *)malloc((size_t)mh * (size_t)mw);
        if (zm) {
            for (int r = 0; r < mh; r++) memcpy(zm + (size_t)r * (size_t)mw, u_mask + (size_t)(uf0 + r) * (size_t)lienzo->w + (size_t)uc0, (size_t)mw);
            g2d_pintar_zona_actual(doc, vctx, vpag_fb, base_m, st, uf0, uc0, mh, mw, zm, 1, lienzo, depth);
            free(zm);
        }
    }
    free(u_mask);
}

static int g2d_parse_pdf_str(const uint8_t **cur, const uint8_t *fin, uint8_t *out, int max_out) {
    const uint8_t *p = *cur;
    if (p >= fin || *p != 0x28u) return 0;
    p++; int par = 1, n = 0;
    while (p < fin && par > 0) {
        uint8_t c = *p++;
        if (c == 0x5Cu && p < fin) {
            uint8_t e = *p++;
            if (e == 'n') c = 0x0Au;
            else if (e == 'r') c = 0x0Du;
            else if (e == 't') c = 0x09u;
            else if (e == 'b') c = 0x08u;
            else if (e == 'f') c = 0x0Cu;
            else if (e >= '0' && e <= '7') {
                int v = e - '0';
                for (int k = 0; k < 2 && p < fin && *p >= '0' && *p <= '7'; k++) v = (v << 3) | (*p++ - '0');
                c = (uint8_t)v;
            } else c = e;
            if (n < max_out) out[n++] = c;
            continue;
        }
        if (c == 0x28u) { par++; if (n < max_out) out[n++] = c; }
        else if (c == 0x29u) { par--; if (par > 0 && n < max_out) out[n++] = c; }
        else if (n < max_out) out[n++] = c;
    }
    *cur = p;
    return n;
}

static int g2d_parse_hex_str(const uint8_t **cur, const uint8_t *fin, uint8_t *out, int max_out) {
    const uint8_t *p = *cur;
    if (p >= fin || *p != 0x3Cu) return 0;
    p++; int n = 0, hi = -1;
    while (p < fin && *p != 0x3Eu) {
        uint8_t c = *p++;
        int v = (c >= '0' && c <= '9') ? (c - '0') : ((c >= 'a' && c <= 'f') ? (c - 'a' + 10) : ((c >= 'A' && c <= 'F') ? (c - 'A' + 10) : -1));
        if (v < 0) continue;
        if (hi < 0) hi = v;
        else { if (n < max_out) out[n++] = (uint8_t)((hi << 4) | v); hi = -1; }
    }
    if (hi >= 0 && n < max_out) out[n++] = (uint8_t)(hi << 4);
    if (p < fin && *p == 0x3Eu) p++;
    *cur = p;
    return n;
}

static void g2d_exec_stream(const thp_documento *doc, thp_vista vctx, thp_vista vpag_fb, const uint8_t *flujo, size_t tam, const double base_m[6], g2d_estado *st_io, g2d_lienzo *lienzo, int depth) {
    if (!flujo || tam == 0 || depth > 5) return;
    int prev_depth = g_cur_depth;
    g_cur_depth = depth;
    size_t npix = (size_t)lienzo->w * (size_t)lienzo->h;
    g2d_estado st; g2d_clonar_estado(&st, st_io, npix);
    g2d_estado pila[32]; int sp = 0;
    g2d_path path; g2d_path_init(&path);
    g2d_path clip_txt; g2d_path_init(&clip_txt);
    int pend_clip = 0, pend_clip_eo = 0, bx_depth = 0, ocg_skip = 0;

    double nums[32], arr_nums[64];
    int n_num = 0, n_arr = 0;
    char ult_nom[64] = {0}, pen_nom[64] = {0};
    g2d_tj_item tj_items[64]; int n_tj = 0;

    const uint8_t *p = flujo, *fin = flujo + tam;
    int ops_guard = 0;
    int max_ops_g = (tam > 500000u && tam < 4000000u) ? 1500000 : 25000000;
    while (p < fin && ++ops_guard < max_ops_g) {
        p = g2d_skip_ws(p, fin);
        if (p >= fin) break;
        if (*p == 0x2Fu) {
            p++;
            const uint8_t *n0 = p;
            while (p < fin && *p > 0x20u && *p != 0x2Fu && *p != 0x5Bu && *p != 0x5Du && *p != 0x28u && *p != 0x29u && *p != 0x3Cu && *p != 0x3Eu) p++;
            size_t nl = (size_t)(p - n0);
            if (nl >= sizeof(ult_nom)) nl = sizeof(ult_nom) - 1u;
            memcpy(pen_nom, ult_nom, sizeof(ult_nom));
            memcpy(ult_nom, n0, nl); ult_nom[nl] = 0;
            continue;
        }
        if (*p == 0x28u) {
            n_tj = 1; tj_items[0].es_ajuste = 0; tj_items[0].es_hex = 0;
            tj_items[0].len = g2d_parse_pdf_str(&p, fin, tj_items[0].bytes, 255);
            continue;
        }
        if (*p == 0x3Cu && (p + 1 >= fin || p[1] != 0x3Cu)) {
            n_tj = 1; tj_items[0].es_ajuste = 0; tj_items[0].es_hex = 1;
            tj_items[0].len = g2d_parse_hex_str(&p, fin, tj_items[0].bytes, 255);
            continue;
        }
        if (*p == 0x5Bu) {
            p++; n_arr = 0; n_tj = 0;
            int max_ops_g = (tam > 500000u && tam < 4000000u) ? 1500000 : 25000000;
    while (p < fin && ++ops_guard < max_ops_g) {
                p = g2d_skip_ws(p, fin);
                if (p >= fin || *p == 0x5Du) { if (p < fin) p++; break; }
                double vn = 0.0;
                if (g2d_leer_num(&p, fin, &vn)) {
                    if (n_arr < 64) arr_nums[n_arr++] = vn;
                    if (n_tj < 64) { tj_items[n_tj].es_ajuste = 1; tj_items[n_tj].aj = vn; n_tj++; }
                } else if (*p == 0x28u) {
                    if (n_tj < 64) {
                        tj_items[n_tj].es_ajuste = 0; tj_items[n_tj].es_hex = 0;
                        tj_items[n_tj].len = g2d_parse_pdf_str(&p, fin, tj_items[n_tj].bytes, 255);
                        n_tj++;
                    } else { uint8_t dummy[8]; (void)g2d_parse_pdf_str(&p, fin, dummy, 4); }
                } else if (*p == 0x3Cu && (p + 1 >= fin || p[1] != 0x3Cu)) {
                    if (n_tj < 64) {
                        tj_items[n_tj].es_ajuste = 0; tj_items[n_tj].es_hex = 1;
                        tj_items[n_tj].len = g2d_parse_hex_str(&p, fin, tj_items[n_tj].bytes, 255);
                        n_tj++;
                    } else { uint8_t dummy[8]; (void)g2d_parse_hex_str(&p, fin, dummy, 4); }
                } else {
                    p = g2d_fin_valor_compuesto(p, fin);
                }
            }
            continue;
        }
        if ((*p == 0x3Cu || *p == 0x3Eu) && p + 1 < fin && p[1] == *p) { p += 2; continue; }
        double v = 0.0;
        if (g2d_leer_num(&p, fin, &v)) { if (n_num < 32) nums[n_num++] = v; continue; }

        const uint8_t *t0 = p;
        while (p < fin && *p > 0x20u && *p != 0x25u && *p != 0x2Fu && *p != 0x5Bu && *p != 0x5Du && *p != 0x28u && *p != 0x29u && *p != 0x3Cu && *p != 0x3Eu) p++;
        size_t tl = (size_t)(p - t0);
        if (tl == 0) { p++; continue; }

        if (tl == 2 && memcmp(t0, "BX", 2) == 0) { bx_depth++; n_num = 0; continue; }
        if (tl == 2 && memcmp(t0, "EX", 2) == 0) { if (bx_depth > 0) bx_depth--; n_num = 0; continue; }
        if (bx_depth > 0) { n_num = 0; continue; }
        if (tl == 3 && memcmp(t0, "EMC", 3) == 0) { ocg_skip = 0; n_num = 0; continue; }
        if (ocg_skip) { n_num = 0; continue; }

        if (tl == 1 && *t0 == 'q') {
            if (sp < 31) { pila[sp++] = st; st.owns_recorte = 0; st.owns_smask = 0; }
            n_num = 0;
        } else if (tl == 1 && *t0 == 'Q') {
            if (sp > 0) { g2d_liberar_estado(&st); st = pila[--sp]; }
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
            double m_in[6] = {nums[n_num-6], nums[n_num-5], nums[n_num-4], nums[n_num-3], nums[n_num-2], nums[n_num-1]};
            g2d_mat_mul(m_in, st.ctm, st.ctm);
            n_num = 0;
        } else if (tl == 1 && *t0 == 'w' && n_num >= 1) {
            st.lw = nums[n_num - 1]; n_num = 0;
        } else if (tl == 1 && *t0 == 'J' && n_num >= 1) {
            st.cap = (int)nums[n_num - 1]; n_num = 0;
        } else if (tl == 1 && *t0 == 'j' && n_num >= 1) {
            st.join = (int)nums[n_num - 1]; n_num = 0;
        } else if (tl == 1 && *t0 == 'M' && n_num >= 1) {
            st.miter = nums[n_num - 1]; n_num = 0;
        } else if (tl == 1 && *t0 == 'd' && n_num >= 1) {
            st.dash_phase = nums[n_num - 1];
            st.n_dash = (n_arr <= 32) ? n_arr : 32;
            for (int k = 0; k < st.n_dash; k++) st.dash[k] = arr_nums[k];
            n_arr = 0; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "rg", 2) == 0 && n_num >= 3) {
            double r = nums[n_num-3], g = nums[n_num-2], b = nums[n_num-1];
            if (r > 1.0 || g > 1.0 || b > 1.0) { r = fmin(1.0, r); g = fmin(1.0, g); b = fmin(1.0, b); }
            st.cs_f_mode = 0; st.col_f[0] = (float)r; st.col_f[1] = (float)g; st.col_f[2] = (float)b; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "RG", 2) == 0 && n_num >= 3) {
            double r = nums[n_num-3], g = nums[n_num-2], b = nums[n_num-1];
            if (r > 1.0 || g > 1.0 || b > 1.0) { r = fmin(1.0, r); g = fmin(1.0, g); b = fmin(1.0, b); }
            st.cs_s_mode = 0; st.col_s[0] = (float)r; st.col_s[1] = (float)g; st.col_s[2] = (float)b; n_num = 0;
        } else if (tl == 1 && (*t0 == 'k' || *t0 == 'K') && n_num >= 4) {
            double c = fmax(0.0, fmin(1.0, nums[n_num-4])), m = fmax(0.0, fmin(1.0, nums[n_num-3]));
            double y = fmax(0.0, fmin(1.0, nums[n_num-2])), k_v = fmax(0.0, fmin(1.0, nums[n_num-1]));
            float r = (float)((1.0 - c) * (1.0 - k_v)), g = (float)((1.0 - m) * (1.0 - k_v)), b = (float)((1.0 - y) * (1.0 - k_v));
            if (*t0 == 'k') { st.cs_f_mode = 0; st.col_f[0] = r; st.col_f[1] = g; st.col_f[2] = b; }
            else            { st.cs_s_mode = 0; st.col_s[0] = r; st.col_s[1] = g; st.col_s[2] = b; }
            n_num = 0;
        } else if (tl == 1 && *t0 == 'g' && n_num >= 1) {
            st.cs_f_mode = 0; st.col_f[0] = st.col_f[1] = st.col_f[2] = (float)nums[n_num-1]; n_num = 0;
        } else if (tl == 1 && *t0 == 'G' && n_num >= 1) {
            st.cs_s_mode = 0; st.col_s[0] = st.col_s[1] = st.col_s[2] = (float)nums[n_num-1]; n_num = 0;
        } else if (tl == 2 && (memcmp(t0, "cs", 2) == 0 || memcmp(t0, "CS", 2) == 0)) {
            int is_s = (t0[0] == 'C');
            int mode = 0; thp_vista vcs = {NULL, 0};
            if (strcmp(ult_nom, "Pattern") == 0) mode = 5;
            else if (strcmp(ult_nom, "DeviceRGB") == 0 || strcmp(ult_nom, "DeviceGray") == 0) mode = 0;
            else {
                vcs = g2d_resolver_recurso(doc, vctx, vpag_fb, "/ColorSpace", ult_nom, NULL);
                if (vcs.ptr) {
                    if (thp_buscar_clave(vcs, "/Pattern")) mode = 5;
                    else if (thp_buscar_clave(vcs, "/Separation") || thp_buscar_clave(vcs, "/DeviceN")) mode = 1;
                    else if (thp_buscar_clave(vcs, "/Indexed")) mode = 3;
                }
            }
            if (is_s) { st.cs_s_mode = mode; st.vcs_s = vcs; }
            else { st.cs_f_mode = mode; st.vcs_f = vcs; }
            n_num = 0;
        } else if ((tl == 2 || tl == 3) && (memcmp(t0, "sc", 2) == 0 || memcmp(t0, "SC", 2) == 0)) {
            int is_s = (t0[0] == 'S');
            if (!is_s && st.cs_f_mode == 5) {
                if (n_num >= 3) { st.col_f[0] = (float)nums[n_num-3]; st.col_f[1] = (float)nums[n_num-2]; st.col_f[2] = (float)nums[n_num-1]; }
                st.vpat_f = g2d_resolver_recurso(doc, vctx, vpag_fb, "/Pattern", ult_nom, &st.oid_pat_f);
            } else if (is_s) {
                g2d_aplicar_color(doc, st.vcs_s, st.cs_s_mode, nums, n_num, st.col_s);
            } else {
                g2d_aplicar_color(doc, st.vcs_f, st.cs_f_mode, nums, n_num, st.col_f);
            }
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "gs", 2) == 0) {
            thp_vista vgs = g2d_resolver_recurso(doc, vctx, vpag_fb, "/ExtGState", ult_nom, NULL);
            if (vgs.ptr) {
                double v_ca = 0.0;
                if (thp_leer_vector_reales(doc, vgs, "/ca", &v_ca, 1) == 1) st.ca_f = (float)v_ca;
                if (thp_leer_vector_reales(doc, vgs, "/CA", &v_ca, 1) == 1) st.ca_s = (float)v_ca;
                if (thp_leer_vector_reales(doc, vgs, "/LW", &v_ca, 1) == 1) st.lw = v_ca;
                if (thp_leer_vector_reales(doc, vgs, "/LC", &v_ca, 1) == 1) st.cap = (int)v_ca;
                if (thp_leer_vector_reales(doc, vgs, "/LJ", &v_ca, 1) == 1) st.join = (int)v_ca;
                if (thp_leer_vector_reales(doc, vgs, "/ML", &v_ca, 1) == 1) st.miter = v_ca;
                const uint8_t *p_gd = thp_buscar_clave(vgs, "/D");
                if (p_gd) {
                    const uint8_t *qd = g2d_skip_ws(p_gd, vgs.ptr + vgs.tam), *fd = vgs.ptr + vgs.tam;
                    if (qd < fd && *qd == 0x5Bu) qd++;
                    qd = g2d_skip_ws(qd, fd);
                    if (qd < fd && *qd == 0x5Bu) {
                        qd++; st.n_dash = 0;
                        while (qd < fd && *qd != 0x5Du) {
                            double vd_n = 0.0;
                            if (g2d_leer_num(&qd, fd, &vd_n)) { if (st.n_dash < 32) st.dash[st.n_dash++] = vd_n; }
                            else qd++;
                        }
                        if (qd < fd && *qd == 0x5Du) qd++;
                        double ph_n = 0.0;
                        if (g2d_leer_num(&qd, fd, &ph_n)) st.dash_phase = ph_n;
                    }
                }
                const uint8_t *p_gf = thp_buscar_clave(vgs, "/Font");
                if (p_gf) {
                    const uint8_t *qf = g2d_skip_ws(p_gf, vgs.ptr + vgs.tam), *ff = vgs.ptr + vgs.tam;
                    if (qf < ff && *qf == 0x5Bu) qf++;
                    const uint8_t *af_r = NULL;
                    int id_f_gs = g2d_parse_ref_at(qf, ff, &af_r);
                    if (id_f_gs > 0 && af_r) {
                        double fsz_gs = 12.0;
                        if (g2d_leer_num(&af_r, ff, &fsz_gs)) {
                            st.font_oid = id_f_gs; st.font_name[0] = 0;
                            st.tf_sz = fsz_gs;
                        }
                    }
                }
                const uint8_t *pbm_g = thp_buscar_clave(vgs, "/BM");
                if (pbm_g) {
                    const uint8_t *q = pbm_g, *qf = vgs.ptr + vgs.tam;
                    while (q < qf && *q <= 0x20u) q++;
                    int is_arr = (q < qf && *q == 0x5Bu);
                    if (is_arr) q++;
                    while (q < qf) {
                        while (q < qf && *q <= 0x20u) q++;
                        if (q >= qf || (is_arr && *q == 0x5Du)) break;
                        if (*q == 0x2Fu) {
                            q++; const uint8_t *b0 = q;
                            while (q < qf && *q > 0x20u && *q != 0x2Fu && *q != 0x5Du && *q != 0x3Eu) q++;
                            size_t bl = (size_t)(q - b0);
                            if ((bl == 6 && memcmp(b0, "Normal", 6) == 0) || (bl == 10 && memcmp(b0, "Compatible", 10) == 0)) { st.bm = 0; break; }
                            if (bl == 8 && memcmp(b0, "Multiply", 8) == 0) { st.bm = 1; break; }
                            if (bl == 6 && memcmp(b0, "Screen", 6) == 0) { st.bm = 2; break; }
                            if (bl == 6 && memcmp(b0, "Darken", 6) == 0) { st.bm = 3; break; }
                            if (bl == 7 && memcmp(b0, "Lighten", 7) == 0) { st.bm = 4; break; }
                            if (bl == 10 && memcmp(b0, "Difference", 10) == 0) { st.bm = 5; break; }
                            if (bl == 3 && memcmp(b0, "Hue", 3) == 0) { st.bm = 12; break; }
                            if (bl == 10 && memcmp(b0, "Saturation", 10) == 0) { st.bm = 13; break; }
                            if (bl == 5 && memcmp(b0, "Color", 5) == 0) { st.bm = 14; break; }
                            if (bl == 10 && memcmp(b0, "Luminosity", 10) == 0) { st.bm = 15; break; }
                            if (!is_arr) break;
                        } else break;
                    }
                }
                if (thp_buscar_clave(vgs, "/SMask")) {
                    int id_g = thp_leer_ref_clave(vgs, "/G");
                    if (id_g > 0 && doc) {
                        size_t mlen = 0; thp_vista vmd = {NULL, 0};
                        uint8_t *mfl = thp_extraer_flujo_objeto(doc, id_g, &mlen, &vmd);
                        if (!vmd.ptr) vmd = thp_resolver_objeto(doc, id_g);
                        if (mfl && mlen > 0) {
                            g2d_lienzo *l_sm = g2d_lienzo_crear(lienzo->w, lienzo->h, 0);
                            if (l_sm) {
                                g2d_estado st_m; memset(&st_m, 0, sizeof(st_m));
                                memcpy(st_m.ctm, st.ctm, sizeof(st.ctm));
                                st_m.ca_f = 1.0f; st_m.ca_s = 1.0f; st_m.lw = 1.0; st_m.miter = 10.0;
                                double mbox[4] = {-1e6, -1e6, 1e6, 1e6};
                                if (thp_leer_vector_reales(doc, vmd, "/BBox", mbox, 4) == 4) {
                                    g2d_path p_bb; g2d_path_init(&p_bb);
                                    g2d_path_rect(&p_bb, mbox[0], mbox[1], mbox[2] - mbox[0], mbox[3] - mbox[1]);
                                    g2d_intersectar_recorte(&st_m, &p_bb, 0, l_sm->w, l_sm->h);
                                    g2d_path_clear(&p_bb);
                                }
                                g2d_exec_stream(doc, vmd, vpag_fb, mfl, mlen, base_m, &st_m, l_sm, depth + 1);
                                g2d_liberar_estado(&st_m);
                                if (st.owns_smask) free(st.smask);
                                st.smask = (float *)malloc(npix * sizeof(float));
                                st.owns_smask = 1;
                                if (st.smask) {
                                    for (size_t k = 0; k < npix; k++) {
                                        /* En un grupo de luminosidad con fondo negro implicito, p ya esta premultiplicado por a */
                                        st.smask[k] = 0.30f * l_sm->p[k*3+0] + 0.59f * l_sm->p[k*3+1] + 0.11f * l_sm->p[k*3+2];
                                    }
                                }
                                g2d_lienzo_liberar(l_sm);
                            }
                        }
                        free(mfl);
                    }
                }
            }
            n_num = 0;
        } else if (tl == 1 && *t0 == 'm' && n_num >= 2) {
            if (pend_clip && path.n_subs > 0) { g2d_intersectar_recorte(&st, &path, pend_clip_eo, lienzo->w, lienzo->h); g2d_path_clear(&path); pend_clip = 0; }
            g2d_path_move(&path, nums[n_num-2], nums[n_num-1]); n_num = 0;
        } else if (tl == 1 && *t0 == 'l' && n_num >= 2) {
            g2d_path_line(&path, nums[n_num-2], nums[n_num-1]); n_num = 0;
        } else if (tl == 1 && *t0 == 'c' && n_num >= 6) {
            g2d_path_cubic(&path, nums[n_num-6], nums[n_num-5], nums[n_num-4], nums[n_num-3], nums[n_num-2], nums[n_num-1]); n_num = 0;
        } else if (tl == 1 && *t0 == 'v' && n_num >= 4) {
            g2d_path_cubic(&path, path.cur_x, path.cur_y, nums[n_num-4], nums[n_num-3], nums[n_num-2], nums[n_num-1]); n_num = 0;
        } else if (tl == 1 && *t0 == 'y' && n_num >= 4) {
            g2d_path_cubic(&path, nums[n_num-4], nums[n_num-3], nums[n_num-2], nums[n_num-1], nums[n_num-2], nums[n_num-1]); n_num = 0;
        } else if (tl == 1 && *t0 == 'h') {
            g2d_path_close(&path); n_num = 0;
        } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
            if (pend_clip && path.n_subs > 0) { g2d_intersectar_recorte(&st, &path, pend_clip_eo, lienzo->w, lienzo->h); g2d_path_clear(&path); pend_clip = 0; }
            g2d_path_rect(&path, nums[n_num-4], nums[n_num-3], nums[n_num-2], nums[n_num-1]); n_num = 0;
        } else if (tl == 1 && *t0 == 'W') {
            pend_clip = 1; pend_clip_eo = 0; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "W*", 2) == 0) {
            pend_clip = 1; pend_clip_eo = 1; n_num = 0;
        } else if (tl == 1 && *t0 == 'n') {
            if (pend_clip) { g2d_intersectar_recorte(&st, &path, pend_clip_eo, lienzo->w, lienzo->h); pend_clip = 0; }
            g2d_path_clear(&path); n_num = 0;
        } else if ((tl == 1 && (*t0 == 'f' || *t0 == 'F')) || (tl == 2 && memcmp(t0, "f*", 2) == 0)) {
            int eo = (tl == 2);
            if (pend_clip) { g2d_intersectar_recorte(&st, &path, pend_clip_eo, lienzo->w, lienzo->h); pend_clip = 0; }
            if (++g_paints_pag <= 8000) g2d_rellenar_path(doc, vctx, vpag_fb, base_m, &st, &path, eo, lienzo, depth);
            g2d_path_clear(&path); n_num = 0;
        } else if (tl == 1 && (*t0 == 'S' || *t0 == 's')) {
            if (*t0 == 's') g2d_path_close(&path);
            if (pend_clip) { g2d_intersectar_recorte(&st, &path, pend_clip_eo, lienzo->w, lienzo->h); pend_clip = 0; }
            if (++g_paints_pag <= 8000) g2d_trazar_path(doc, vctx, vpag_fb, base_m, &st, &path, lienzo, depth);
            g2d_path_clear(&path); n_num = 0;
        } else if ((tl == 1 && (*t0 == 'B' || *t0 == 'b')) || (tl == 2 && (memcmp(t0, "B*", 2) == 0 || memcmp(t0, "b*", 2) == 0))) {
            if (t0[0] == 'b') g2d_path_close(&path);
            int eo = (tl == 2);
            if (pend_clip) { g2d_intersectar_recorte(&st, &path, pend_clip_eo, lienzo->w, lienzo->h); pend_clip = 0; }
            if (st.ca_f < 0.999f || st.ca_s < 0.999f) {
                /* ISO 32000-1 11.7.4.4 (trazo y relleno): B con alfa actua como grupo knockout implicito */
                g2d_lienzo *l_ko = g2d_lienzo_crear(lienzo->w, lienzo->h, 0);
                if (l_ko) {
                    g2d_rellenar_path(doc, vctx, vpag_fb, base_m, &st, &path, eo, l_ko, depth + 1);
                    /* En knockout, el trazo reemplaza donde pinta sobre el relleno */
                    double k_sc = hypot(st.ctm[0], st.ctm[1]);
                    double ancho_s = st.lw * k_sc;
                    g2d_path p_tr; g2d_path_init(&p_tr);
                    for (int s = 0; s < path.n_subs; s++) {
                        const g2d_subpath *sp_s = &path.subs[s];
                        double *sx = (double *)malloc((size_t)sp_s->n * sizeof(double));
                        double *sy = (double *)malloc((size_t)sp_s->n * sizeof(double));
                        for (int i = 0; i < sp_s->n; i++) {
                            sx[i] = fmax(-1e5, fmin(1e5, st.ctm[0]*sp_s->x[i] + st.ctm[2]*sp_s->y[i] + st.ctm[4]));
                            sy[i] = fmax(-1e5, fmin(1e5, st.ctm[1]*sp_s->x[i] + st.ctm[3]*sp_s->y[i] + st.ctm[5]));
                        }
                        g2d_contorno_trazo_sub(sx, sy, sp_s->n, ancho_s, st.cap, st.join, sp_s->cerrado, st.miter, &p_tr);
                        free(sx); free(sy);
                    }
                    int f0, c0, mh, mw; uint8_t *zm = NULL;
                    if (g2d_zona_polis(&p_tr, l_ko->w, l_ko->h, 0, &f0, &c0, &mh, &mw, &zm)) {
                        for (int r = 0; r < mh; r++) {
                            for (int c = 0; c < mw; c++) {
                                if (!zm[(size_t)r * (size_t)mw + (size_t)c]) continue;
                                size_t idx = (size_t)(f0 + r) * (size_t)l_ko->w + (size_t)(c0 + c);
                                l_ko->p[idx*3+0] = st.col_s[0] * st.ca_s;
                                l_ko->p[idx*3+1] = st.col_s[1] * st.ca_s;
                                l_ko->p[idx*3+2] = st.col_s[2] * st.ca_s;
                                l_ko->a[idx] = st.ca_s;
                            }
                        }
                    }
                    free(zm); g2d_path_clear(&p_tr);
                    g2d_componer_grupo(lienzo, l_ko, 1.0f, st.bm, st.recorte, st.smask);
                    g2d_lienzo_liberar(l_ko);
                }
            } else {
                if (++g_paints_pag <= 8000) g2d_rellenar_path(doc, vctx, vpag_fb, base_m, &st, &path, eo, lienzo, depth);
                if (++g_paints_pag <= 8000) g2d_trazar_path(doc, vctx, vpag_fb, base_m, &st, &path, lienzo, depth);
            }
            g2d_path_clear(&path); n_num = 0;
        } else if (tl == 2 && memcmp(t0, "sh", 2) == 0) {
            int id_sh = -1;
            thp_vista vsh = g2d_resolver_recurso(doc, vctx, vpag_fb, "/Shading", ult_nom, &id_sh);
            g2d_pintar_sombreado_en_zona(doc, vsh, id_sh, st.ctm, 0, 0, 0, 0, NULL, lienzo, st.ca_f, st.bm, st.recorte, st.smask);
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Do", 2) == 0) {
            int id_xo = -1;
            ++g_do_pag; if ((depth >= 3 && g_do_pag > 750) || g_do_pag > 16384) { n_num = 0; continue; }
            thp_vista vxo = g2d_resolver_recurso(doc, vctx, vpag_fb, "/XObject", ult_nom, &id_xo);
            if (vxo.ptr && id_xo > 0) {
                if (thp_buscar_clave(vxo, "/Form")) {
                    size_t flen = 0;
                    uint8_t *fbuf = thp_extraer_flujo_objeto(doc, id_xo, &flen, NULL);
                    if (fbuf && flen > 0) {
                        g2d_estado st_f; g2d_clonar_estado(&st_f, &st, npix);
                        double mf[6] = {1, 0, 0, 1, 0, 0};
                        (void)g2d_leer_vector_superficial(doc, vxo, "/Matrix", mf, 6);
                        g2d_mat_mul(mf, st.ctm, st_f.ctm);
                        double fbb[4];
                        int tiene_fbb = (g2d_leer_vector_superficial(doc, vxo, "/BBox", fbb, 4) == 4);
                        if (tiene_fbb) {
                            g2d_path p_bb; g2d_path_init(&p_bb);
                            g2d_path_rect(&p_bb, fbb[0], fbb[1], fbb[2] - fbb[0], fbb[3] - fbb[1]);
                            g2d_intersectar_recorte(&st_f, &p_bb, 0, lienzo->w, lienzo->h);
                            g2d_path_clear(&p_bb);
                        }
                        const uint8_t *pgrp = g2d_buscar_clave_superficial(vxo, "/Group");
                        thp_vista vgrp = pgrp ? (thp_vista){pgrp, (size_t)(vxo.ptr + vxo.tam - pgrp)} : (thp_vista){NULL, 0};
                        if (vgrp.ptr) { const uint8_t *ge = g2d_fin_valor_compuesto(vgrp.ptr, vgrp.ptr + vgrp.tam); vgrp.tam = (size_t)(ge - vgrp.ptr); }
                        int es_transp = (vgrp.ptr != NULL && thp_buscar_clave(vgrp, "/Transparency") != NULL);
                        const uint8_t *pi_k = vgrp.ptr ? thp_buscar_clave(vgrp, "/I") : NULL;
                        const uint8_t *pi_v = pi_k ? g2d_skip_ws(pi_k, vgrp.ptr + vgrp.tam) : NULL;
                        int tiene_i_true = (pi_v && pi_v + 4 <= vgrp.ptr + vgrp.tam && memcmp(pi_v, "true", 4) == 0);
                        int tiene_i_false = (pi_v && pi_v + 5 <= vgrp.ptr + vgrp.tam && memcmp(pi_v, "false", 5) == 0);
                        int bm_sin_aislar = (!tiene_i_true && st.ca_f >= 0.999f && thp_buscar_clave(vxo, "/BM") != NULL && !thp_buscar_clave(vxo, "/ca"));
                        int es_aislado = (es_transp && !tiene_i_false && !bm_sin_aislar);
                        double fbb_c[4] = {fbb[0], fbb[1], fbb[2], fbb[3]};
                        if (es_aislado && depth < 4) {
                            g2d_lienzo *l_grp = g2d_lienzo_crear(lienzo->w, lienzo->h, 0);
                            if (l_grp) {
                                st_f.ca_f = 1.0f; st_f.ca_s = 1.0f; st_f.bm = 0;
                                g2d_exec_stream(doc, vxo, vpag_fb, fbuf, flen, st_f.ctm, &st_f, l_grp, depth + 1);
                                g2d_componer_grupo(lienzo, l_grp, st.ca_f, st.bm, st_f.recorte, st.smask);
                                g2d_lienzo_liberar(l_grp);
                            }
                        } else if (!es_aislado && depth == 0 && !st.smask) {
                            int hit = (g_fcache.oid == id_xo &&
                                       memcmp(g_fcache.lin_ctm, st_f.ctm, 4 * sizeof(double)) == 0 &&
                                       memcmp(g_fcache.col_f, st.col_f, sizeof(st.col_f)) == 0 &&
                                       memcmp(g_fcache.col_s, st.col_s, sizeof(st.col_s)) == 0 &&
                                       g_fcache.ca_f == st.ca_f && g_fcache.ca_s == st.ca_s && g_fcache.bm == st.bm);
                            if (hit && (g_fcache.lz || g_fcache.sp_xy)) {
                                int dx = (int)llround(st_f.ctm[4] - g_fcache.ref_tx);
                                int dy = (int)llround(st_f.ctm[5] - g_fcache.ref_ty);
                                if (g_fcache.sp_xy) {
                                    int dw = lienzo->w, dh = lienzo->h;
                                    int fast_op = (st.bm == 0 && !st.recorte && st.ca_f >= 0.999f);
                                    for (size_t k = 0; k < g_fcache.sp_n; k++) {
                                        int px = g_fcache.sp_xy[k*2+0] + dx;
                                        int py = g_fcache.sp_xy[k*2+1] + dy;
                                        if ((unsigned)px >= (unsigned)dw || (unsigned)py >= (unsigned)dh) continue;
                                        const float *q = g_fcache.sp_rgba + k * 4u;
                                        if (fast_op && q[3] >= 0.999f) {
                                            size_t didx = (size_t)py * (size_t)dw + (size_t)px;
                                            lienzo->p[didx*3+0] = q[0];
                                            lienzo->p[didx*3+1] = q[1];
                                            lienzo->p[didx*3+2] = q[2];
                                            lienzo->a[didx] = 1.0f;
                                        } else {
                                            g2d_mezclar_muestra(lienzo, px, py, q, q[3] * st.ca_f, st.bm, st.recorte, NULL);
                                        }
                                    }
                                } else {
                                    int ox = g_fcache.es_bbox_local ? ((int)llround(st_f.ctm[4]) + g_fcache.ox_base) : dx;
                                    int oy = g_fcache.es_bbox_local ? ((int)llround(st_f.ctm[5]) + g_fcache.oy_base) : dy;
                                    g2d_componer_grupo_desp(lienzo, g_fcache.lz, ox, oy, 1.0f, st.bm, st.recorte, NULL);
                                }
                            } else {
                                /* Evaluar si merece cachear como sello local (BBox pequeno) o disperso (flen > 4096) */
                                int cacheado = 0;
                                int permitir_cache = (g_last_form_oid == id_xo && memmem(fbuf, flen, " gs", 3) == NULL);
                                g_last_form_oid = id_xo;
                                if (permitir_cache && tiene_fbb) {
                                    double xs[4], ys[4];
                                    double cx[4] = {fbb_c[0], fbb_c[2], fbb_c[2], fbb_c[0]};
                                    double cy[4] = {fbb_c[1], fbb_c[1], fbb_c[3], fbb_c[3]};
                                    double xmin = 1e30, xmax = -1e30, ymin = 1e30, ymax = -1e30;
                                    for (int k = 0; k < 4; k++) {
                                        xs[k] = st_f.ctm[0]*cx[k] + st_f.ctm[2]*cy[k];
                                        ys[k] = st_f.ctm[1]*cx[k] + st_f.ctm[3]*cy[k];
                                        if (xs[k] < xmin) xmin = xs[k];
                                        if (xs[k] > xmax) xmax = xs[k];
                                        if (ys[k] < ymin) ymin = ys[k];
                                        if (ys[k] > ymax) ymax = ys[k];
                                    }
                                    int bx0 = (int)floor(xmin) - 1, by0 = (int)floor(ymin) - 1;
                                    int bw = (int)ceil(xmax) - bx0 + 2, bh = (int)ceil(ymax) - by0 + 2;
                                    if (bw > 0 && bh > 0 && bw <= lienzo->w && bh <= lienzo->h && (size_t)bw * (size_t)bh <= 262144u) {
                                        g2d_lienzo *lc = g2d_lienzo_crear(bw, bh, 0);
                                        if (lc) {
                                            g2d_estado st_c; memset(&st_c, 0, sizeof(st_c));
                                            memcpy(&st_c, &st, sizeof(g2d_estado));
                                            st_c.recorte = NULL; st_c.smask = NULL;
                                            memcpy(st_c.ctm, st_f.ctm, 4 * sizeof(double));
                                            st_c.ctm[4] = -(double)bx0;
                                            st_c.ctm[5] = -(double)by0;
                                            g2d_path p_bb2; g2d_path_init(&p_bb2);
                                            g2d_path_rect(&p_bb2, fbb_c[0], fbb_c[1], fbb_c[2] - fbb_c[0], fbb_c[3] - fbb_c[1]);
                                            g2d_intersectar_recorte(&st_c, &p_bb2, 0, bw, bh);
                                            g2d_path_clear(&p_bb2);
                                            g2d_exec_stream(doc, vxo, vpag_fb, fbuf, flen, base_m, &st_c, lc, depth + 1);
                                            g2d_liberar_estado(&st_c);
                                            g2d_fcache_reset();
                                            g_fcache.oid = id_xo;
                                            memcpy(g_fcache.lin_ctm, st_f.ctm, 4 * sizeof(double));
                                            memcpy(g_fcache.col_f, st.col_f, sizeof(st.col_f));
                                            memcpy(g_fcache.col_s, st.col_s, sizeof(st.col_s));
                                            g_fcache.ca_f = st.ca_f; g_fcache.ca_s = st.ca_s; g_fcache.bm = st.bm;
                                            g_fcache.es_bbox_local = 1;
                                            g_fcache.ox_base = bx0; g_fcache.oy_base = by0;
                                            g_fcache.ref_tx = st_f.ctm[4]; g_fcache.ref_ty = st_f.ctm[5];
                                            g_fcache.lz = lc;
                                            int ox = (int)llround(st_f.ctm[4]) + bx0;
                                            int oy = (int)llround(st_f.ctm[5]) + by0;
                                            g2d_componer_grupo_desp(lienzo, lc, ox, oy, 1.0f, st.bm, st.recorte, NULL);
                                            cacheado = 1;
                                        }
                                    }
                                }
                                if (permitir_cache && !cacheado && flen > 4096u && !st.recorte) {
                                    g2d_lienzo *lc = g2d_lienzo_crear(lienzo->w, lienzo->h, 0);
                                    if (lc) {
                                        g2d_exec_stream(doc, vxo, vpag_fb, fbuf, flen, base_m, &st_f, lc, depth + 1);
                                        size_t np_c = (size_t)lc->w * (size_t)lc->h, nnz = 0;
                                        for (size_t k = 0; k < np_c; k++) if (lc->a[k] > 1e-6f) nnz++;
                                        g2d_fcache_reset();
                                        g_fcache.oid = id_xo;
                                        memcpy(g_fcache.lin_ctm, st_f.ctm, 4 * sizeof(double));
                                        memcpy(g_fcache.col_f, st.col_f, sizeof(st.col_f));
                                        memcpy(g_fcache.col_s, st.col_s, sizeof(st.col_s));
                                        g_fcache.ca_f = st.ca_f; g_fcache.ca_s = st.ca_s; g_fcache.bm = st.bm;
                                        g_fcache.es_bbox_local = 0;
                                        g_fcache.ref_tx = st_f.ctm[4]; g_fcache.ref_ty = st_f.ctm[5];
                                        if (nnz > 0 && nnz <= 600000u) {
                                            g_fcache.sp_xy = (int32_t *)malloc(nnz * 2u * sizeof(int32_t));
                                            g_fcache.sp_rgba = (float *)malloc(nnz * 4u * sizeof(float));
                                            if (g_fcache.sp_xy && g_fcache.sp_rgba) {
                                                size_t w_i = 0;
                                                for (int y = 0; y < lc->h; y++) {
                                                    for (int x = 0; x < lc->w; x++) {
                                                        size_t idx = (size_t)y * (size_t)lc->w + (size_t)x;
                                                        float oa = lc->a[idx];
                                                        if (oa <= 1e-6f) continue;
                                                        g_fcache.sp_xy[w_i*2+0] = x;
                                                        g_fcache.sp_xy[w_i*2+1] = y;
                                                        g_fcache.sp_rgba[w_i*4+0] = lc->p[idx*3+0] / oa;
                                                        g_fcache.sp_rgba[w_i*4+1] = lc->p[idx*3+1] / oa;
                                                        g_fcache.sp_rgba[w_i*4+2] = lc->p[idx*3+2] / oa;
                                                        g_fcache.sp_rgba[w_i*4+3] = oa;
                                                        w_i++;
                                                    }
                                                }
                                                g_fcache.sp_n = w_i;
                                                g2d_componer_grupo(lienzo, lc, 1.0f, st.bm, NULL, NULL);
                                                g2d_lienzo_liberar(lc);
                                            } else {
                                                free(g_fcache.sp_xy); free(g_fcache.sp_rgba);
                                                g_fcache.sp_xy = NULL; g_fcache.sp_rgba = NULL;
                                                g_fcache.lz = lc;
                                                g2d_componer_grupo(lienzo, lc, 1.0f, st.bm, NULL, NULL);
                                            }
                                        } else {
                                            g_fcache.lz = lc;
                                            g2d_componer_grupo(lienzo, lc, 1.0f, st.bm, NULL, NULL);
                                        }
                                        cacheado = 1;
                                    }
                                }
                                if (!cacheado) {
                                    { double f_pat_m[6]; memcpy(f_pat_m, st_f.ctm, sizeof(f_pat_m)); g2d_exec_stream(doc, vxo, vpag_fb, fbuf, flen, f_pat_m, &st_f, lienzo, depth + 1); }
                                }
                            }
                        } else {
                            { double f_pat_m[6]; memcpy(f_pat_m, st_f.ctm, sizeof(f_pat_m)); g2d_exec_stream(doc, vxo, vpag_fb, fbuf, flen, f_pat_m, &st_f, lienzo, depth + 1); }
                        }
                        g2d_liberar_estado(&st_f);
                    }
                    free(fbuf);
                } else if (thp_buscar_clave(vxo, "/Image")) {
                    col_fill[0] = st.col_f[0]; col_fill[1] = st.col_f[1]; col_fill[2] = st.col_f[2]; g2d_pintar_imagen_xobject(doc, vxo, id_xo, st.ctm, lienzo, st.ca_f, st.bm, st.recorte, st.smask);
                }
            }
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "BT", 2) == 0) {
            st.tm[0] = 1; st.tm[1] = 0; st.tm[2] = 0; st.tm[3] = 1; st.tm[4] = 0; st.tm[5] = 0;
            memcpy(st.tlm, st.tm, sizeof(st.tm));
            g2d_path_clear(&clip_txt);
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "ET", 2) == 0) {
            if (clip_txt.n_subs > 0) {
                g2d_intersectar_recorte(&st, &clip_txt, 0, lienzo->w, lienzo->h);
                g2d_path_clear(&clip_txt);
            }
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tf", 2) == 0 && n_num >= 1) {
            snprintf(st.font_name, sizeof(st.font_name), "%s", ult_nom); st.font_oid = -1; st.font_oid = -1; st.font_oid = -1;
            st.tf_sz = nums[n_num - 1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tc", 2) == 0 && n_num >= 1) {
            st.tc = nums[n_num - 1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tw", 2) == 0 && n_num >= 1) {
            st.tw = nums[n_num - 1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tz", 2) == 0 && n_num >= 1) {
            st.tz = nums[n_num - 1] / 100.0; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "TL", 2) == 0 && n_num >= 1) {
            st.tl_lead = nums[n_num - 1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Ts", 2) == 0 && n_num >= 1) {
            st.ts_rise = nums[n_num - 1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tr", 2) == 0 && n_num >= 1) {
            st.tr_mode = (int)nums[n_num - 1]; n_num = 0;
        } else if (tl == 2 && (memcmp(t0, "Td", 2) == 0 || memcmp(t0, "TD", 2) == 0) && n_num >= 2) {
            double tx = nums[n_num - 2], ty = nums[n_num - 1];
            if (t0[1] == 'D') st.tl_lead = -ty;
            double m_td[6] = {1, 0, 0, 1, tx, ty};
            g2d_mat_mul(m_td, st.tlm, st.tlm);
            memcpy(st.tm, st.tlm, sizeof(st.tm));
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tm", 2) == 0 && n_num >= 6) {
            for (int k = 0; k < 6; k++) st.tm[k] = st.tlm[k] = nums[n_num - 6 + k];
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "T*", 2) == 0) {
            double m_td[6] = {1, 0, 0, 1, 0, -st.tl_lead};
            g2d_mat_mul(m_td, st.tlm, st.tlm);
            memcpy(st.tm, st.tlm, sizeof(st.tm));
            n_num = 0;
        } else if ((tl == 2 && (memcmp(t0, "Tj", 2) == 0 || memcmp(t0, "TJ", 2) == 0)) || (tl == 1 && (*t0 == '\'' || *t0 == '"'))) {
            if (*t0 == '\'' || *t0 == '"') {
                if (*t0 == '"' && n_num >= 2) { st.tw = nums[n_num - 2]; st.tc = nums[n_num - 1]; }
                double m_td[6] = {1, 0, 0, 1, 0, -st.tl_lead};
                g2d_mat_mul(m_td, st.tlm, st.tlm);
                memcpy(st.tm, st.tlm, sizeof(st.tm));
            }
            g2d_render_texto_items(doc, vctx, vpag_fb, tj_items, n_tj, &st, &clip_txt, lienzo, base_m, depth);
            n_tj = 0; n_num = 0;
        } else {
            n_num = 0;
        }
    }
    if (depth == 0 && g_clip_export_px && g_clip_export_w > 0 && g_clip_export_h > 0) {
        int wo = g_clip_export_w, ho = g_clip_export_h;
        if (!st.recorte) {
            memset(g_clip_export_px, 255, (size_t)wo * (size_t)ho);
        } else {
            for (int py = 0; py < ho; py++) {
                for (int px = 0; px < wo; px++) {
                    int acc = 0;
                    for (int dy = 0; dy < G2D_SS; dy++) {
                        const uint8_t *rr = st.recorte + (size_t)(py * G2D_SS + dy) * (size_t)lienzo->w + (size_t)(px * G2D_SS);
                        for (int dx = 0; dx < G2D_SS; dx++) acc += rr[dx] ? 1 : 0;
                    }
                    g_clip_export_px[(size_t)py * (size_t)wo + (size_t)px] = (uint8_t)((acc * 255 + (G2D_SS * G2D_SS) / 2) / (G2D_SS * G2D_SS));
                }
            }
        }
    }
    while (sp > 0) { sp--; g2d_liberar_estado(&pila[sp]); }
    g2d_liberar_estado(&st);
    g2d_path_clear(&path);
    g2d_path_clear(&clip_txt);
    g_cur_depth = prev_depth;
}

int thp_motor_general_2d_ejecutar(const thp_documento *doc, thp_vista vpag, thp_vista vres, const uint8_t *flujo, size_t tam, const double caja[4], int rot_grados, double escala_px, thp_lienzo_rgb *lienzo_out) {
    if (!flujo || tam == 0 || !lienzo_out) return -1;
    int keep_bg = (rot_grados & 65536) != 0;
    rot_grados &= ~65536;
    int w_s = lienzo_out->ancho_px * G2D_SS, h_s = lienzo_out->alto_px * G2D_SS;
    g2d_lienzo *l = g2d_lienzo_crear(w_s, h_s, 0);
    if (!l) return -1;
    if (keep_bg) {
        int w_o = lienzo_out->ancho_px, h_o = lienzo_out->alto_px;
        for (int py = 0; py < h_o; py++) {
            const uint8_t *sr = lienzo_out->rgb24 + (size_t)py * (size_t)w_o * 3u;
            for (int px = 0; px < w_o; px++) {
                if (sr[px*3+0] == 255u && sr[px*3+1] == 255u && sr[px*3+2] == 255u) continue;
                float r_f = (float)sr[px*3+0] * (1.0f / 255.0f);
                float g_f = (float)sr[px*3+1] * (1.0f / 255.0f);
                float b_f = (float)sr[px*3+2] * (1.0f / 255.0f);
                for (int dy = 0; dy < G2D_SS; dy++) {
                    size_t base_i = (size_t)(py * G2D_SS + dy) * (size_t)w_s + (size_t)(px * G2D_SS);
                    for (int dx = 0; dx < G2D_SS; dx++) {
                        size_t idx_s = base_i + (size_t)dx;
                        l->p[idx_s * 3u + 0u] = r_f;
                        l->p[idx_s * 3u + 1u] = g_f;
                        l->p[idx_s * 3u + 2u] = b_f;
                        l->a[idx_s] = 1.0f;
                    }
                }
            }
        }
    }

    double x0 = caja[0], y0 = caja[1];
    double wp = fabs(caja[2] - caja[0]), hp = fabs(caja[3] - caja[1]);
    double s = escala_px * (double)G2D_SS;
    int giro = ((rot_grados % 360) + 360) % 360;
    double base_m[6];
    if (giro == 90) {
        base_m[0] = 0; base_m[1] = s; base_m[2] = s; base_m[3] = 0; base_m[4] = -y0 * s; base_m[5] = -x0 * s;
    } else if (giro == 180) {
        base_m[0] = -s; base_m[1] = 0; base_m[2] = 0; base_m[3] = s; base_m[4] = (x0 + wp) * s; base_m[5] = -y0 * s;
    } else if (giro == 270) {
        base_m[0] = 0; base_m[1] = -s; base_m[2] = -s; base_m[3] = 0; base_m[4] = (y0 + hp) * s; base_m[5] = (x0 + wp) * s;
    } else {
        base_m[0] = s; base_m[1] = 0; base_m[2] = 0; base_m[3] = -s; base_m[4] = -x0 * s; base_m[5] = (y0 + hp) * s;
    }

    g2d_estado st; memset(&st, 0, sizeof(st));
    memcpy(st.ctm, base_m, sizeof(base_m));
    st.ca_f = 1.0f; st.ca_s = 1.0f;
    st.lw = 1.0; st.miter = 10.0; st.tz = 1.0; st.tf_sz = 12.0;
    st.tm[0] = 1; st.tm[3] = 1; st.tlm[0] = 1; st.tlm[3] = 1;

    g_clips_pag = 0; g_pats_pag = 0; g_do_pag = 0; g_paints_pag = 0; g_last_form_oid = -1;
    g2d_fcache_reset();
    g2d_exec_stream(doc, vres.ptr ? vres : vpag, vpag, flujo, tam, base_m, &st, l, 0);
    g2d_fcache_reset();
    g2d_resolver_a_rgb24(l, lienzo_out);
    g2d_liberar_estado(&st);
    g2d_lienzo_liberar(l);
    return 0;
}

int thp_motor_general_2d_ejecutar_clip(const thp_documento *doc, thp_vista vpag, thp_vista vres, const uint8_t *flujo, size_t tam, const double caja[4], int rot_grados, double escala_px, thp_lienzo_rgb *lienzo_out, uint8_t *clip_out_px) {
    g_clip_export_px = clip_out_px;
    g_clip_export_w = lienzo_out ? lienzo_out->ancho_px : 0;
    g_clip_export_h = lienzo_out ? lienzo_out->alto_px : 0;
    int rc = thp_motor_general_2d_ejecutar(doc, vpag, vres, flujo, tam, caja, rot_grados, escala_px, lienzo_out);
    g_clip_export_px = NULL; g_clip_export_w = 0; g_clip_export_h = 0;
    return rc;
}
