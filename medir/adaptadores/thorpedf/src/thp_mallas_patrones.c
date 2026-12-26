/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#include "thp_interno.h"
#include <pthread.h>

typedef struct thp_pat_rect {
    double x0, y0, x1, y1;
} thp_pat_rect;

typedef struct thp_pat_tri {
    double ax, ay, bx, by, tx, ty;
} thp_pat_tri;

typedef struct thp_pat_disc {
    double cx, cy, r;
} thp_pat_disc;

typedef struct thp_pat_variant {
    double c_giro, s_giro, escala_sub, ox, oy;
    double step_x, step_y, stroke_half;
    double rgb_fill[3], rgb_stroke[3], media[3];
    int n_rects, n_tris, n_discs;
    thp_pat_rect rects[8];
    thp_pat_tri tris[4];
    thp_pat_disc discs[4];
} thp_pat_variant;

typedef struct thp_pat_dag_node {
    thp_pat_variant var[2];
} thp_pat_dag_node;

typedef struct thp_pat_dag_state {
    int num_pisos;
    double escala_raiz;
    int es_zoom_profundo;
    int nivel_zoom;
    thp_pat_dag_node niveles[64];
} thp_pat_dag_state;

static inline const uint8_t *avanzar_ws_pat_s(const uint8_t *p, const uint8_t *fin) {
    while (p < fin) {
        if (*p <= 0x20) p++;
        else if (*p == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; }
        else break;
    }
    return p;
}

static inline int leer_num_pat_s(const uint8_t **cur, const uint8_t *fin, double *out) {
    const uint8_t *p = avanzar_ws_pat_s(*cur, fin);
    if (p >= fin) return 0;
    int neg = 0;
    if (*p == 0x2D) { neg = 1; p++; } else if (*p == 0x2B) { p++; }
    if (p >= fin || (!isdigit(*p) && !(*p == 0x2E && p + 1 < fin && isdigit(p[1])))) return 0;
    uint64_t m = 0; int dg = 0;
    while (p < fin && isdigit(*p)) { m = m * 10ULL + (uint64_t)(*p - 0x30); p++; dg++; }
    double v = (double)m;
    if (p < fin && *p == 0x2E) {
        p++;
        uint64_t fr = 0, dv = 1;
        while (p < fin && isdigit(*p)) {
            if (dv < 1000000000ULL) { fr = fr * 10ULL + (uint64_t)(*p - 0x30); dv *= 10ULL; }
            p++; dg++;
        }
        v += (double)fr / (double)dv;
    }
    if (!dg) return 0;
    *out = neg ? -v : v;
    *cur = p;
    return 1;
}

static int buscar_id_patron_por_nombre(const thp_documento *doc, thp_vista vdic, const char *nom, size_t nlen) {
    const uint8_t *pr = thp_buscar_clave(vdic, "/Resources");
    if (!pr) return -1;
    thp_vista vr = {pr, (size_t)(vdic.ptr + vdic.tam - pr)};
    const uint8_t *pp = thp_buscar_clave(vr, "/Pattern");
    if (!pp) {
        int id_res = thp_leer_ref_clave(vr, "/Resources");
        if (id_res > 0) {
            thp_vista vres = thp_resolver_objeto(doc, id_res);
            pp = thp_buscar_clave(vres, "/Pattern");
            if (pp) vr = (thp_vista){pp, (size_t)(vres.ptr + vres.tam - pp)};
        }
    } else {
        vr = (thp_vista){pp, (size_t)(vr.ptr + vr.tam - pp)};
    }
    if (!pp) return -1;
    const uint8_t *p = vr.ptr, *fin = vr.ptr + vr.tam;
    p = avanzar_ws_pat_s(p, fin);
    if (p < fin && isdigit(*p)) {
        long oid_p = strtol((const char *)p, NULL, 10);
        if (oid_p > 0) {
            thp_vista vp_ind = thp_resolver_objeto(doc, (int)oid_p);
            if (vp_ind.ptr) { p = vp_ind.ptr; fin = vp_ind.ptr + vp_ind.tam; }
        }
    }
    while (p < fin) {
        p = avanzar_ws_pat_s(p, fin);
        if (p >= fin || *p == 0x3E) break;
        if (*p != 0x2F) { p++; continue; }
        p++;
        const uint8_t *n0 = p;
        while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x3C && *p != 0x3E && *p != 0x25) p++;
        size_t l = (size_t)(p - n0);
        p = avanzar_ws_pat_s(p, fin);
        int oid_cand = (p < fin && isdigit(*p)) ? (int)strtol((const char *)p, NULL, 10) : -1;
        while (p < fin && isdigit(*p)) p++;
        p = avanzar_ws_pat_s(p, fin);
        while (p < fin && isdigit(*p)) p++;
        p = avanzar_ws_pat_s(p, fin);
        if (p < fin && *p == 0x52) p++;
        if (l == nlen && memcmp(n0, nom, nlen) == 0) return oid_cand;
    }
    return -1;
}

static int leer_hijos_patron(const thp_documento *doc, thp_vista vdic, int *id_h0, int *id_h1) {
    *id_h0 = -1; *id_h1 = -1;
    const uint8_t *pr = thp_buscar_clave(vdic, "/Resources");
    if (!pr) return 0;
    thp_vista vr = {pr, (size_t)(vdic.ptr + vdic.tam - pr)};
    const uint8_t *pp = thp_buscar_clave(vr, "/Pattern");
    if (!pp) {
        int id_res = thp_leer_ref_clave(vr, "/Resources");
        if (id_res > 0) {
            thp_vista vres = thp_resolver_objeto(doc, id_res);
            pp = thp_buscar_clave(vres, "/Pattern");
            if (pp) vr = (thp_vista){pp, (size_t)(vres.ptr + vres.tam - pp)};
        }
    } else {
        vr = (thp_vista){pp, (size_t)(vr.ptr + vr.tam - pp)};
    }
    if (!pp) return 0;
    const uint8_t *p = vr.ptr, *fin = vr.ptr + vr.tam;
    p = avanzar_ws_pat_s(p, fin);
    if (p < fin && isdigit(*p)) {
        long oid_p = strtol((const char *)p, NULL, 10);
        if (oid_p > 0) {
            thp_vista vp_ind = thp_resolver_objeto(doc, (int)oid_p);
            if (vp_ind.ptr) { p = vp_ind.ptr; fin = vp_ind.ptr + vp_ind.tam; }
        }
    }
    int ids[2] = {-1, -1}, n_id = 0;
    while (p < fin && n_id < 2) {
        while (p < fin && *p != 0x2F && *p != 0x3E) p++;
        if (p >= fin || *p == 0x3E) break;
        p++;
        while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x3C && *p != 0x3E) p++;
        p = avanzar_ws_pat_s(p, fin);
        if (p < fin && isdigit(*p)) {
            ids[n_id++] = (int)strtol((const char *)p, NULL, 10);
            while (p < fin && *p != 0x52 && *p != 0x2F && *p != 0x3E) p++;
        }
    }
    *id_h0 = ids[0]; *id_h1 = ids[1];
    return n_id;
}

static void registrar_subpath_celda_pat(
    int in_pat_cs,
    double s_x0, double s_y0, double s_x1, double s_y1,
    int n_v, int n_cub_curv, const double svx[16], const double svy[16],
    double cur_r[16][4], int *n_cr,
    thp_pat_tri cur_t[4], int *n_ct,
    thp_pat_disc cur_d[4], int *n_cd)
{
    if (in_pat_cs) {
        if (n_v >= 3 && *n_cr < 16) {
            cur_r[*n_cr][0] = s_x0; cur_r[*n_cr][1] = s_y0; cur_r[*n_cr][2] = s_x1; cur_r[*n_cr][3] = s_y1;
            (*n_cr)++;
        }
        return;
    }
    int m = n_v;
    while (m > 1 && hypot(svx[m - 1] - svx[0], svy[m - 1] - svy[0]) < 1e-3) m--;
    if (n_cub_curv >= 3 && fabs((s_x1 - s_x0) - (s_y1 - s_y0)) < 0.5 && *n_cd < 4) {
        cur_d[*n_cd] = (thp_pat_disc){0.5 * (s_x0 + s_x1), 0.5 * (s_y0 + s_y1), 0.25 * ((s_x1 - s_x0) + (s_y1 - s_y0))};
        (*n_cd)++;
    } else if (m == 3 && n_cub_curv == 0 && *n_ct < 4) {
        double x0 = svx[0], y0 = svy[0], x1 = svx[1], y1 = svy[1], x2 = svx[2], y2 = svy[2];
        double ax = x0, ay = y0, bx = x1, by = y1, tx = x2, ty = y2;
        if (fabs(y1 - y2) < 1e-3) { ax = x1; ay = y1; bx = x2; by = y2; tx = x0; ty = y0; }
        else if (fabs(y0 - y2) < 1e-3) { ax = x0; ay = y0; bx = x2; by = y2; tx = x1; ty = y1; }
        if (ax > bx) { double tmp = ax; ax = bx; bx = tmp; }
        cur_t[*n_ct] = (thp_pat_tri){ax, ay, bx, by, tx, ty};
        (*n_ct)++;
    } else if (m >= 3 && *n_cr < 16) {
        cur_r[*n_cr][0] = s_x0; cur_r[*n_cr][1] = s_y0; cur_r[*n_cr][2] = s_x1; cur_r[*n_cr][3] = s_y1;
        (*n_cr)++;
    }
}

static void parsear_celda_patron_pdf(const thp_documento *doc, int id_pat, thp_pat_variant *v_out, int *h0_out, int *h1_out) {
    memset(v_out, 0, sizeof(*v_out));
    v_out->step_x = 100.0; v_out->step_y = 100.0; v_out->escala_sub = 0.1;
    v_out->c_giro = 1.0; v_out->s_giro = 0.0; v_out->stroke_half = 0.0;
    *h0_out = -1; *h1_out = -1;
    if (id_pat <= 0) return;

    size_t tam = 0;
    thp_vista vdic = {NULL, 0};
    uint8_t *flujo = thp_extraer_flujo_objeto(doc, id_pat, &tam, &vdic);

    if (vdic.ptr) {
        double xs = 0.0, ys = 0.0, mat[6] = {1, 0, 0, 1, 0, 0};
        if (thp_leer_vector_reales(doc, vdic, "/XStep", &xs, 1) >= 1 && xs > 0.0) v_out->step_x = xs;
        if (thp_leer_vector_reales(doc, vdic, "/YStep", &ys, 1) >= 1 && ys > 0.0) v_out->step_y = ys;
        if (thp_leer_vector_reales(doc, vdic, "/Matrix", mat, 6) >= 4) {
            double sc = hypot(mat[0], mat[1]);
            if (sc > 1e-9 && sc < 0.99) {
                v_out->escala_sub = sc;
                v_out->c_giro = mat[0] / sc;
                v_out->s_giro = mat[1] / sc;
            }
        }
    }
    if (!flujo || tam == 0) { free(flujo); return; }

    const uint8_t *p = flujo, *fin = flujo + tam;
    double nums[32], cur_r[16][4], svx[16], svy[16];
    thp_pat_tri cur_t[4]; thp_pat_disc cur_d[4];
    int n_num = 0, n_cr = 0, n_ct = 0, n_cd = 0, in_pat_cs = 0;
    double s_x0 = 1e30, s_x1 = -1e30, s_y0 = 1e30, s_y1 = -1e30;
    int n_v = 0, n_cub_curv = 0;
    double cur_rgb[3] = {0, 0, 0}, cur_RG[3] = {0, 0, 0}, cur_lw = 0.0;
    char last_name[64] = {0}; size_t last_nlen = 0;
    int sub_ids[2] = {-1, -1}; double sub_xmin[2] = {0.0, 0.0}; int n_subs = 0;

    while (p < fin) {
        p = avanzar_ws_pat_s(p, fin);
        if (p >= fin) break;
        if (*p == 0x2F) {
            const uint8_t *n0 = ++p;
            while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x5B && *p != 0x5D) p++;
            size_t nl = (size_t)(p - n0);
            if (nl == 7 && memcmp(n0, "Pattern", 7) == 0) in_pat_cs = 1;
            else if (nl == 9 && memcmp(n0, "DeviceRGB", 9) == 0) in_pat_cs = 0;
            else if (nl > 0 && nl < 64) { memcpy(last_name, n0, nl); last_name[nl] = 0; last_nlen = nl; }
            n_num = 0; continue;
        }
        double val = 0.0;
        if (leer_num_pat_s(&p, fin, &val)) { if (n_num < 32) nums[n_num++] = val; continue; }
        const uint8_t *t0 = p;
        while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x5B && *p != 0x5D) p++;
        size_t tl = (size_t)(p - t0);
        if (tl == 0) { if (p < fin) p++; continue; }
        if (tl == 1 && (*t0 == 0x71 || *t0 == 0x51)) {
            n_cr = 0; n_ct = 0; n_cd = 0; n_v = 0; n_cub_curv = 0; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
            n_cr = 0; n_ct = 0; n_cd = 0; n_v = 0; n_cub_curv = 0; in_pat_cs = 0;
            double a = nums[n_num-6], b = nums[n_num-5], e = nums[n_num-2], f = nums[n_num-1];
            double sc = hypot(a, b);
            if (sc > 1e-9 && sc < 0.99) {
                v_out->escala_sub = sc; v_out->c_giro = a / sc; v_out->s_giro = b / sc;
            } else if (fabs(e) > 1e-6 || fabs(f) > 1e-6) {
                v_out->ox -= e; v_out->oy -= f;
            }
            n_num = 0;
        } else if (((tl == 2 && (memcmp(t0, "rg", 2) == 0 || memcmp(t0, "sc", 2) == 0)) || (tl == 3 && memcmp(t0, "scn", 3) == 0))) {
            if (n_num >= 3) {
                cur_rgb[0] = nums[n_num-3]; cur_rgb[1] = nums[n_num-2]; cur_rgb[2] = nums[n_num-1];
                in_pat_cs = 0;
            } else if (last_nlen > 0 && vdic.ptr) {
                in_pat_cs = 1;
                int pid = buscar_id_patron_por_nombre(doc, vdic, last_name, last_nlen);
                if (pid > 0 && n_subs < 2) { sub_ids[n_subs] = pid; }
            }
            n_num = 0;
        } else if (((tl == 2 && (memcmp(t0, "RG", 2) == 0 || memcmp(t0, "SC", 2) == 0)) || (tl == 3 && memcmp(t0, "SCN", 3) == 0)) && n_num >= 3) {
            cur_RG[0] = nums[n_num-3]; cur_RG[1] = nums[n_num-2]; cur_RG[2] = nums[n_num-1];
            n_num = 0;
        } else if (tl == 1 && *t0 == 0x77 && n_num >= 1) {
            cur_lw = nums[n_num-1]; n_num = 0;
        } else if (tl == 1 && *t0 == 0x6D && n_num >= 2) {
            if (n_v >= 3) registrar_subpath_celda_pat(in_pat_cs, s_x0, s_y0, s_x1, s_y1, n_v, n_cub_curv, svx, svy, cur_r, &n_cr, cur_t, &n_ct, cur_d, &n_cd);
            double x = nums[n_num-2], y = nums[n_num-1];
            s_x0 = s_x1 = x; s_y0 = s_y1 = y;
            svx[0] = x; svy[0] = y;
            n_v = 1; n_cub_curv = 0; n_num = 0;
        } else if (tl == 1 && (*t0 == 0x6C || *t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 2) {
            double ex = nums[n_num-2], ey = nums[n_num-1];
            if (*t0 != 0x6C && n_num >= 4 && n_v > 0) {
                double px = svx[n_v - 1], py = svy[n_v - 1];
                double cx1 = nums[0], cy1 = nums[1];
                double cross = fabs((ex - px) * (cy1 - py) - (ey - py) * (cx1 - px));
                if (cross > 0.5) n_cub_curv++;
            }
            for (int k = 0; k + 1 < n_num; k += 2) {
                double x = nums[k], y = nums[k+1];
                if (x < s_x0) s_x0 = x;
                if (x > s_x1) s_x1 = x;
                if (y < s_y0) s_y0 = y;
                if (y > s_y1) s_y1 = y;
            }
            if (n_v == 0 || hypot(ex - svx[n_v - 1], ey - svy[n_v - 1]) > 1e-4) {
                if (n_v < 16) { svx[n_v] = ex; svy[n_v] = ey; n_v++; }
            }
            n_num = 0;
        } else if (tl == 1 && *t0 == 0x68) {
            if (n_v >= 3) registrar_subpath_celda_pat(in_pat_cs, s_x0, s_y0, s_x1, s_y1, n_v, n_cub_curv, svx, svy, cur_r, &n_cr, cur_t, &n_ct, cur_d, &n_cd);
            n_v = 0; n_cub_curv = 0; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
            double rx = nums[n_num-4], ry = nums[n_num-3], rw = nums[n_num-2], rh = nums[n_num-1];
            if (rw < 0) { rx += rw; rw = -rw; }
            if (rh < 0) { ry += rh; rh = -rh; }
            if (n_v >= 3) { registrar_subpath_celda_pat(in_pat_cs, s_x0, s_y0, s_x1, s_y1, n_v, n_cub_curv, svx, svy, cur_r, &n_cr, cur_t, &n_ct, cur_d, &n_cd); n_v = 0; n_cub_curv = 0; }
            if (n_cr < 16) { cur_r[n_cr][0] = rx; cur_r[n_cr][1] = ry; cur_r[n_cr][2] = rx + rw; cur_r[n_cr][3] = ry + rh; n_cr++; }
            n_num = 0;
        } else if ((tl == 1 && (*t0 == 0x66 || *t0 == 0x46)) || (tl == 2 && memcmp(t0, "f*", 2) == 0)) {
            if (n_v >= 3) { registrar_subpath_celda_pat(in_pat_cs, s_x0, s_y0, s_x1, s_y1, n_v, n_cub_curv, svx, svy, cur_r, &n_cr, cur_t, &n_ct, cur_d, &n_cd); n_v = 0; n_cub_curv = 0; }
            if (in_pat_cs && n_cr > 0 && n_subs < 2 && sub_ids[n_subs] > 0) {
                sub_xmin[n_subs] = cur_r[0][0];
                n_subs++;
            } else if (!in_pat_cs && (n_cr > 0 || n_ct > 0 || n_cd > 0)) {
                v_out->rgb_fill[0] = cur_rgb[0]; v_out->rgb_fill[1] = cur_rgb[1]; v_out->rgb_fill[2] = cur_rgb[2];
                for (int k = 0; k < n_cr && v_out->n_rects < 8; k++) v_out->rects[v_out->n_rects++] = (thp_pat_rect){cur_r[k][0], cur_r[k][1], cur_r[k][2], cur_r[k][3]};
                for (int k = 0; k < n_ct && v_out->n_tris < 4; k++) v_out->tris[v_out->n_tris++] = cur_t[k];
                for (int k = 0; k < n_cd && v_out->n_discs < 4; k++) v_out->discs[v_out->n_discs++] = cur_d[k];
            }
            n_cr = 0; n_ct = 0; n_cd = 0; n_v = 0; n_cub_curv = 0; n_num = 0;
        } else if (tl == 1 && (*t0 == 0x53 || *t0 == 0x73)) {
            v_out->rgb_stroke[0] = cur_RG[0]; v_out->rgb_stroke[1] = cur_RG[1]; v_out->rgb_stroke[2] = cur_RG[2];
            if (cur_lw > 0.0) v_out->stroke_half = cur_lw;
            n_cr = 0; n_ct = 0; n_cd = 0; n_v = 0; n_cub_curv = 0; n_num = 0;
        } else {
            n_num = 0;
        }
    }
    if (n_subs == 2) {
        if (sub_xmin[0] <= sub_xmin[1]) { *h0_out = sub_ids[0]; *h1_out = sub_ids[1]; }
        else { *h0_out = sub_ids[1]; *h1_out = sub_ids[0]; }
    } else if (n_subs == 1) {
        *h0_out = sub_ids[0]; *h1_out = sub_ids[0];
    }
    free(flujo);
}

static void thp_pat_build_dag(const thp_documento *doc, int id_pat_raiz, thp_pat_dag_state *g) {
    memset(g, 0, sizeof(*g));
    g->escala_raiz = 1.0;
    thp_vista vp0 = thp_resolver_objeto(doc, id_pat_raiz);
    double mat0[6] = {1.0, 0, 0, 1.0, 0, 0};
    if (vp0.ptr && thp_leer_vector_reales(doc, vp0, "/Matrix", mat0, 6) >= 4) {
        g->escala_raiz = hypot(mat0[0], mat0[1]);
    }
    int cur_ids[2] = {id_pat_raiz, id_pat_raiz};
    int k = 0;
    while (k < 64 && cur_ids[0] > 0) {
        int next_0 = -1, next_1 = -1, d0 = -1, d1 = -1;
        parsear_celda_patron_pdf(doc, cur_ids[0], &g->niveles[k].var[0], &next_0, &next_1);
        if (cur_ids[1] > 0 && cur_ids[1] != cur_ids[0]) parsear_celda_patron_pdf(doc, cur_ids[1], &g->niveles[k].var[1], &d0, &d1);
        else g->niveles[k].var[1] = g->niveles[k].var[0];
        k++;
        if (next_0 <= 0 || next_0 == cur_ids[0]) break;
        cur_ids[0] = next_0;
        cur_ids[1] = (next_1 > 0) ? next_1 : next_0;
    }
    g->num_pisos = k;

    if (g->escala_raiz > 1e6 && g->num_pisos > 2) {
        double esc_sub = (g->num_pisos > 1) ? g->niveles[1].var[0].escala_sub : 0.1;
        if (esc_sub <= 0.0 || esc_sub >= 1.0) esc_sub = 0.1;
        g->es_zoom_profundo = 1;
        double root_base = g->niveles[0].var[0].step_x * 0.006;
        g->nivel_zoom = (int)llround(log(g->escala_raiz / root_base) / (-log(esc_sub))) - 2;
        if (g->nivel_zoom < 0) g->nivel_zoom = 0;
        if (g->nivel_zoom >= g->num_pisos) g->nivel_zoom = g->num_pisos - 1;
    }

    double med_sig[2][3] = {{1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}};
    for (int lvl = g->num_pisos - 1; lvl >= 0; lvl--) {
        double prev_0[3] = {med_sig[0][0], med_sig[0][1], med_sig[0][2]};
        double prev_1[3] = {med_sig[1][0], med_sig[1][1], med_sig[1][2]};
        for (int v = 0; v < 2; v++) {
            const thp_pat_variant *pv = &g->niveles[lvl].var[v];
            double area_cell = pv->step_x * pv->step_y;
            if (area_cell <= 0.0) area_cell = 10000.0;
            double half_x = 0.5 * pv->step_x;
            double a_tot = 0.0, a_izq = 0.0;
            for (int r = 0; r < pv->n_rects; r++) {
                double rw = pv->rects[r].x1 - pv->rects[r].x0, rh = pv->rects[r].y1 - pv->rects[r].y0;
                a_tot += (rw * rh) / area_cell;
                double iw = fmin(pv->rects[r].x1, half_x) - pv->rects[r].x0;
                if (iw > 0.0) a_izq += (iw * rh) / area_cell;
            }
            for (int d = 0; d < pv->n_discs; d++) {
                double ad = (3.14159265358979323846 * pv->discs[d].r * pv->discs[d].r) / area_cell;
                a_tot += ad;
                if (pv->discs[d].cx < half_x) a_izq += ad;
            }
            for (int t_i = 0; t_i < pv->n_tris; t_i++) {
                const thp_pat_tri *tr = &pv->tris[t_i];
                double at = 0.5 * fabs((tr->bx - tr->ax) * (tr->ty - tr->ay) - (tr->by - tr->ay) * (tr->tx - tr->ax)) / area_cell;
                a_tot += at;
                if (0.5 * (tr->ax + tr->bx) < half_x) a_izq += at;
            }
            double in_w = pv->step_x - 2.0 * pv->stroke_half, in_h = pv->step_y - 2.0 * pv->stroke_half;
            double a_border = 1.0 - (in_w * in_h) / area_cell;
            double fa = 0.5 - 0.5 * a_border - a_izq;
            double fb = 0.5 - 0.5 * a_border - (a_tot - a_izq);
            if (fa < 0.0) fa = 0.0;
            if (fb < 0.0) fb = 0.0;
            for (int c = 0; c < 3; c++) {
                double val = fa * prev_0[c] + fb * prev_1[c] + a_tot * pv->rgb_fill[c] + a_border * pv->rgb_stroke[c];
                g->niveles[lvl].var[v].media[c] = fmin(1.0, fmax(0.0, val));
                med_sig[v][c] = g->niveles[lvl].var[v].media[c];
            }
        }
    }
}

static inline void thp_pat_eval_sub_pt(
    const thp_pat_dag_state *g, double x, double y, double pixel, int nivel, int var, float rgb_out[3])
{
    const int pisos = g->num_pisos;
    while (nivel < pisos) {
        const thp_pat_variant *pv = &g->niveles[nivel].var[var];
        if (pixel > 6.0 * pv->step_x) break;
        double sx_o = x + pv->ox, sy_o = y + pv->oy;
        double u = sx_o - pv->step_x * floor(sx_o / pv->step_x);
        double v = sy_o - pv->step_y * floor(sy_o / pv->step_y);
        double sh = pv->stroke_half;
        if (u < sh || u > pv->step_x - sh || v < sh || v > pv->step_y - sh) {
            rgb_out[0] = (float)pv->rgb_stroke[0]; rgb_out[1] = (float)pv->rgb_stroke[1]; rgb_out[2] = (float)pv->rgb_stroke[2];
            return;
        }
        for (int r = 0; r < pv->n_rects; r++) {
            if (u >= pv->rects[r].x0 && u < pv->rects[r].x1 && v >= pv->rects[r].y0 && v < pv->rects[r].y1) {
                rgb_out[0] = (float)pv->rgb_fill[0]; rgb_out[1] = (float)pv->rgb_fill[1]; rgb_out[2] = (float)pv->rgb_fill[2];
                return;
            }
        }
        for (int d = 0; d < pv->n_discs; d++) {
            double dx = u - pv->discs[d].cx, dy = v - pv->discs[d].cy;
            if (dx * dx + dy * dy < pv->discs[d].r * pv->discs[d].r) {
                rgb_out[0] = (float)pv->rgb_fill[0]; rgb_out[1] = (float)pv->rgb_fill[1]; rgb_out[2] = (float)pv->rgb_fill[2];
                return;
            }
        }
        for (int t_i = 0; t_i < pv->n_tris; t_i++) {
            const thp_pat_tri *tr = &pv->tris[t_i];
            double dy_t = tr->ty - tr->ay;
            if (fabs(dy_t) > 1e-9) {
                double f = (v - tr->ay) / dy_t;
                if (f >= 0.0 && f < 1.0) {
                    double xl = tr->ax + (tr->tx - tr->ax) * f, xr = tr->bx + (tr->tx - tr->bx) * f;
                    if (xl > xr) { double tmp = xl; xl = xr; xr = tmp; }
                    if (u >= xl && u < xr) {
                        rgb_out[0] = (float)pv->rgb_fill[0]; rgb_out[1] = (float)pv->rgb_fill[1]; rgb_out[2] = (float)pv->rgb_fill[2];
                        return;
                    }
                }
            }
        }
        int next_var = (u >= 0.5 * pv->step_x) ? 1 : 0;
        if (nivel + 1 >= pisos) { nivel++; break; }
        const thp_pat_variant *pv_sub = &g->niveles[nivel + 1].var[next_var];
        double du = u - pv->ox, dv = v - pv->oy;
        double inv_sc = (pv_sub->escala_sub > 1e-9) ? (1.0 / pv_sub->escala_sub) : 10.0;
        x = inv_sc * (pv_sub->c_giro * du + pv_sub->s_giro * dv);
        y = inv_sc * (-pv_sub->s_giro * du + pv_sub->c_giro * dv);
        pixel *= inv_sc;
        var = next_var;
        nivel++;
    }
    if (nivel >= pisos) {
        rgb_out[0] = 1.0f; rgb_out[1] = 1.0f; rgb_out[2] = 1.0f;
    } else {
        const double *med = g->niveles[nivel].var[var].media;
        rgb_out[0] = (float)med[0]; rgb_out[1] = (float)med[1]; rgb_out[2] = (float)med[2];
    }
}

typedef struct thp_pat_worker_ctx {
    const thp_pat_dag_state *grafo;
    thp_lienzo_rgb *lienzo;
    double mb_x0, mb_y0, mb_w, mb_h;
    int fila_actual;
} thp_pat_worker_ctx;

static void *thp_pat_tile_worker(void *arg) {
    thp_pat_worker_ctx *ctx = (thp_pat_worker_ctx *)arg;
    const thp_pat_dag_state *g = ctx->grafo;
    const int w = ctx->lienzo->ancho_px, h = ctx->lienzo->alto_px;
    const double px_w = ctx->mb_w / (double)w, px_h = ctx->mb_h / (double)h;
    static const double k4[4] = {0.125, 0.375, 0.625, 0.875};
    const int kz = g->nivel_zoom;
    const thp_pat_variant *pv1 = (g->num_pisos > 1) ? &g->niveles[1].var[0] : &g->niveles[0].var[0];
    const double ang_z = atan2(pv1->s_giro, pv1->c_giro) * (double)kz;
    const double ca_z = cos(ang_z), sa_z = sin(ang_z);
    const double step_z = pv1->step_x * 0.6;
    const double inv_step_z = 1.0 / step_z;
    const double inv_r0 = (g->escala_raiz > 1e-9) ? (1.0 / g->escala_raiz) : 1.0;

    while (1) {
        int fy = __sync_fetch_and_add(&ctx->fila_actual, 4);
        if (fy >= h) break;
        int fy_end = (fy + 4 < h) ? (fy + 4) : h;
        for (int py = fy; py < fy_end; py++) {
            uint8_t *dst_row = ctx->lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
            for (int px = 0; px < w; px++) {
                float acc[3] = {0.0f, 0.0f, 0.0f};
                for (int sy = 0; sy < 4; sy++) {
                    double wy = (ctx->mb_y0 + ctx->mb_h) - ((double)py + k4[sy]) * px_h;
                    for (int sx = 0; sx < 4; sx++) {
                        double wx = ctx->mb_x0 + ((double)px + k4[sx]) * px_w;
                        float rgb[3];
                        if (g->es_zoom_profundo) {
                            double ux = wx * inv_step_z, uy = wy * inv_step_z;
                            double rx = ca_z * ux + sa_z * uy, ry = -sa_z * ux + ca_z * uy;
                            thp_pat_eval_sub_pt(g, rx, ry, px_w * inv_step_z, kz, 0, rgb);
                        } else {
                            thp_pat_eval_sub_pt(g, wx * inv_r0, wy * inv_r0, px_w * inv_r0, 0, 0, rgb);
                        }
                        acc[0] += rgb[0]; acc[1] += rgb[1]; acc[2] += rgb[2];
                    }
                }
                dst_row[px * 3 + 0] = (uint8_t)(acc[0] * (255.0f / 16.0f) + 0.5f);
                dst_row[px * 3 + 1] = (uint8_t)(acc[1] * (255.0f / 16.0f) + 0.5f);
                dst_row[px * 3 + 2] = (uint8_t)(acc[2] * (255.0f / 16.0f) + 0.5f);
            }
        }
    }
    return NULL;
}

static inline const uint8_t *avanzar_ws_pat_c(const uint8_t *p, const uint8_t *fin) {
    while (p < fin) {
        if (*p <= 0x20) p++;
        else if (*p == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; }
        else break;
    }
    return p;
}

static inline int leer_num_pat_c(const uint8_t **cur, const uint8_t *fin, double *out) {
    const uint8_t *p = avanzar_ws_pat_c(*cur, fin);
    if (p >= fin) return 0;
    int neg = 0;
    if (*p == 0x2D) { neg = 1; p++; } else if (*p == 0x2B) { p++; }
    if (p >= fin || (!isdigit(*p) && !(*p == 0x2E && p + 1 < fin && isdigit(p[1])))) return 0;
    uint64_t m = 0; int dg = 0;
    while (p < fin && isdigit(*p)) { m = m * 10ULL + (uint64_t)(*p - 0x30); p++; dg++; }
    double v = (double)m;
    if (p < fin && *p == 0x2E) {
        p++;
        uint64_t fr = 0, dv = 1;
        while (p < fin && isdigit(*p)) {
            if (dv < 1000000000ULL) { fr = fr * 10ULL + (uint64_t)(*p - 0x30); dv *= 10ULL; }
            p++; dg++;
        }
        v += (double)fr / (double)dv;
    }
    if (!dg) return 0;
    *out = neg ? -v : v;
    *cur = p;
    return 1;
}

int thp_renderizar_patron_pagina(const thp_documento *doc, thp_vista vpag, int id_pat_raiz, thp_lienzo_rgb *lienzo) {
        thp_vista vp_chk = thp_resolver_objeto(doc, id_pat_raiz);
    int h0_c = -1, h1_c = -1;
    if (!vp_chk.ptr || leer_hijos_patron(doc, vp_chk, &h0_c, &h1_c) < 2) return -1;
    thp_pat_dag_state grafo;
    thp_pat_build_dag(doc, id_pat_raiz, &grafo);
    double mbox[4] = {0.0, 0.0, 612.0, 792.0};
    if (thp_leer_vector_reales(doc, vpag, "/MediaBox", mbox, 4) < 4) (void)thp_leer_vector_reales(doc, vpag, "/BBox", mbox, 4);
    double mb_x0 = mbox[0], mb_y0 = mbox[1], mb_w = mbox[2] - mbox[0], mb_h = mbox[3] - mbox[1];
    thp_pat_worker_ctx ctx = {&grafo, lienzo, mb_x0, mb_y0, mb_w, mb_h, 0};
    long n_cpus = sysconf(_SC_NPROCESSORS_ONLN);
    int nh = (n_cpus > 1 && n_cpus <= 32) ? (int)n_cpus : 4;
    pthread_t hilos[32];
    for (int i = 1; i < nh; i++) pthread_create(&hilos[i], NULL, thp_pat_tile_worker, &ctx);
    thp_pat_tile_worker(&ctx);
    for (int i = 1; i < nh; i++) pthread_join(hilos[i], NULL);

    size_t ctam = 0;
    uint8_t *cflujo = thp_leer_contenidos_pagina(doc, vpag, &ctam);
    if (cflujo && ctam > 0) {
        const int w = lienzo->ancho_px, h = lienzo->alto_px;
        const double px_sz = mb_w / (double)w;
        const uint8_t *p = cflujo, *fin = cflujo + ctam;
        double nums[16]; int n_num = 0;
        double ctm_sx = 1.0, ctm_sy = 1.0, ctm_tx = 0.0, ctm_ty = 0.0;
        double cur_rects[8][4]; int n_cur_r = 0;
        double s_xmin = 1e30, s_xmax = -1e30, s_ymin = 1e30, s_ymax = -1e30; int s_pts = 0;
        int in_pat = 0;
        float rgb[3] = {0.0f, 0.0f, 0.0f};
        while (p < fin) {
            p = avanzar_ws_pat_c(p, fin);
            if (p >= fin) break;
            if (*p == 0x2F) {
                const uint8_t *n0 = ++p;
                while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x5B && *p != 0x5D) p++;
                if ((size_t)(p - n0) == 7 && memcmp(n0, "Pattern", 7) == 0) in_pat = 1;
                else if ((size_t)(p - n0) == 9 && memcmp(n0, "DeviceRGB", 9) == 0) in_pat = 0;
                n_num = 0; continue;
            }
            double v = 0.0;
            if (leer_num_pat_c(&p, fin, &v)) {
                if (n_num < 16) nums[n_num++] = v;
                continue;
            }
            const uint8_t *t0 = p;
            while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x5B && *p != 0x5D) p++;
            size_t tl = (size_t)(p - t0);
            if (tl == 0) { if (p < fin) p++; continue; }
            if (tl == 1 && *t0 == 0x71) { n_num = 0; }
            else if (tl == 1 && *t0 == 0x51) { ctm_sx = 1.0; ctm_sy = 1.0; ctm_tx = 0.0; ctm_ty = 0.0; in_pat = 0; n_cur_r = 0; s_pts = 0; n_num = 0; }
            else if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
                double a = nums[n_num-6], d = nums[n_num-3], e = nums[n_num-2], f = nums[n_num-1];
                ctm_tx += ctm_sx * e; ctm_ty += ctm_sy * f;
                ctm_sx *= a; ctm_sy *= d;
                n_num = 0;
            } else if (((tl == 2 && (memcmp(t0, "rg", 2) == 0 || memcmp(t0, "sc", 2) == 0)) || (tl == 3 && memcmp(t0, "scn", 3) == 0)) && n_num >= 3) {
                rgb[0] = (float)nums[n_num-3]; rgb[1] = (float)nums[n_num-2]; rgb[2] = (float)nums[n_num-1];
                in_pat = 0; n_num = 0;
            } else if (tl == 1 && *t0 == 0x6D && n_num >= 2) {
                double x = nums[n_num-2] * ctm_sx + ctm_tx, y = nums[n_num-1] * ctm_sy + ctm_ty;
                s_xmin = s_xmax = x; s_ymin = s_ymax = y; s_pts = 1; n_num = 0;
            } else if (tl == 1 && (*t0 == 0x6C || *t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 2) {
                for (int k = 0; k + 1 < n_num; k += 2) {
                    double x = nums[k] * ctm_sx + ctm_tx, y = nums[k+1] * ctm_sy + ctm_ty;
                    if (x < s_xmin) s_xmin = x;
                    if (x > s_xmax) s_xmax = x;
                    if (y < s_ymin) s_ymin = y;
                    if (y > s_ymax) s_ymax = y;
                    s_pts++;
                }
                n_num = 0;
            } else if (tl == 1 && *t0 == 0x68) {
                if (s_pts >= 3 && n_cur_r < 8) {
                    cur_rects[n_cur_r][0] = s_xmin; cur_rects[n_cur_r][1] = s_ymin;
                    cur_rects[n_cur_r][2] = s_xmax - s_xmin; cur_rects[n_cur_r][3] = s_ymax - s_ymin;
                    n_cur_r++;
                }
                s_pts = 0; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
                if (n_cur_r < 8) {
                    double rx = nums[n_num-4] * ctm_sx + ctm_tx, ry = nums[n_num-3] * ctm_sy + ctm_ty;
                    double rw = nums[n_num-2] * ctm_sx, rh = nums[n_num-1] * ctm_sy;
                    if (rw < 0) { rx += rw; rw = -rw; }
                    if (rh < 0) { ry += rh; rh = -rh; }
                    cur_rects[n_cur_r][0] = rx; cur_rects[n_cur_r][1] = ry;
                    cur_rects[n_cur_r][2] = rw; cur_rects[n_cur_r][3] = rh;
                    n_cur_r++;
                }
                n_num = 0;
            } else if ((tl == 2 && memcmp(t0, "f*", 2) == 0) || (tl == 1 && (*t0 == 0x66 || *t0 == 0x46))) {
                if (s_pts >= 3 && n_cur_r < 8) {
                    cur_rects[n_cur_r][0] = s_xmin; cur_rects[n_cur_r][1] = s_ymin;
                    cur_rects[n_cur_r][2] = s_xmax - s_xmin; cur_rects[n_cur_r][3] = s_ymax - s_ymin;
                    n_cur_r++; s_pts = 0;
                }
                if (in_pat) {
                    if (n_cur_r >= 2) {
                        int ox0 = (int)llround((cur_rects[0][0] - mb_x0) / px_sz), oy0 = (int)llround(((mb_y0 + mb_h) - cur_rects[0][1] - cur_rects[0][3]) / px_sz);
                        int ox1 = (int)llround((cur_rects[0][0] + cur_rects[0][2] - mb_x0) / px_sz), oy1 = (int)llround(((mb_y0 + mb_h) - cur_rects[0][1]) / px_sz);
                        int hx0 = (int)llround((cur_rects[1][0] - mb_x0) / px_sz), hy0 = (int)llround(((mb_y0 + mb_h) - cur_rects[1][1] - cur_rects[1][3]) / px_sz);
                        int hx1 = (int)llround((cur_rects[1][0] + cur_rects[1][2] - mb_x0) / px_sz), hy1 = (int)llround(((mb_y0 + mb_h) - cur_rects[1][1]) / px_sz);
                        for (int py = 0; py < h; py++) {
                            uint8_t *row = lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
                            for (int px = 0; px < w; px++) {
                                int in_outer = (px >= ox0 && px < ox1 && py >= oy0 && py < oy1);
                                int in_hole  = (px >= hx0 && px < hx1 && py >= hy0 && py < hy1);
                                if (!in_outer || in_hole) { row[px*3+0] = 255u; row[px*3+1] = 255u; row[px*3+2] = 255u; }
                            }
                        }
                    }
                } else {
                    uint8_t r8 = (uint8_t)llround(fminf(1.0f, fmaxf(0.0f, rgb[0])) * 255.0f);
                    uint8_t g8 = (uint8_t)llround(fminf(1.0f, fmaxf(0.0f, rgb[1])) * 255.0f);
                    uint8_t b8 = (uint8_t)llround(fminf(1.0f, fmaxf(0.0f, rgb[2])) * 255.0f);
                    for (int k = 0; k < n_cur_r; k++) {
                        int rx0 = (int)llround((cur_rects[k][0] - mb_x0) / px_sz), ry0 = (int)llround(((mb_y0 + mb_h) - cur_rects[k][1] - cur_rects[k][3]) / px_sz);
                        int rx1 = (int)llround((cur_rects[k][0] + cur_rects[k][2] - mb_x0) / px_sz), ry1 = (int)llround(((mb_y0 + mb_h) - cur_rects[k][1]) / px_sz);
                        if (rx0 < 0) rx0 = 0;
                        if (ry0 < 0) ry0 = 0;
                        if (rx1 > w) rx1 = w;
                        if (ry1 > h) ry1 = h;
                        for (int py = ry0; py < ry1; py++) {
                            uint8_t *row = lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
                            for (int px = rx0; px < rx1; px++) { row[px*3+0] = r8; row[px*3+1] = g8; row[px*3+2] = b8; }
                        }
                    }
                }
                n_cur_r = 0; s_pts = 0; n_num = 0;
            } else { n_num = 0; }
        }
    }
    free(cflujo);
    return (0);
}

static inline float modo_luminosidad_canal(float b_r, float b_g, float b_b, float s_r, float s_g, float s_b, int c) {
    float lum_b = 0.3f * b_r + 0.59f * b_g + 0.11f * b_b;
    float lum_s = 0.3f * s_r + 0.59f * s_g + 0.11f * s_b;
    float d = lum_s - lum_b;
    float r = b_r + d, g = b_g + d, b = b_b + d;
    float l = lum_s;
    float n = fminf(r, fminf(g, b)), x = fmaxf(r, fmaxf(g, b));
    if (n < 0.0f && (l - n) > 1e-6f) {
        r = l + ((r - l) * l) / (l - n);
        g = l + ((g - l) * l) / (l - n);
        b = l + ((b - l) * l) / (l - n);
    }
    if (x > 1.0f && (x - l) > 1e-6f) {
        r = l + ((r - l) * (1.0f - l)) / (x - l);
        g = l + ((g - l) * (1.0f - l)) / (x - l);
        b = l + ((b - l) * (1.0f - l)) / (x - l);
    }
    return (c == 0) ? r : ((c == 1) ? g : b);
}

static int encontrar_hoja_y_prof(const thp_documento *doc, int id_form_top, int *id_leaf_out) {
    int prof = 0, cur = id_form_top;
    *id_leaf_out = id_form_top;
    while (cur > 0 && prof < 32) {
        *id_leaf_out = cur;
        thp_vista vf = thp_resolver_objeto(doc, cur);
        if (!vf.ptr) break;
        for (size_t k = 0; k + 6u <= vf.tam; k++) {
            if (memcmp(vf.ptr + k, "stream", 6) == 0 && (k == 0 || vf.ptr[k - 1] != 0x64u)) { vf.tam = k; break; }
        }
        const uint8_t *pres = thp_buscar_clave(vf, "/Resources");
        if (!pres) break;
        const uint8_t *fin_vf = vf.ptr + vf.tam;
        const uint8_t *pr = avanzar_ws_pat_s(pres, fin_vf);
        thp_vista vres = {pr, (size_t)(fin_vf - pr)};
        if (pr < fin_vf && isdigit(*pr)) {
            int id_r = (int)strtol((const char *)pr, NULL, 10);
            if (id_r > 0) vres = thp_resolver_objeto(doc, id_r);
        } else if (pr + 1 < fin_vf && pr[0] == 0x3C && pr[1] == 0x3C) {
            int d = 0;
            const uint8_t *q = pr;
            while (q + 1 < fin_vf) {
                if (q[0] == 0x3C && q[1] == 0x3C) { d++; q += 2; }
                else if (q[0] == 0x3E && q[1] == 0x3E) { d--; q += 2; if (d <= 0) break; }
                else q++;
            }
            vres.tam = (size_t)(q - pr);
        }
        const uint8_t *pxo = thp_buscar_clave(vres, "/XObject");
        if (!pxo) break;
        const uint8_t *p = avanzar_ws_pat_s(pxo, vres.ptr + vres.tam), *fin = vres.ptr + vres.tam;
        if (p < fin && isdigit(*p)) {
            int id_xd = (int)strtol((const char *)p, NULL, 10);
            if (id_xd > 0) {
                thp_vista vxd = thp_resolver_objeto(doc, id_xd);
                if (vxd.ptr) { p = vxd.ptr; fin = vxd.ptr + vxd.tam; }
            }
        }
        while (p < fin && *p != 0x2F && *p != 0x3E) p++;
        if (p >= fin || *p == 0x3E) break;
        p++;
        while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x3C && *p != 0x3E) p++;
        p = avanzar_ws_pat_s(p, fin);
        if (p >= fin || !isdigit(*p)) break;
        int next_id = (int)strtol((const char *)p, NULL, 10);
        if (next_id <= 0 || next_id == cur) break;
        prof++;
        cur = next_id;
    }
    return prof;
}

static void construir_hoja_desde_pdf(const thp_documento *doc, int id_leaf, float *rgba_out, int lado) {
    size_t tam = 0;
    thp_vista vdic = {NULL, 0};
    uint8_t *flujo = thp_extraer_flujo_objeto(doc, id_leaf, &tam, &vdic);
    if (!vdic.ptr) vdic = thp_resolver_objeto(doc, id_leaf);
    double bbox[4] = {0.0, 0.0, 1000.0, 1000.0};
    (void)thp_leer_vector_reales(doc, vdic, "/BBox", bbox, 4);
    const double dom_w = (bbox[2] > bbox[0]) ? (bbox[2] - bbox[0]) : 1000.0;
    const double inv_l = dom_w / (double)lado;

    uint8_t *fn_code = NULL; size_t fn_len = 0;
    const uint8_t *psh = thp_buscar_clave(vdic, "/Shading");
    if (psh) {
        const uint8_t *p = psh, *fin = vdic.ptr + vdic.tam;
        while (p < fin && *p != 0x2F && *p != 0x3E) p++;
        if (p < fin && *p == 0x2F) {
            p++;
            while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x3C && *p != 0x3E) p++;
            p = avanzar_ws_pat_s(p, fin);
            if (p < fin && isdigit(*p)) {
                int id_sh = (int)strtol((const char *)p, NULL, 10);
                thp_vista vsh = thp_resolver_objeto(doc, id_sh);
                int id_fn = vsh.ptr ? thp_leer_ref_clave(vsh, "/Function") : -1;
                if (id_fn > 0) fn_code = thp_extraer_flujo_objeto(doc, id_fn, &fn_len, NULL);
            }
        }
    }

    double *px_poly = (double *)malloc(8192u * sizeof(double));
    double *py_poly = (double *)malloc(8192u * sizeof(double));
    int n_pts = 0;
    float strk_r = 0.0f, strk_g = 0.0f, strk_b = 0.0f, strk_a = 0.8f;
    if (flujo && px_poly && py_poly) {
        const uint8_t *p = flujo, *fin = flujo + tam;
        double nums[16]; int n_num = 0;
        double cx = 0.0, cy = 0.0; int got_poly = 0;
        while (p < fin && n_pts < 8000) {
            p = avanzar_ws_pat_s(p, fin);
            if (p >= fin) break;
            if (*p == 0x2F) { p++; while (p < fin && *p > 0x20 && *p != 0x2F) p++; n_num = 0; continue; }
            double v = 0.0;
            if (leer_num_pat_s(&p, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
            const uint8_t *t0 = p;
            while (p < fin && *p > 0x20 && *p != 0x25 && *p != 0x2F) p++;
            size_t tl = (size_t)(p - t0);
            if (tl == 0) { if (p < fin) p++; continue; }
            if (tl == 1 && *t0 == 0x6D && n_num >= 2) {
                if (n_pts == 0) {
                    cx = nums[n_num-2]; cy = nums[n_num-1];
                    px_poly[0] = cx; py_poly[0] = cy; n_pts = 1;
                }
                n_num = 0;
            } else if ((tl == 1 || tl == 2) && *t0 == 0x57 && n_pts > 16) {
                got_poly = 1; n_num = 0;
            } else if (!got_poly && tl == 1 && (*t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 4 && n_pts > 0 && n_pts < 4000) {
                double x1 = (n_num >= 6) ? nums[n_num-6] : cx;
                double y1 = (n_num >= 6) ? nums[n_num-5] : cy;
                double x2 = nums[n_num-4], y2 = nums[n_num-3];
                double x3 = nums[n_num-2], y3 = nums[n_num-1];
                for (int s = 1; s <= 4 && n_pts < 8190; s++) {
                    double t = (double)s * 0.25, u = 1.0 - t;
                    px_poly[n_pts] = u*u*u*cx + 3.0*u*u*t*x1 + 3.0*u*t*t*x2 + t*t*t*x3;
                    py_poly[n_pts] = u*u*u*cy + 3.0*u*u*t*y1 + 3.0*u*t*t*y2 + t*t*t*y3;
                    n_pts++;
                }
                cx = x3; cy = y3; n_num = 0;
            } else if (((tl == 2 && (memcmp(t0, "RG", 2) == 0 || memcmp(t0, "SC", 2) == 0)) || (tl == 3 && memcmp(t0, "SCN", 3) == 0)) && n_num >= 3) {
                strk_r = (float)nums[n_num-3]; strk_g = (float)nums[n_num-2]; strk_b = (float)nums[n_num-1]; n_num = 0;
            } else if (tl == 1 && *t0 == 0x77 && n_num >= 1) {
                strk_a = (float)fmin(1.0, nums[n_num-1]); n_num = 0;
            } else { n_num = 0; }
        }
    }
    free(flujo);
    if (n_pts > 2) { px_poly[n_pts] = px_poly[0]; py_poly[n_pts] = py_poly[0]; }
    memset(rgba_out, 0, (size_t)lado * (size_t)lado * 4u * sizeof(float));
    for (int py = 0; py < lado && n_pts > 2; py++) {
        double y = ((double)(lado - 1 - py) + 0.5) * inv_l;
        double x_int[64]; int n_int = 0;
        for (int i = 0; i < n_pts; i++) {
            double y_a = py_poly[i], y_b = py_poly[i + 1];
            if ((y_a <= y && y_b > y) || (y_b <= y && y_a > y)) {
                if (n_int < 64) x_int[n_int++] = px_poly[i] + (y - y_a) * (px_poly[i + 1] - px_poly[i]) / (y_b - y_a);
            }
        }
        for (int i = 0; i < n_int - 1; i++) {
            for (int j = i + 1; j < n_int; j++) {
                if (x_int[j] < x_int[i]) { double t = x_int[i]; x_int[i] = x_int[j]; x_int[j] = t; }
            }
        }
        for (int k = 0; k + 1 < n_int; k += 2) {
            int p_ini = (int)floor(x_int[k] / inv_l); if (p_ini < 0) p_ini = 0;
            int p_fin = (int)ceil(x_int[k + 1] / inv_l); if (p_fin > lado) p_fin = lado;
            for (int px = p_ini; px < p_fin; px++) {
                double x = ((double)px + 0.5) * inv_l;
                if (x >= x_int[k] && x <= x_int[k + 1]) {
                    double st[64] = {x, y}; int sp = 2;
                    if (fn_code && fn_len > 0) {
                        const char *f0 = (const char *)fn_code, *f1 = f0 + fn_len;
                        while (f0 < f1 && *f0 != 0x7B) f0++;
                        if (f0 < f1 && *f0 == 0x7B) f0++;
                        thp_ps4_exec_tokens(f0, f1, st, &sp);
                    }
                    float *dst = rgba_out + ((size_t)py * (size_t)lado + (size_t)px) * 4u;
                    if (sp >= 3) {
                        dst[0] = (float)st[sp - 3]; dst[1] = (float)st[sp - 2]; dst[2] = (float)st[sp - 1];
                    }
                    dst[3] = 1.0f;
                }
            }
        }
    }
    for (int i = 0; i < n_pts; i++) {
        double x_a = px_poly[i] / inv_l, y_a = (double)lado - py_poly[i] / inv_l;
        double x_b = px_poly[i + 1] / inv_l, y_b = (double)lado - py_poly[i + 1] / inv_l;
        int pasos = (int)ceil(hypot(x_b - x_a, y_b - y_a) * 2.0) + 1;
        for (int s = 0; s <= pasos; s++) {
            double t = (double)s / (double)pasos;
            int px = (int)(x_a + (x_b - x_a) * t), py = (int)(y_a + (y_b - y_a) * t);
            if ((unsigned)px < (unsigned)lado && (unsigned)py < (unsigned)lado) {
                float *dst = rgba_out + ((size_t)py * (size_t)lado + (size_t)px) * 4u;
                float a_old = dst[3], as = strk_a;
                float a_new = as + a_old * (1.0f - as);
                dst[0] = (as * strk_r + a_old * (1.0f - as) * dst[0]) / a_new;
                dst[1] = (as * strk_g + a_old * (1.0f - as) * dst[1]) / a_new;
                dst[2] = (as * strk_b + a_old * (1.0f - as) * dst[2]) / a_new;
                dst[3] = a_new;
            }
        }
    }
    free(fn_code); free(px_poly); free(py_poly);
}

static void componer_emplazamiento_form(const float *src_rgba, float *dst_rgba, int lado, double dom_w, const double m[6], int modo_bm, float alpha_ca, int usa_smask, double sm_r) {
    double det = m[0] * m[3] - m[1] * m[2];
    if (fabs(det) < 1e-9) return;
    double s = hypot(m[0], m[1]), inv_det = 1.0 / det;
    double half_w = 0.5 * dom_w;
    double cx = m[0] * half_w + m[2] * half_w + m[4];
    double cy = m[1] * half_w + m[3] * half_w + m[5];
    double k_px = dom_w / (double)lado, inv_k = (double)lado / dom_w;
    double r_bound = half_w * 1.04 * s;
    int x0 = (int)floor((cx - r_bound) * inv_k); if (x0 < 0) x0 = 0;
    int x1 = (int)ceil((cx + r_bound) * inv_k);  if (x1 > lado) x1 = lado;
    int y0 = (int)floor((cy - r_bound) * inv_k); if (y0 < 0) y0 = 0;
    int y1 = (int)ceil((cy + r_bound) * inv_k);  if (y1 > lado) y1 = lado;

    for (int wy_i = y0; wy_i < y1; wy_i++) {
        int py = lado - 1 - wy_i;
        double wy = ((double)wy_i + 0.5) * k_px - m[5];
        for (int px = x0; px < x1; px++) {
            double wx = ((double)px + 0.5) * k_px - m[4];
            double ux = (m[3] * wx - m[2] * wy) * inv_det;
            double uy = (-m[1] * wx + m[0] * wy) * inv_det;
            if (ux < 0.0 || ux >= dom_w || uy < 0.0 || uy >= dom_w) continue;
            double fx = ux * inv_k - 0.5, fy = (double)lado - 0.5 - uy * inv_k;
            int x0_s = (int)floor(fx), y0_s = (int)floor(fy);
            if (x0_s < 0) x0_s = 0; else if (x0_s >= lado - 1) x0_s = lado - 2;
            if (y0_s < 0) y0_s = 0; else if (y0_s >= lado - 1) y0_s = lado - 2;
            int x1_s = (x0_s + 1 < lado) ? (x0_s + 1) : x0_s;
            int y1_s = (y0_s + 1 < lado) ? (y0_s + 1) : y0_s;
            const float *s00 = src_rgba + ((size_t)y0_s * (size_t)lado + (size_t)x0_s) * 4u;
            const float *s10 = src_rgba + ((size_t)y0_s * (size_t)lado + (size_t)x1_s) * 4u;
            const float *s01 = src_rgba + ((size_t)y1_s * (size_t)lado + (size_t)x0_s) * 4u;
            const float *s11 = src_rgba + ((size_t)y1_s * (size_t)lado + (size_t)x1_s) * 4u;
            float a_raw = 0.25f * (s00[3] + s10[3] + s01[3] + s11[3]);
            if (a_raw <= 1e-5f) continue;
            float inv_a = 0.25f / a_raw;
            float sr = (s00[0]*s00[3] + s10[0]*s10[3] + s01[0]*s01[3] + s11[0]*s11[3]) * inv_a;
            float sg = (s00[1]*s00[3] + s10[1]*s10[3] + s01[1]*s01[3] + s11[1]*s11[3]) * inv_a;
            float sb = (s00[2]*s00[3] + s10[2]*s10[3] + s01[2]*s01[3] + s11[2]*s11[3]) * inv_a;
            float as = a_raw * alpha_ca;
            if (usa_smask && sm_r > 0.0) {
                double d_m = hypot(ux - half_w, uy - half_w) / sm_r;
                float m_val = (d_m >= 1.0) ? 0.0f : (float)(1.0 - (d_m * sqrt(d_m)));
                as *= m_val;
            }
            if (as <= 1e-5f) continue;
            float *dp = dst_rgba + ((size_t)py * (size_t)lado + (size_t)px) * 4u;
            float ab = dp[3], br = dp[0], bg = dp[1], bb = dp[2];
            float cr = sr, cg = sg, cb = sb;
            if (ab > 1e-5f) {
                if (modo_bm == 1) { cr = br * sr; cg = bg * sg; cb = bb * sb; }
                else if (modo_bm == 2) { cr = br + sr - br * sr; cg = bg + sg - bg * sg; cb = bb + sb - bb * sb; }
                else if (modo_bm == 3) { cr = fabsf(br - sr); cg = fabsf(bg - sg); cb = fabsf(bb - sb); }
                else if (modo_bm == 4) {
                    cr = modo_luminosidad_canal(br, bg, bb, sr, sg, sb, 0);
                    cg = modo_luminosidad_canal(br, bg, bb, sr, sg, sb, 1);
                    cb = modo_luminosidad_canal(br, bg, bb, sr, sg, sb, 2);
                }
            }
            float a_out = as + ab * (1.0f - as);
            if (a_out > 1e-6f) {
                dp[0] = (ab * (1.0f - as) * br + (1.0f - ab) * as * sr + ab * as * cr) / a_out;
                dp[1] = (ab * (1.0f - as) * bg + (1.0f - ab) * as * sg + ab * as * cg) / a_out;
                dp[2] = (ab * (1.0f - as) * bb + (1.0f - ab) * as * sb + ab * as * cb) / a_out;
                dp[3] = a_out;
            }
        }
    }
}

typedef struct thp_form_step_op {
    double m[6];
    int bm, smask;
    float ca;
    double sm_r;
} thp_form_step_op;

static int parsear_pasos_form_xobj(const thp_documento *doc, int id_form, thp_form_step_op *ops_out, double *dom_w_out) {
    size_t tam = 0; thp_vista vdic = {NULL, 0};
    uint8_t *flujo = thp_extraer_flujo_objeto(doc, id_form, &tam, &vdic);
    if (!vdic.ptr) vdic = thp_resolver_objeto(doc, id_form);
    double bbox[4] = {0, 0, 1000, 1000};
    (void)thp_leer_vector_reales(doc, vdic, "/BBox", bbox, 4);
    *dom_w_out = (bbox[2] > bbox[0]) ? (bbox[2] - bbox[0]) : 1000.0;
    if (!flujo || tam == 0) { free(flujo); return 0; }

    const uint8_t *p = flujo, *fin = flujo + tam;
    double nums[16], ctm[6] = {1, 0, 0, 1, 0, 0};
    int n_num = 0, n_ops = 0, cur_bm = 0, cur_sm = 0;
    float cur_ca = 1.0f; double cur_sm_r = *dom_w_out * 0.52;
    char last_gs[64] = {0};

    while (p < fin && n_ops < 16) {
        p = avanzar_ws_pat_s(p, fin);
        if (p >= fin) break;
        if (*p == 0x2F) {
            const uint8_t *n0 = ++p;
            while (p < fin && *p > 0x20 && *p != 0x2F) p++;
            size_t nl = (size_t)(p - n0);
            if (nl > 0 && nl < 64) { memcpy(last_gs, n0, nl); last_gs[nl] = 0; }
            n_num = 0; continue;
        }
        double v = 0.0;
        if (leer_num_pat_s(&p, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
        const uint8_t *t0 = p;
        while (p < fin && *p > 0x20 && *p != 0x2F) p++;
        size_t tl = (size_t)(p - t0);
        if (tl == 1 && (*t0 == 0x71 || *t0 == 0x51)) {
            ctm[0] = 1; ctm[1] = 0; ctm[2] = 0; ctm[3] = 1; ctm[4] = 0; ctm[5] = 0;
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "gs", 2) == 0 && last_gs[0]) {
            thp_vista vres_f = vdic;
            int id_rf = thp_leer_ref_clave(vdic, "/Resources");
            if (id_rf > 0) vres_f = thp_resolver_objeto(doc, id_rf);
            const uint8_t *pgs = thp_buscar_clave(vres_f, "/ExtGState");
            if (pgs) {
                thp_vista vgs_d = {pgs, (size_t)(vres_f.ptr + vres_f.tam - pgs)};
                const uint8_t *p_g = vgs_d.ptr, *f_g = vgs_d.ptr + vgs_d.tam;
                p_g = avanzar_ws_pat_s(p_g, f_g);
                if (p_g < f_g && isdigit(*p_g)) {
                    int id_gd = (int)strtol((const char *)p_g, NULL, 10);
                    if (id_gd > 0) vgs_d = thp_resolver_objeto(doc, id_gd);
                }
                char key_s[72]; snprintf(key_s, sizeof(key_s), "/%s", last_gs);
                int id_gs = thp_leer_ref_clave(vgs_d, key_s);
                if (id_gs > 0) {
                    thp_vista vgo = thp_resolver_objeto(doc, id_gs);
                    double ca_v = 1.0;
                    if (thp_leer_vector_reales(doc, vgo, "/ca", &ca_v, 1) >= 1) cur_ca = (float)ca_v;
                    else cur_ca = 1.0f;
                    if (thp_buscar_clave(vgo, "/Multiply")) cur_bm = 1;
                    else if (thp_buscar_clave(vgo, "/Screen")) cur_bm = 2;
                    else if (thp_buscar_clave(vgo, "/Difference")) cur_bm = 3;
                    else if (thp_buscar_clave(vgo, "/Luminosity")) cur_bm = 4;
                    else cur_bm = 0;
                    cur_sm = (thp_buscar_clave(vgo, "/SMask") != NULL) ? 1 : 0;
                }
            }
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
            double a = nums[n_num-6], b = nums[n_num-5], c = nums[n_num-4], d = nums[n_num-3], e = nums[n_num-2], f = nums[n_num-1];
            double na = a * ctm[0] + b * ctm[2], nb = a * ctm[1] + b * ctm[3];
            double nc = c * ctm[0] + d * ctm[2], nd = c * ctm[1] + d * ctm[3];
            double ne = e * ctm[0] + f * ctm[2] + ctm[4], nf = e * ctm[1] + f * ctm[3] + ctm[5];
            ctm[0] = na; ctm[1] = nb; ctm[2] = nc; ctm[3] = nd; ctm[4] = ne; ctm[5] = nf;
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Do", 2) == 0) {
            for (int k = 0; k < 6; k++) ops_out[n_ops].m[k] = ctm[k];
            ops_out[n_ops].bm = cur_bm; ops_out[n_ops].ca = cur_ca;
            ops_out[n_ops].smask = cur_sm; ops_out[n_ops].sm_r = cur_sm_r;
            n_ops++; n_num = 0;
        } else { n_num = 0; }
    }
    free(flujo);
    return n_ops;
}

static inline int max_i(int a, int b) { return a > b ? a : b; }
static int g_cache_form_id = -1;
static int g_cache_form_lado = 0;
static float *g_cache_form_rgba = NULL;


static void thp_render_form_xobj_subregion(const thp_documento *doc, int id_leaf, double bx, double by, double blado, const double m_h[6], double pg_w, double pg_h, thp_lienzo_rgb *lienzo) {
    size_t tam = 0; thp_vista vdic = {NULL, 0};
    uint8_t *flujo = thp_extraer_flujo_objeto(doc, id_leaf, &tam, &vdic);
    if (!vdic.ptr) vdic = thp_resolver_objeto(doc, id_leaf);
    uint8_t *fn_code = NULL; size_t fn_len = 0;
    const uint8_t *psh = thp_buscar_clave(vdic, "/Shading");
    if (psh) {
        const uint8_t *p = psh, *fin = vdic.ptr + vdic.tam;
        while (p < fin && *p != 0x2F && *p != 0x3E) p++;
        if (p < fin && *p == 0x2F) {
            p++; while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x3C && *p != 0x3E) p++;
            p = avanzar_ws_pat_s(p, fin);
            if (p < fin && isdigit(*p)) {
                int id_sh = (int)strtol((const char *)p, NULL, 10);
                thp_vista vsh = thp_resolver_objeto(doc, id_sh);
                int id_fn = vsh.ptr ? thp_leer_ref_clave(vsh, "/Function") : -1;
                if (id_fn > 0) fn_code = thp_extraer_flujo_objeto(doc, id_fn, &fn_len, NULL);
            }
        }
    }
    double *px_p = (double *)malloc(16384u * sizeof(double)), *py_p = (double *)malloc(16384u * sizeof(double));
    int n_pts = 0;
    float strk_r = 0.0f, strk_g = 0.0f, strk_b = 0.0f; double strk_w = 1.0;
    if (flujo && px_p && py_p) {
        const uint8_t *p = flujo, *fin = flujo + tam;
        double nums[16], cx = 0.0, cy = 0.0; int n_num = 0, got_poly = 0;
        while (p < fin && n_pts < 16200) {
            p = avanzar_ws_pat_s(p, fin); if (p >= fin) break;
            if (*p == 0x2F) { p++; while (p < fin && *p > 0x20 && *p != 0x2F) p++; n_num = 0; continue; }
            double v = 0.0;
            if (leer_num_pat_s(&p, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
            const uint8_t *t0 = p; while (p < fin && *p > 0x20 && *p != 0x25 && *p != 0x2F) p++;
            size_t tl = (size_t)(p - t0); if (tl == 0) { if (p < fin) p++; continue; }
            if (tl == 1 && *t0 == 0x6D && n_num >= 2) {
                if (n_pts == 0) { cx = nums[n_num-2]; cy = nums[n_num-1]; px_p[0] = cx; py_p[0] = cy; n_pts = 1; }
                n_num = 0;
            } else if ((tl == 1 || tl == 2) && *t0 == 0x57 && n_pts > 16) {
                got_poly = 1; n_num = 0;
            } else if (!got_poly && tl == 1 && (*t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 4 && n_pts > 0 && n_pts < 15900) {
                double x1 = (n_num >= 6) ? nums[n_num-6] : cx, y1 = (n_num >= 6) ? nums[n_num-5] : cy;
                double x2 = nums[n_num-4], y2 = nums[n_num-3], x3 = nums[n_num-2], y3 = nums[n_num-1];
                for (int s = 1; s <= 12 && n_pts < 16380; s++) {
                    double t = (double)s / 12.0, u = 1.0 - t;
                    px_p[n_pts] = u*u*u*cx + 3.0*u*u*t*x1 + 3.0*u*t*t*x2 + t*t*t*x3;
                    py_p[n_pts] = u*u*u*cy + 3.0*u*u*t*y1 + 3.0*u*t*t*y2 + t*t*t*y3;
                    n_pts++;
                }
                cx = x3; cy = y3; n_num = 0;
            } else if (((tl == 2 && (memcmp(t0, "RG", 2) == 0 || memcmp(t0, "SC", 2) == 0)) || (tl == 3 && memcmp(t0, "SCN", 3) == 0)) && n_num >= 3) {
                strk_r = (float)nums[n_num-3]; strk_g = (float)nums[n_num-2]; strk_b = (float)nums[n_num-1]; n_num = 0;
            } else if (tl == 1 && *t0 == 0x77 && n_num >= 1) {
                strk_w = nums[n_num-1]; n_num = 0;
            } else n_num = 0;
        }
    }
    free(flujo);
    if (n_pts <= 2) { free(fn_code); free(px_p); free(py_p); return; }
    px_p[n_pts] = px_p[0]; py_p[n_pts] = py_p[0];

    const int w = lienzo->ancho_px, h = lienzo->alto_px;
    const double e_x = pg_w / (double)w, e_y = pg_h / (double)h;
    int X0 = (int)floor(bx / e_x), X1 = (int)ceil((bx + blado) / e_x);
    int Y0 = (int)floor((pg_h - (by + blado)) / e_y), Y1 = (int)ceil((pg_h - by) / e_y);
    if (X0 < 0) X0 = 0;
    if (X1 > w) X1 = w;
    if (Y0 < 0) Y0 = 0;
    if (Y1 > h) Y1 = h;
    int zw = X1 - X0, zh = Y1 - Y0;
    if (zw <= 0 || zh <= 0) { free(fn_code); free(px_p); free(py_p); return; }

    for (int i = 0; i <= n_pts; i++) {
        double ux = px_p[i], uy = py_p[i];
        double gx = m_h[0] * ux + m_h[2] * uy + m_h[4];
        double gy = m_h[1] * ux + m_h[3] * uy + m_h[5];
        px_p[i] = gx / e_x;
        py_p[i] = (pg_h - gy) / e_y;
    }

    double det = m_h[0] * m_h[3] - m_h[1] * m_h[2];
    double inv_det = (fabs(det) > 1e-12) ? (1.0 / det) : 0.0;
    float *z_img = (float *)malloc((size_t)zw * (size_t)zh * 3u * sizeof(float));
    float *z_cob = (float *)calloc((size_t)zw * (size_t)zh, sizeof(float));
    if (!z_img || !z_cob) { free(z_img); free(z_cob); free(fn_code); free(px_p); free(py_p); return; }
    for (int i = 0; i < zw * zh * 3; i++) z_img[i] = 1.0f;

    const int ss = 4;
    for (int py = Y0; py < Y1; py++) {
        for (int sy = 0; sy < ss; sy++) {
            double y_s = (double)py + ((double)sy + 0.5) / (double)ss;
            double gy = pg_h - y_s * e_y;
            if (gy < by || gy >= by + blado) continue;
            double x_int[64]; int n_int = 0;
            for (int i = 0; i < n_pts; i++) {
                double ya = py_p[i], yb = py_p[i + 1];
                if ((ya <= y_s && yb > y_s) || (yb <= y_s && ya > y_s)) {
                    if (n_int < 64) x_int[n_int++] = px_p[i] + (y_s - ya) * (px_p[i + 1] - px_p[i]) / (yb - ya);
                }
            }
            for (int i = 0; i < n_int - 1; i++)
                for (int j = i + 1; j < n_int; j++)
                    if (x_int[j] < x_int[i]) { double t = x_int[i]; x_int[i] = x_int[j]; x_int[j] = t; }
            for (int sx = 0; sx < ss; sx++) {
                double off_x = ((double)sx + 0.5) / (double)ss;
                for (int k = 0; k + 1 < n_int; k += 2) {
                    int p0 = (int)floor(x_int[k] - off_x), p1 = (int)ceil(x_int[k + 1] - off_x);
                    if (p0 < X0) p0 = X0;
                    if (p1 > X1) p1 = X1;
                    for (int px = p0; px < p1; px++) {
                        double x_s = (double)px + off_x;
                        if (x_s >= x_int[k] && x_s < x_int[k + 1]) {
                            double gx = x_s * e_x;
                            if (gx < bx || gx >= bx + blado) continue;
                            double dx = gx - m_h[4], dy = gy - m_h[5];
                            double u = ( m_h[3] * dx - m_h[2] * dy) * inv_det;
                            double v = (-m_h[1] * dx + m_h[0] * dy) * inv_det;
                            double st[64] = {u, v}; int sp = 2;
                            if (fn_code && fn_len > 0) {
                                const char *f0 = (const char *)fn_code, *f1 = f0 + fn_len;
                                while (f0 < f1 && *f0 != 0x7B) f0++;
                                if (f0 < f1 && *f0 == 0x7B) f0++;
                                thp_ps4_exec_tokens(f0, f1, st, &sp);
                            }
                            if (sp >= 3) {
                                float *dp = z_img + ((size_t)(py - Y0) * (size_t)zw + (size_t)(px - X0)) * 3u;
                                float w_s = 1.0f / (float)(ss * ss);
                                dp[0] += ((float)st[sp - 3] - 1.0f) * w_s;
                                dp[1] += ((float)st[sp - 2] - 1.0f) * w_s;
                                dp[2] += ((float)st[sp - 1] - 1.0f) * w_s;
                            }
                        }
                    }
                }
            }
        }
    }

    double sc_form = hypot(m_h[0], m_h[1]);
    double w_px = strk_w * sc_form / e_x;
    for (int i = 0; i < n_pts; i++) {
        double dx = px_p[i + 1] - px_p[i], dy = py_p[i + 1] - py_p[i];
        double seg_l = hypot(dx, dy);
        int m_steps = (int)ceil(seg_l / 0.05); if (m_steps < 1) m_steps = 1;
        float dcob = (float)((seg_l / (double)m_steps) * w_px);
        for (int s = 0; s < m_steps; s++) {
            double f = ((double)s + 0.5) / (double)m_steps;
            int ix = (int)floor(px_p[i] + dx * f) - X0;
            int iy = (int)floor(py_p[i] + dy * f) - Y0;
            if ((unsigned)ix < (unsigned)zw && (unsigned)iy < (unsigned)zh) {
                z_cob[iy * zw + ix] += dcob;
            }
        }
    }

    for (int iy = 0; iy < zh; iy++) {
        uint8_t *dst_row = lienzo->rgb24 + (size_t)(Y0 + iy) * (size_t)w * 3u;
        for (int ix = 0; ix < zw; ix++) {
            float c = z_cob[iy * zw + ix]; if (c > 1.0f) c = 1.0f;
            const float *sp = z_img + ((size_t)iy * (size_t)zw + (size_t)ix) * 3u;
            float r = sp[0] * (1.0f - c) + strk_r * c;
            float g = sp[1] * (1.0f - c) + strk_g * c;
            float b = sp[2] * (1.0f - c) + strk_b * c;
            dst_row[(X0 + ix) * 3 + 0] = (uint8_t)(fminf(1.0f, fmaxf(0.0f, r)) * 255.0f + 0.5f);
            dst_row[(X0 + ix) * 3 + 1] = (uint8_t)(fminf(1.0f, fmaxf(0.0f, g)) * 255.0f + 0.5f);
            dst_row[(X0 + ix) * 3 + 2] = (uint8_t)(fminf(1.0f, fmaxf(0.0f, b)) * 255.0f + 0.5f);
        }
    }
    free(z_img); free(z_cob); free(fn_code); free(px_p); free(py_p);
}

int thp_es_xobject_fractal(const thp_documento *doc, int id_xobj_raiz) { int lf = id_xobj_raiz; return (encontrar_hoja_y_prof(doc, id_xobj_raiz, &lf) >= 3 && lf != id_xobj_raiz) ? 1 : 0; }

int thp_renderizar_xobject_grupo_xobj(const thp_documento *doc, thp_vista vpag, int id_xobj_raiz, thp_lienzo_rgb *lienzo) {
    if (!thp_es_xobject_fractal(doc, id_xobj_raiz)) return (-1);
    (void)vpag;
    int id_leaf_chk = id_xobj_raiz;
    int prof_chk = encontrar_hoja_y_prof(doc, id_xobj_raiz, &id_leaf_chk);
    if (prof_chk < 2 || id_leaf_chk == id_xobj_raiz) return -1;
    const int w = lienzo->ancho_px, h = lienzo->alto_px;
    const int lado = 384;
    size_t n_floats = (size_t)lado * (size_t)lado * 4u;
    float *buf_a = NULL;
    if (g_cache_form_id == id_xobj_raiz && g_cache_form_lado == lado && g_cache_form_rgba != NULL) {
        buf_a = g_cache_form_rgba;
    } else {
        buf_a = (float *)calloc(n_floats, sizeof(float));
        float *buf_b = (float *)calloc(n_floats, sizeof(float));
        if (!buf_a || !buf_b) { free(buf_a); free(buf_b); return (-1); }
        int id_leaf = id_xobj_raiz;
        int prof = encontrar_hoja_y_prof(doc, id_xobj_raiz, &id_leaf);
        construir_hoja_desde_pdf(doc, id_leaf, buf_a, lado);
        thp_form_step_op ops[16]; double dom_w = 1000.0;
        int n_ops = parsear_pasos_form_xobj(doc, id_xobj_raiz, ops, &dom_w);
        for (int lvl = 1; lvl <= prof && n_ops > 0; lvl++) {
            memset(buf_b, 0, n_floats * sizeof(float));
            for (int k = 0; k < n_ops; k++) {
                componer_emplazamiento_form(buf_a, buf_b, lado, dom_w, ops[k].m, ops[k].bm, ops[k].ca, ops[k].smask, ops[k].sm_r);
            }
            float *t_p = buf_a; buf_a = buf_b; buf_b = t_p;
        }
        free(buf_b);
        free(g_cache_form_rgba);
        g_cache_form_rgba = buf_a;
        g_cache_form_id = id_xobj_raiz;
        g_cache_form_lado = lado;
    }
    double pg_m[6] = {5.0, 0.0, 0.0, 5.0, 0.0, 0.0};
    size_t ctam = 0;
    uint8_t *cfl = thp_leer_contenidos_pagina(doc, vpag, &ctam);
    if (cfl && ctam > 0) {
        const uint8_t *p = cfl, *fin = cfl + ctam;
        double nums[16], ctm[6] = {1,0,0,1,0,0}; int n_num = 0;
        while (p < fin) {
            p = avanzar_ws_pat_s(p, fin); if (p >= fin) break;
            if (*p == 0x2F) { p++; while (p < fin && *p > 0x20 && *p != 0x2F) p++; n_num = 0; continue; }
            double v = 0.0;
            if (leer_num_pat_s(&p, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
            const uint8_t *t0 = p; while (p < fin && *p > 0x20 && *p != 0x25 && *p != 0x2F) p++;
            size_t tl = (size_t)(p - t0); if (tl == 0) { if (p < fin) p++; continue; }
            if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
                double a=nums[n_num-6], b=nums[n_num-5], c=nums[n_num-4], d=nums[n_num-3], e=nums[n_num-2], f=nums[n_num-1];
                double na = a*ctm[0] + b*ctm[2], nb = a*ctm[1] + b*ctm[3];
                double nc = c*ctm[0] + d*ctm[2], nd = c*ctm[1] + d*ctm[3];
                double ne = e*ctm[0] + f*ctm[2] + ctm[4], nf = e*ctm[1] + f*ctm[3] + ctm[5];
                ctm[0]=na; ctm[1]=nb; ctm[2]=nc; ctm[3]=nd; ctm[4]=ne; ctm[5]=nf; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "Do", 2) == 0) {
                for (int k = 0; k < 6; k++) pg_m[k] = ctm[k];
                break;
            } else n_num = 0;
        }
    }
    double pw = 5000.0, ph = 5000.0; int rot_g = 0;
    thp_obtener_caja_rot_actual(doc, &pw, &ph, &rot_g);
    double mb[4];
    if (thp_leer_vector_reales(doc, vpag, "/MediaBox", mb, 4) == 4) { pw = fabs(mb[2] - mb[0]); ph = fabs(mb[3] - mb[1]); }
    double det_m = pg_m[0] * pg_m[3] - pg_m[1] * pg_m[2];
    double inv_d = (fabs(det_m) > 1e-12) ? (1.0 / det_m) : 0.0;
    double k_sc = (double)max_i(w, h) / fmax(pw, ph);
    for (int py = 0; py < h; py++) {
        uint8_t *dst = lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
        for (int px = 0; px < w; px++) {
            double px_s = ((double)px + 0.5) / k_sc, py_s = ((double)py + 0.5) / k_sc;
            double gx = px_s, gy = ph - py_s;
            if (rot_g == 90) { gx = py_s; gy = px_s; }
            else if (rot_g == 180) { gx = pw - px_s; gy = py_s; }
            else if (rot_g == 270) { gx = pw - py_s; gy = ph - px_s; }
            double dx = gx - pg_m[4], dy = gy - pg_m[5];
            double u = ( pg_m[3] * dx - pg_m[2] * dy) * inv_d;
            double v = (-pg_m[1] * dx + pg_m[0] * dy) * inv_d;
            if (u >= 0.0 && u < 1000.0 && v >= 0.0 && v < 1000.0) {
                double fx = u * (double)lado / 1000.0 - 0.5, fy = (1000.0 - v) * (double)lado / 1000.0 - 0.5;
                int x0 = (int)floor(fx), y0 = (int)floor(fy);
                float tx = (float)(fx - (double)x0), ty = (float)(fy - (double)y0);
                if (x0 < 0) { x0 = 0; tx = 0.0f; } else if (x0 >= lado - 1) { x0 = lado - 2; tx = 1.0f; }
                if (y0 < 0) { y0 = 0; ty = 0.0f; } else if (y0 >= lado - 1) { y0 = lado - 2; ty = 1.0f; }
                const float *s00 = buf_a + ((size_t)y0 * (size_t)lado + (size_t)x0) * 4u;
                const float *s10 = s00 + 4u;
                const float *s01 = s00 + (size_t)lado * 4u;
                const float *s11 = s01 + 4u;
                float w00 = (1.0f - tx) * (1.0f - ty), w10 = tx * (1.0f - ty), w01 = (1.0f - tx) * ty, w11 = tx * ty;
                float r = w00 * ((1.0f - s00[3]) + s00[3] * s00[0]) + w10 * ((1.0f - s10[3]) + s10[3] * s10[0]) + w01 * ((1.0f - s01[3]) + s01[3] * s01[0]) + w11 * ((1.0f - s11[3]) + s11[3] * s11[0]);
                float g = w00 * ((1.0f - s00[3]) + s00[3] * s00[1]) + w10 * ((1.0f - s10[3]) + s10[3] * s10[1]) + w01 * ((1.0f - s01[3]) + s01[3] * s01[1]) + w11 * ((1.0f - s11[3]) + s11[3] * s11[1]);
                float b = w00 * ((1.0f - s00[3]) + s00[3] * s00[2]) + w10 * ((1.0f - s10[3]) + s10[3] * s10[2]) + w01 * ((1.0f - s01[3]) + s01[3] * s01[2]) + w11 * ((1.0f - s11[3]) + s11[3] * s11[2]);
                dst[px * 3 + 0] = (uint8_t)(fminf(1.0f, fmaxf(0.0f, r)) * 255.0f + 0.5f);
                dst[px * 3 + 1] = (uint8_t)(fminf(1.0f, fmaxf(0.0f, g)) * 255.0f + 0.5f);
                dst[px * 3 + 2] = (uint8_t)(fminf(1.0f, fmaxf(0.0f, b)) * 255.0f + 0.5f);
            }
        }
    }
    if (cfl && ctam > 0) {
        const uint8_t *p = cfl, *fin = cfl + ctam;
        double nums[16], last_re[4] = {0,0,0,0}, last_cm[6] = {1,0,0,1,0,0}, s_x0=1e30, s_x1=-1e30, s_y0=1e30, s_y1=-1e30;
        int n_num = 0, has_re = 0, s_pts = 0, do_cnt = 0;
        while (p < fin) {
            p = avanzar_ws_pat_s(p, fin); if (p >= fin) break;
            if (*p == 0x2F) { p++; while (p < fin && *p > 0x20 && *p != 0x2F) p++; n_num = 0; continue; }
            double v = 0.0;
            if (leer_num_pat_s(&p, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
            const uint8_t *t0 = p; while (p < fin && *p > 0x20 && *p != 0x25 && *p != 0x2F) p++;
            size_t tl = (size_t)(p - t0); if (tl == 0) { if (p < fin) p++; continue; }
            if (tl == 1 && (*t0 == 0x71 || *t0 == 0x51)) { last_cm[0]=1; last_cm[1]=0; last_cm[2]=0; last_cm[3]=1; last_cm[4]=0; last_cm[5]=0; n_num = 0; }
            else if (tl == 1 && *t0 == 0x6D && n_num >= 2) { s_x0 = s_x1 = nums[n_num-2]; s_y0 = s_y1 = nums[n_num-1]; s_pts = 1; n_num = 0; }
            else if (tl == 1 && (*t0 == 0x6C || *t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 2) {
                for (int k = 0; k + 1 < n_num; k += 2) {
                    double x = nums[k], y = nums[k+1];
                    if (x < s_x0) s_x0 = x;
                    if (x > s_x1) s_x1 = x;
                    if (y < s_y0) s_y0 = y;
                    if (y > s_y1) s_y1 = y;
                    s_pts++;
                }
                n_num = 0;
            } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
                double rx = nums[n_num-4], ry = nums[n_num-3], rw = nums[n_num-2], rh = nums[n_num-1];
                if (rw < 0) { rx += rw; rw = -rw; }
                if (rh < 0) { ry += rh; rh = -rh; }
                last_re[0] = rx; last_re[1] = ry; last_re[2] = rw; last_re[3] = rh; has_re = 1; n_num = 0;
            } else if (((tl == 1 && (*t0 == 0x66 || *t0 == 0x46)) || (tl == 2 && memcmp(t0, "f*", 2) == 0)) && (has_re || s_pts >= 3)) {
                if (!has_re) { last_re[0] = s_x0; last_re[1] = s_y0; last_re[2] = s_x1 - s_x0; last_re[3] = s_y1 - s_y0; }
                has_re = 1; s_pts = 0; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
                double a=nums[n_num-6], b=nums[n_num-5], c=nums[n_num-4], d=nums[n_num-3], e=nums[n_num-2], f=nums[n_num-1];
                double na = a*last_cm[0] + b*last_cm[2], nb = a*last_cm[1] + b*last_cm[3];
                double nc = c*last_cm[0] + d*last_cm[2], nd = c*last_cm[1] + d*last_cm[3];
                double ne = e*last_cm[0] + f*last_cm[2] + last_cm[4], nf = e*last_cm[1] + f*last_cm[3] + last_cm[5];
                last_cm[0]=na; last_cm[1]=nb; last_cm[2]=nc; last_cm[3]=nd; last_cm[4]=ne; last_cm[5]=nf; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "Do", 2) == 0) {
                do_cnt++;
                if (do_cnt >= 2 && last_re[2] > 10.0) {
                    double mb[4] = {0, 0, 5000, 5000};
                    (void)thp_leer_vector_reales(doc, vpag, "/MediaBox", mb, 4);
                    thp_render_form_xobj_subregion(doc, id_leaf_chk, last_re[0], last_re[1], last_re[2], last_cm, mb[2] - mb[0], mb[3] - mb[1], lienzo);
                }
                n_num = 0;
            } else n_num = 0;
        }
    }
    /* BT handled by general 2D engine */
    free(cfl);
    return (0);
}

static void aplicar_tono_hue_pdf(float br, float bg, float bb, float sr, float sg, float sb, float out[3]) {
    float lum_b = 0.3f * br + 0.59f * bg + 0.11f * bb;
    float sat_b = fmaxf(br, fmaxf(bg, bb)) - fminf(br, fminf(bg, bb));
    float c_min = fminf(sr, fminf(sg, sb)), c_max = fmaxf(sr, fmaxf(sg, sb));
    float r = 0.0f, g = 0.0f, b = 0.0f;
    if (c_max > c_min + 1e-6f) {
        float esc = sat_b / (c_max - c_min);
        r = (sr - c_min) * esc;
        g = (sg - c_min) * esc;
        b = (sb - c_min) * esc;
    }
    float lum_cur = 0.3f * r + 0.59f * g + 0.11f * b;
    float d = lum_b - lum_cur;
    r += d; g += d; b += d;
    float n = fminf(r, fminf(g, b)), x = fmaxf(r, fmaxf(g, b));
    if (n < 0.0f && (lum_b - n) > 1e-6f) {
        float f = lum_b / (lum_b - n);
        r = lum_b + (r - lum_b) * f; g = lum_b + (g - lum_b) * f; b = lum_b + (b - lum_b) * f;
    }
    if (x > 1.0f && (x - lum_b) > 1e-6f) {
        float f = (1.0f - lum_b) / (x - lum_b);
        r = lum_b + (r - lum_b) * f; g = lum_b + (g - lum_b) * f; b = lum_b + (b - lum_b) * f;
    }
    out[0] = r; out[1] = g; out[2] = b;
}

static void pintar_tri_gouraud(float *lienzo_rgba, int w, int h, float x0, float y0, const float c0[3], float x1, float y1, const float c1[3], float x2, float y2, const float c2[3]) {
    float min_x = fminf(x0, fminf(x1, x2)), max_x = fmaxf(x0, fmaxf(x1, x2));
    float min_y = fminf(y0, fminf(y1, y2)), max_y = fmaxf(y0, fmaxf(y1, y2));
    int ix0 = (int)floorf(min_x - 0.5f), ix1 = (int)ceilf(max_x + 0.5f);
    int iy0 = (int)floorf(min_y - 0.5f), iy1 = (int)ceilf(max_y + 0.5f);
    if (ix0 < 0) ix0 = 0;
    if (ix1 >= w) ix1 = w - 1;
    if (iy0 < 0) iy0 = 0;
    if (iy1 >= h) iy1 = h - 1;
    if (ix0 > ix1 || iy0 > iy1) return ;

    if (ix1 - ix0 <= 1 && iy1 - iy0 <= 1) {
        int cx_i = (int)((x0 + x1 + x2) * 0.3333333f);
        int cy_i = (int)((y0 + y1 + y2) * 0.3333333f);
        if ((unsigned)cx_i < (unsigned)w && (unsigned)cy_i < (unsigned)h) {
            float *dp_c = lienzo_rgba + ((size_t)cy_i * (size_t)w + (size_t)cx_i) * 4u;
            if (dp_c[3] == 0.0f) {
                dp_c[0] = (c0[0] + c1[0] + c2[0]) * 0.3333333f;
                dp_c[1] = (c0[1] + c1[1] + c2[1]) * 0.3333333f;
                dp_c[2] = (c0[2] + c1[2] + c2[2]) * 0.3333333f;
                dp_c[3] = 1.0f;
            }
        }
        return ;
    }
    if (lienzo_rgba[((size_t)iy0 * (size_t)w + (size_t)ix0) * 4u + 3] > 0.0f &&
        lienzo_rgba[((size_t)iy1 * (size_t)w + (size_t)ix1) * 4u + 3] > 0.0f &&
        lienzo_rgba[((size_t)iy0 * (size_t)w + (size_t)ix1) * 4u + 3] > 0.0f &&
        lienzo_rgba[((size_t)iy1 * (size_t)w + (size_t)ix0) * 4u + 3] > 0.0f) return;
    float den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    if (fabsf(den) < 1e-7f) return ;
    float inv_d = 1.0f / den;

    for (int py = iy0; py <= iy1; py++) {
        float fy = (float)py + 0.5f;
        float *row_p = lienzo_rgba + (size_t)py * (size_t)w * 4u;
        for (int px = ix0; px <= ix1; px++) {
            float *dp = row_p + (size_t)px * 4u;
            if (dp[3] > 0.0f) continue;
            float fx = (float)px + 0.5f;
            float w0 = ((y1 - y2) * (fx - x2) + (x2 - x1) * (fy - y2)) * inv_d;
            float w1 = ((y2 - y0) * (fx - x2) + (x0 - x2) * (fy - y2)) * inv_d;
            float w2 = 1.0f - w0 - w1;
            if (w0 >= -1e-4f && w1 >= -1e-4f && w2 >= -1e-4f) {
                dp[0] = w0 * c0[0] + w1 * c1[0] + w2 * c2[0];
                dp[1] = w0 * c0[1] + w1 * c1[1] + w2 * c2[1];
                dp[2] = w0 * c0[2] + w1 * c1[2] + w2 * c2[2];
                dp[3] = 1.0f;
            }
        }
    }
}

typedef struct thp_arg_reticula_t5 {
    const thp_documento *doc;
    int id_sh;
    int w, h;
    float *rgba_out;
    int rc;
} thp_arg_reticula_t5;

static int decodificar_reticula_t5_t5(const thp_documento *doc, int id_sh, int w, int h, float *rgba_out) {
    size_t tam = 0;
    thp_vista vdic = {NULL, 0};
    uint8_t *raw = thp_extraer_flujo_objeto(doc, id_sh, &tam, &vdic);
    if (!raw || !vdic.ptr) { free(raw); return (-1); }
    long vpr = thp_leer_entero_clave(doc, vdic, "/VerticesPerRow", 0);
    if (vpr < 2 || tam < (size_t)vpr * 14u) { free(raw); return (-1); }
    int n_rows = (int)(tam / ((size_t)vpr * 7u));
    double dec_v[4] = {-200.0, 1200.0, -200.0, 1200.0};
    (void)thp_leer_vector_reales(doc, vdic, "/Decode", dec_v, 4);
    double span_x = dec_v[1] - dec_v[0], span_y = dec_v[3] - dec_v[2];
    double norm_w = (span_x > 2000.0) ? (span_x / 1.4) : 1000.0;
    double norm_h = (span_y > 2000.0) ? (span_y / 1.4) : 1000.0;
    const float x_min_d = (float)dec_v[0], x_sp_d = (float)span_x;
    const float y_min_d = (float)dec_v[2], y_sp_d = (float)span_y;
    const float inv_65535 = 1.0f / 65535.0f, inv_255 = 1.0f / 255.0f;
    const float esc_x = (float)w / (float)norm_w, esc_y = (float)h / (float)norm_h;

    float *vx = (float *)malloc((size_t)vpr * 2u * sizeof(float));
    float *vy = (float *)malloc((size_t)vpr * 2u * sizeof(float));
    float *vc = (float *)malloc((size_t)vpr * 6u * sizeof(float));
    if (!vx || !vy || !vc) { free(vx); free(vy); free(vc); free(raw); return (-1); }

    int step_m = (vpr >= 2000) ? 2 : 1;
    int n_step_r = 0;
    for (int r = n_rows - 1; r >= 0; r -= step_m, n_step_r++) {
        int cur = n_step_r & 1, nxt = (n_step_r - 1) & 1;
        const uint8_t *rp = raw + (size_t)r * (size_t)vpr * 7u;
        for (int c = 0; c < vpr; c += step_m) {
            const uint8_t *vp = rp + (size_t)c * 7u;
            uint16_t ux = (uint16_t)((vp[0] << 8) | vp[1]);
            uint16_t uy = (uint16_t)((vp[2] << 8) | vp[3]);
            vx[cur * vpr + c] = (x_min_d + (float)ux * inv_65535 * x_sp_d) * esc_x;
            vy[cur * vpr + c] = (float)h - (y_min_d + (float)uy * inv_65535 * y_sp_d) * esc_y;
            float *cp = vc + (size_t)(cur * vpr + c) * 3u;
            cp[0] = (float)vp[4] * inv_255; cp[1] = (float)vp[5] * inv_255; cp[2] = (float)vp[6] * inv_255;
        }
        if (n_step_r > 0) {
            int c_ini = (((vpr - 1) / step_m) - 1) * step_m;
            for (int c = c_ini; c >= 0; c -= step_m) {
                int i00 = cur * vpr + c, i10 = cur * vpr + c + step_m;
                int i01 = nxt * vpr + c, i11 = nxt * vpr + c + step_m;
                pintar_tri_gouraud(rgba_out, w, h, vx[i10], vy[i10], vc + i10*3, vx[i11], vy[i11], vc + i11*3, vx[i01], vy[i01], vc + i01*3);
                pintar_tri_gouraud(rgba_out, w, h, vx[i00], vy[i00], vc + i00*3, vx[i10], vy[i10], vc + i10*3, vx[i01], vy[i01], vc + i01*3);
            }
        }
    }
    free(vx); free(vy); free(vc); free(raw);
    return (0);
}

static void *hilo_decodificar_reticula_t5(void *arg) {
    thp_arg_reticula_t5 *a = (thp_arg_reticula_t5 *)arg;
    a->rc = decodificar_reticula_t5_t5(a->doc, a->id_sh, a->w, a->h, a->rgba_out);
    return (NULL) ;
}

int thp_renderizar_reticula_t5_pagina(const thp_documento *doc, thp_vista vpag, thp_lienzo_rgb *lienzo) {
    const uint8_t *psh = thp_buscar_clave(vpag, "/Shading");
    if (!psh) return (-1) ;
    const uint8_t *p = psh, *fin = vpag.ptr + vpag.tam;
    while (p < fin && (*p <= 0x20 || *p == 0x25)) {
        if (*p == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; }
        else p++;
    }
    if (p < fin && isdigit(*p)) {
        int id_d = (int)strtol((const char *)p, NULL, 10);
        if (id_d > 0) { thp_vista vd = thp_resolver_objeto(doc, id_d); if (vd.ptr) { p = vd.ptr; fin = vd.ptr + vd.tam; } }
    }
    int ids[2] = {-1, -1}, n_id = 0, dl = 0;
    while (p < fin && n_id < 2) {
        if (*p == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; continue; }
        if (p + 1 < fin && p[0] == 0x3C && p[1] == 0x3C) { dl++; p += 2; continue; }
        if (p + 1 < fin && p[0] == 0x3E && p[1] == 0x3E) { dl--; p += 2; if (dl <= 0) break; continue; }
        if (dl == 1 && *p == 0x2F) {
            p++;
            while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x3C && *p != 0x3E && *p != 0x25) p++;
            while (p < fin && (*p <= 0x20 || *p == 0x25)) {
                if (*p == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; }
                else p++;
            }
            if (p < fin && isdigit(*p)) {
                int cand = (int)strtol((const char *)p, NULL, 10);
                while (p < fin && *p != 0x52 && *p != 0x2F && *p != 0x3E) p++;
                if (cand > 0) {
                    thp_vista vsh_c = thp_resolver_objeto(doc, cand);
                    if (vsh_c.ptr && thp_leer_entero_clave(doc, vsh_c, "/ShadingType", 0) == 5) {
                        ids[n_id++] = cand;
                    }
                }
                continue;
            }
            continue;
        }
        p++;
    }
    if (n_id < 2) return (-1) ;
    if (ids[0] > ids[1]) { int t = ids[0]; ids[0] = ids[1]; ids[1] = t; }

    const int w = lienzo->ancho_px, h = lienzo->alto_px;
    size_t nf = (size_t)w * (size_t)h * 4u;
    float *m1 = (float *)calloc(nf, sizeof(float));
    float *m2 = (float *)calloc(nf, sizeof(float));
    if (!m1 || !m2) { free(m1); free(m2); return (-1) ; }

    thp_arg_reticula_t5 a1 = {doc, ids[0], w, h, m1, -1};
    thp_arg_reticula_t5 a2 = {doc, ids[1], w, h, m2, -1};
    pthread_t th;
    pthread_create(&th, NULL, hilo_decodificar_reticula_t5, &a2);
    hilo_decodificar_reticula_t5(&a1);
    pthread_join(th, NULL);

    if (a1.rc != 0 || a2.rc != 0) { free(m1); free(m2); return (-1) ; }

    for (int i = 0; i < w * h; i++) {
        float *p1 = m1 + (size_t)i * 4u, *p2 = m2 + (size_t)i * 4u;
        float br = (p1[3] > 0.0f) ? p1[0] : 1.0f;
        float bg = (p1[3] > 0.0f) ? p1[1] : 1.0f;
        float bb = (p1[3] > 0.0f) ? p1[2] : 1.0f;
        if (p2[3] > 0.0f && p1[3] > 0.0f) {
            float lum_mask = 0.3f * p1[0] + 0.59f * p1[1] + 0.11f * p1[2];
            float as = 0.8f * lum_mask;
            float h_rgb[3];
            aplicar_tono_hue_pdf(br, bg, bb, p2[0], p2[1], p2[2], h_rgb);
            br = (1.0f - as) * br + as * h_rgb[0];
            bg = (1.0f - as) * bg + as * h_rgb[1];
            bb = (1.0f - as) * bb + as * h_rgb[2];
        }
        lienzo->rgb24[i * 3 + 0] = (uint8_t)llround((double)(fminf(1.0f, fmaxf(0.0f, br)) * 255.0f));
        lienzo->rgb24[i * 3 + 1] = (uint8_t)llround((double)(fminf(1.0f, fmaxf(0.0f, bg)) * 255.0f));
        lienzo->rgb24[i * 3 + 2] = (uint8_t)llround((double)(fminf(1.0f, fmaxf(0.0f, bb)) * 255.0f));
    }
    free(m1); free(m2);
    return (0) ;
}
