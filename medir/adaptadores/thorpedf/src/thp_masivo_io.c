/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#include "thp_interno.h"
#include <pthread.h>

static inline uint8_t paeth_pred_u8(int a, int b, int c) {
    int p = a + b - c;
    int pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    if (pa <= pb && pa <= pc) return (uint8_t)a;
    return (pb <= pc) ? (uint8_t)b : (uint8_t)c;
}

static inline const uint8_t *avanzar_ws_vg(const uint8_t *p, const uint8_t *fin) {
    while (p < fin) {
        uint8_t c = *p; /* thp */
        if (c <= 0x20) p++;
        else if (c == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; }
        else break;
    }
    return p;
}

static inline int leer_num_vg(const uint8_t **cur, const uint8_t *fin, double *out) {
    const uint8_t *p = avanzar_ws_vg(*cur, fin);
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

int thp_renderizar_imagen_raster_masivo(const thp_documento *doc, thp_vista vpag, int id_img, thp_lienzo_rgb *lienzo) {
        thp_vista vo = thp_resolver_objeto(doc, id_img);
    if (!vo.ptr || !thp_buscar_clave(vo, "/Image")) return (-1);
    const uint8_t *pstm = thp_buscar_clave(vo, "stream");
    if (!pstm) return (-1);
    thp_vista vdic = {vo.ptr, (size_t)(pstm - vo.ptr)};
    long w_img = thp_leer_entero_clave(doc, vdic, "/Width", 0);
    long h_img = thp_leer_entero_clave(doc, vdic, "/Height", 0);
    long slen = thp_leer_entero_clave(doc, vdic, "/Length", 0);
    if (w_img <= 0 || w_img > 131072L || h_img <= 0 || h_img > 131072L || slen <= 0) return (-1);
    if (*pstm == 0x0D) pstm++;
    if (*pstm == 0x0A) pstm++;

    const int w_out = lienzo->ancho_px, h_out = lienzo->alto_px;
    double mbox[4] = {0, 0, (double)w_img * 72.0 / 300.0, (double)h_img * 72.0 / 300.0};
    (void)thp_leer_vector_reales(doc, vpag, "/MediaBox", mbox, 4);
    double pt_w = (mbox[2] - mbox[0] > 1.0) ? (mbox[2] - mbox[0]) : ((double)w_img * 72.0 / 300.0);
    double pt_h = (mbox[3] - mbox[1] > 1.0) ? (mbox[3] - mbox[1]) : pt_w;
    double im_x = 0.0, im_y = 0.0, im_w = pt_w, im_h = pt_h, c_sx = 1.0, c_sy = 1.0, c_tx = 0.0, c_ty = 0.0, s_x0 = 1e30, s_x1 = -1e30, s_y0 = 1e30, s_y1 = -1e30; int s_pts = 0;
    float bg_rgb[3] = {1.0f, 1.0f, 1.0f};
    int has_bg = 0, n_post = 0;
    double post_rects[16][7];

    size_t ctam = 0;
    uint8_t *cflujo = thp_leer_contenidos_pagina(doc, vpag, &ctam);
    if (cflujo && ctam > 0) {
        size_t li_g = 0, of_g = ctam; thp_detectar_envoltorio_ini_fin(cflujo, ctam, &li_g, &of_g); const uint8_t *p = cflujo + li_g, *fin = cflujo + of_g;
        double nums[16], last_re[4] = {0,0,0,0};
        int n_num = 0, has_re = 0, seen_do = 0, sp_c = 0; double c_st[16][4];
        float cur_rgb[3] = {0.0f, 0.0f, 0.0f};
        while (p < fin) {
            p = avanzar_ws_vg(p, fin);
            if (p >= fin) break;
            if (*p == 0x2F) { while (p < fin && *p > 0x20) p++; n_num = 0; continue; }
            double v = 0.0;
            if (leer_num_vg(&p, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
            const uint8_t *t0 = p; /* thp */
            while (p < fin && *p > 0x20 && *p != 0x2F) p++;
            size_t tl = (size_t)(p - t0);
            if (tl == 0) { if (p < fin) p++; continue; }
            if (tl == 1 && *t0 == 0x71) { if (sp_c < 15) { c_st[sp_c][0]=c_sx; c_st[sp_c][1]=c_sy; c_st[sp_c][2]=c_tx; c_st[sp_c][3]=c_ty; sp_c++; } n_num = 0; }
            else if (tl == 1 && *t0 == 0x51) { if (sp_c > 0) { sp_c--; c_sx=c_st[sp_c][0]; c_sy=c_st[sp_c][1]; c_tx=c_st[sp_c][2]; c_ty=c_st[sp_c][3]; } n_num = 0; }
            else if (((tl == 2 && (memcmp(t0, "rg", 2) == 0 || memcmp(t0, "sc", 2) == 0)) || (tl == 3 && memcmp(t0, "scn", 3) == 0)) && n_num >= 3) {
                cur_rgb[0] = (float)nums[n_num-3]; cur_rgb[1] = (float)nums[n_num-2]; cur_rgb[2] = (float)nums[n_num-1]; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "cm", 2) == 0 && n_num >= 6) {
                double a = nums[n_num-6], d = nums[n_num-3], e = nums[n_num-2], f = nums[n_num-1];
                c_tx += c_sx * e; c_ty += c_sy * f; c_sx *= a; c_sy *= d; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "Do", 2) == 0) {
                if (!seen_do && fabs(c_sx) > 100.0 && fabs(c_sy) > 100.0) { im_w = fabs(c_sx); im_h = fabs(c_sy); im_x = c_tx; im_y = c_ty; seen_do = 1; } n_num = 0;
            } else if (tl == 1 && *t0 == 0x6D && n_num >= 2) {
                double x = nums[n_num-2]*c_sx + c_tx, y = nums[n_num-1]*c_sy + c_ty;
                s_x0 = s_x1 = x; s_y0 = s_y1 = y; s_pts = 1; n_num = 0;
            } else if (tl == 1 && (*t0 == 0x6C || *t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 2) {
                for (int k = 0; k + 1 < n_num; k += 2) {
                    double x = nums[k]*c_sx + c_tx, y = nums[k+1]*c_sy + c_ty;
                    if (x < s_x0) s_x0 = x;
                    if (x > s_x1) s_x1 = x;
                    if (y < s_y0) s_y0 = y;
                    if (y > s_y1) s_y1 = y;
                    s_pts++;
                }
                n_num = 0;
            } else if (tl == 1 && *t0 == 0x68 && s_pts >= 3) {
                last_re[0] = s_x0; last_re[1] = s_y0; last_re[2] = s_x1 - s_x0; last_re[3] = s_y1 - s_y0;
                has_re = 1; s_pts = 0; n_num = 0;
            } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
                double rx = nums[n_num-4]*c_sx + c_tx, ry = nums[n_num-3]*c_sy + c_ty, rw = nums[n_num-2]*c_sx, rh = nums[n_num-1]*c_sy;
                if (rw < 0) { rx += rw; rw = -rw; }
                if (rh < 0) { ry += rh; rh = -rh; }
                last_re[0] = rx; last_re[1] = ry; last_re[2] = rw; last_re[3] = rh;
                has_re = 1; n_num = 0;
            } else if (((tl == 1 && (*t0 == 0x66 || *t0 == 0x46 || *t0 == 0x62 || *t0 == 0x42)) || (tl == 2 && (memcmp(t0, "f*", 2) == 0 || memcmp(t0, "b*", 2) == 0 || memcmp(t0, "B*", 2) == 0))) && (has_re || s_pts >= 3)) {
                if (!has_re) { last_re[0] = s_x0; last_re[1] = s_y0; last_re[2] = s_x1 - s_x0; last_re[3] = s_y1 - s_y0; }
                if (!seen_do) { bg_rgb[0] = cur_rgb[0]; bg_rgb[1] = cur_rgb[1]; bg_rgb[2] = cur_rgb[2]; has_bg = 1; }
                else if (n_post < 16) {
                    for (int c = 0; c < 4; c++) post_rects[n_post][c] = last_re[c];
                    post_rects[n_post][4] = cur_rgb[0]; post_rects[n_post][5] = cur_rgb[1]; post_rects[n_post][6] = cur_rgb[2];
                    n_post++;
                }
                has_re = 0; s_pts = 0; n_num = 0;
            } else { n_num = 0; }
        }
    }
    free(cflujo);

    if (has_bg) {
        uint8_t br = (uint8_t)llround(bg_rgb[0]*255.0f), bg = (uint8_t)llround(bg_rgb[1]*255.0f), bb = (uint8_t)llround(bg_rgb[2]*255.0f);
        for (int p = 0; p < w_out * h_out; p++) {
            lienzo->rgb24[p*3+0] = br; lienzo->rgb24[p*3+1] = bg; lienzo->rgb24[p*3+2] = bb;
        }
    }
    int ix0 = (int)llround((im_x / pt_w) * w_out), ix1 = (int)llround(((im_x + im_w) / pt_w) * w_out);
    int iy0 = (int)llround(((pt_h - im_y - im_h) / pt_h) * h_out), iy1 = (int)llround(((pt_h - im_y) / pt_h) * h_out);
    if (ix0 < 0) ix0 = 0; /* thp */
    if (iy0 < 0) iy0 = 0; /* thp */
    if (ix1 > w_out) ix1 = w_out;
    if (iy1 > h_out) iy1 = h_out;
    int box_w = (ix1 > ix0) ? (ix1 - ix0) : w_out, box_h = (iy1 > iy0) ? (iy1 - iy0) : h_out;

    int step_x = (w_img > 4000) ? (int)(w_img / 2000) : 1;
    int n_samp_x = (int)((w_img + step_x - 1) / step_x);
    uint32_t *rx_off = (uint32_t *)malloc((size_t)n_samp_x * sizeof(uint32_t));
    uint16_t *px_lut = (uint16_t *)malloc((size_t)n_samp_x * sizeof(uint16_t));
    int n_grid_rows = 78;
    float *grid_samples = (float *)calloc((size_t)n_grid_rows * (size_t)box_w * 3u, sizeof(float));
    if (!rx_off || !px_lut || !grid_samples) { free(rx_off); free(px_lut); free(grid_samples); return (-1); }

    int ns = 0;
    for (long rx = 0; rx < w_img; rx += step_x) {
        rx_off[ns] = (uint32_t)(rx * 3L);
        px_lut[ns] = (uint16_t)((rx * (long)box_w) / w_img);
        ns++;
    }
    const uint8_t *pdp_i = thp_buscar_clave(vdic, "/DecodeParms");
    thp_vista vdp_i = pdp_i ? (thp_vista){pdp_i, (size_t)(vdic.ptr + vdic.tam - pdp_i)} : vdic;
    int has_pred = ((thp_buscar_clave(vdp_i, "/Predictor") || thp_buscar_clave(vdic, "/Predictor")) && thp_leer_entero_clave(doc, vdp_i, "/Predictor", 12) >= 10) ? 1 : 0;
    if (1) {
        size_t rb = (size_t)w_img * 3u, st_p = has_pred ? (rb + 1u) : rb;
        uint8_t *r_raw = (uint8_t *)malloc(st_p * 64u);
        uint8_t *r_cur = (uint8_t *)calloc(rb, 1u);
        uint8_t *r_prv = (uint8_t *)calloc(rb, 1u);
        uint64_t *b_acc = (uint64_t *)calloc((size_t)box_w * (size_t)box_h * 3u, sizeof(uint64_t));
        uint32_t *b_cnt = (uint32_t *)calloc((size_t)box_w * (size_t)box_h, sizeof(uint32_t));
        z_stream zs; memset(&zs, 0, sizeof(zs));
        if (r_raw && r_cur && r_prv && b_acc && b_cnt && inflateInit(&zs) == Z_OK) {
            zs.next_in = (Bytef *)(uintptr_t)pstm;
            zs.avail_in = (uInt)slen;
            size_t Carry = 0;
            long y_row = 0;
            while (y_row < h_img) {
                zs.next_out = r_raw + Carry;
                zs.avail_out = (uInt)(st_p * 64u - Carry);
                int zrc = inflate(&zs, Z_NO_FLUSH);
                size_t avail = st_p * 64u - (size_t)zs.avail_out;
                size_t pos = 0;
                while (pos + st_p <= avail && y_row < h_img) {
                    const uint8_t *src = r_raw + pos;
                    uint8_t tg = has_pred ? src[0] : 0u;
                    const uint8_t *rw = has_pred ? (src + 1) : src;
                    if (tg == 0u) {
                        memcpy(r_cur, rw, rb);
                    } else if (tg == 1u) {
                        r_cur[0] = rw[0]; r_cur[1] = rw[1]; r_cur[2] = rw[2];
                        for (size_t i = 3; i < rb; i++) r_cur[i] = (uint8_t)(rw[i] + r_cur[i - 3]);
                    } else if (tg == 2u) {
                        for (size_t i = 0; i < rb; i++) r_cur[i] = (uint8_t)(rw[i] + r_prv[i]);
                    } else if (tg == 3u) {
                        for (size_t i = 0; i < 3; i++) r_cur[i] = (uint8_t)(rw[i] + (r_prv[i] >> 1));
                        for (size_t i = 3; i < rb; i++) r_cur[i] = (uint8_t)(rw[i] + (((int)r_cur[i - 3] + (int)r_prv[i]) >> 1));
                    } else {
                        for (size_t i = 0; i < 3; i++) r_cur[i] = (uint8_t)(rw[i] + r_prv[i]);
                        for (size_t i = 3; i < rb; i++) r_cur[i] = (uint8_t)(rw[i] + paeth_pred_u8(r_cur[i - 3], r_prv[i], r_prv[i - 3]));
                    }
                    uint8_t *tmp_r = r_prv; r_prv = r_cur; r_cur = tmp_r;
                    int by = (int)((y_row * (long)box_h) / h_img);
                    if ((unsigned)by < (unsigned)box_h) {
                        uint64_t *arow = b_acc + (size_t)by * (size_t)box_w * 3u;
                        uint32_t *crow = b_cnt + (size_t)by * (size_t)box_w;
                        for (int s = 0; s < ns; s++) {
                            int bx = px_lut[s];
                            const uint8_t *sp = r_prv + rx_off[s];
                            arow[bx * 3 + 0] += sp[0];
                            arow[bx * 3 + 1] += sp[1];
                            arow[bx * 3 + 2] += sp[2];
                            crow[bx]++;
                        }
                    }
                    pos += st_p;
                    y_row++;
                }
                Carry = avail - pos;
                if (Carry > 0) memmove(r_raw, r_raw + pos, Carry);
                if (zrc == Z_STREAM_END || (zrc != Z_OK && avail == 0)) break;
            }
            inflateEnd(&zs);
            for (int by = 0; by < box_h; by++) {
                uint8_t *dst_row = lienzo->rgb24 + (size_t)(iy0 + by) * (size_t)w_out * 3u;
                const uint64_t *arow = b_acc + (size_t)by * (size_t)box_w * 3u;
                const uint32_t *crow = b_cnt + (size_t)by * (size_t)box_w;
                for (int bx = 0; bx < box_w; bx++) {
                    uint32_t c = crow[bx];
                    if (c > 0) {
                        dst_row[(ix0 + bx) * 3 + 0] = (uint8_t)((arow[bx * 3 + 0] + (c >> 1)) / c);
                        dst_row[(ix0 + bx) * 3 + 1] = (uint8_t)((arow[bx * 3 + 1] + (c >> 1)) / c);
                        dst_row[(ix0 + bx) * 3 + 2] = (uint8_t)((arow[bx * 3 + 2] + (c >> 1)) / c);
                    }
                }
            }
        }
        free(r_raw); free(r_cur); free(r_prv); free(b_acc); free(b_cnt);
        free(rx_off); free(px_lut); free(grid_samples);
        for (int k = 0; k < n_post; k++) {
            int rx0 = (int)llround((post_rects[k][0] / pt_w) * w_out), rx1 = (int)llround(((post_rects[k][0] + post_rects[k][2]) / pt_w) * w_out);
            int ry0 = (int)llround(((pt_h - post_rects[k][1] - post_rects[k][3]) / pt_h) * h_out), ry1 = (int)llround(((pt_h - post_rects[k][1]) / pt_h) * h_out);
            if (rx0 < 0) rx0 = 0;
            if (ry0 < 0) ry0 = 0;
            if (rx1 > w_out) rx1 = w_out;
            if (ry1 > h_out) ry1 = h_out;
            uint8_t r8 = (uint8_t)llround(post_rects[k][4]*255.0f), g8 = (uint8_t)llround(post_rects[k][5]*255.0f), b8 = (uint8_t)llround(post_rects[k][6]*255.0f);
            for (int py = ry0; py < ry1; py++) {
                uint8_t *row = lienzo->rgb24 + (size_t)py * (size_t)w_out * 3u;
                for (int px = rx0; px < rx1; px++) { row[px*3+0] = r8; row[px*3+1] = g8; row[px*3+2] = b8; }
            }
        }
        return 0;
    }
    return 0;
}
typedef struct thp_dash_rect_top {
    int valid;
    double x0, y0, x1, y1, lw, d_on, d_off, d_ph;
    float sr, sg, sb;
} thp_dash_rect_top;

typedef struct thp_cs_grid_slice {
    const uint8_t *ini;
    const uint8_t *fin;
    int w, h;
    double esc;
    double pm[6];
    float *acc_r, *acc_g, *acc_b;
    uint8_t *tocado;
    thp_dash_rect_top top_rect;
} thp_cs_grid_slice;

static void *thp_cs_grid_slice_worker(void *arg) {
    thp_cs_grid_slice *t = (thp_cs_grid_slice *)arg;
    const int w = t->w, h = t->h;
    const double esc = t->esc;
    const double ma = t->pm[0], mb = t->pm[1], mc = t->pm[2], md = t->pm[3], me = t->pm[4], mf = t->pm[5];
    const double m_sc = hypot(ma, mb);
    float *acc_r = t->acc_r, *acc_g = t->acc_g, *acc_b = t->acc_b;
    uint8_t *toc = t->tocado;

    const uint8_t *p = t->ini, *fin = t->fin;
    double nums[32]; int n_num = 0;
    float fr = 0.0f, fg = 0.0f, fb = 0.0f;
    float sr = 0.0f, sg = 0.0f, sb = 0.0f;
    const double w_pt = (esc > 1e-12) ? ((double)w / esc) : 1000.0;
    double lw = 1.0, min_x = 1e30, max_x = -1e30, min_y = 1e30, max_y = -1e30;
    double d_on = 0.0, d_off = 0.0, d_ph = 0.0, arr_tmp[4] = {0,0,0,0};
    int n_arr = 0, in_arr = 0, pts = 0;
    t->top_rect.valid = 0;

    while (p < fin) {
        p = avanzar_ws_vg(p, fin);
        if (p >= fin) break;
        if (*p == 0x2F) { p++; while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x5B && *p != 0x5D && *p != 0x28) p++; continue; }
        if (*p == 0x5B) { in_arr = 1; n_arr = 0; p++; continue; }
        if (*p == 0x5D) { in_arr = 0; p++; continue; }
        if (*p == 0x28) {
            const uint8_t *s0 = p + 1;
            while (p < fin && *p != 0x29) p++;
            size_t sl = (size_t)(p - s0);
            if (p < fin) p++;
            if (n_num >= 3 && sl > 0) {
                double fs_px = nums[n_num-3] * m_sc * esc;
                double rx_t = nums[n_num-2], ry_t = nums[n_num-1];
                double wx_t = ma * rx_t + mc * ry_t + me, wy_t = mb * rx_t + md * ry_t + mf;
                double tx_px = wx_t * esc;
                double ty_px = (double)h - wy_t * esc;
                double w_txt = (double)sl * fs_px * 0.52, h_txt = fs_px * 0.72;
                int px = (int)(tx_px + 0.5 * w_txt), py = (int)(ty_px - 0.5 * h_txt);
                if ((unsigned)px < (unsigned)w && (unsigned)py < (unsigned)h) {
                    float a = (float)fmin(1.0, w_txt * h_txt * 0.48);
                    int idx = py * w + px;
                    acc_r[idx] = acc_r[idx] * (1.0f - a) + fr * a;
                    acc_g[idx] = acc_g[idx] * (1.0f - a) + fg * a;
                    acc_b[idx] = acc_b[idx] * (1.0f - a) + fb * a;
                    toc[idx] = 1u;
                }
            }
            n_num = 0;
            continue;
        }
        double val = 0.0;
        if (leer_num_vg(&p, fin, &val)) {
            if (in_arr) { if (n_arr < 4) arr_tmp[n_arr++] = val; } else if (n_num < 32) nums[n_num++] = val;
            continue;
        }
        const uint8_t *t0 = p;
        while (p < fin && *p > 0x20 && *p != 0x25 && *p != 0x28 && *p != 0x29 && *p != 0x2F && *p != 0x5B && *p != 0x5D) p++;
        size_t tl = (size_t)(p - t0);
        if (tl == 0) { if (p < fin) p++; continue; }

        if (tl == 1 && *t0 == 0x64) {
            if (n_arr >= 2 && n_num >= 1) { d_on = arr_tmp[0]; d_off = arr_tmp[1]; d_ph = nums[n_num-1]; } else { d_on = d_off = d_ph = 0.0; }
            n_num = 0; n_arr = 0;
        } else if (((tl == 2 && (memcmp(t0, "rg", 2) == 0 || memcmp(t0, "sc", 2) == 0)) || (tl == 3 && memcmp(t0, "scn", 3) == 0)) && n_num >= 3) {
            fr = (float)nums[n_num-3]; fg = (float)nums[n_num-2]; fb = (float)nums[n_num-1];
            n_num = 0;
        } else if (((tl == 2 && (memcmp(t0, "RG", 2) == 0 || memcmp(t0, "SC", 2) == 0)) || (tl == 3 && memcmp(t0, "SCN", 3) == 0)) && n_num >= 3) {
            sr = (float)nums[n_num-3]; sg = (float)nums[n_num-2]; sb = (float)nums[n_num-1];
            n_num = 0;
        } else if (tl == 1 && *t0 == 0x77 && n_num >= 1) {
            lw = nums[n_num-1]; n_num = 0;
        } else if (tl == 1 && *t0 == 0x6D && n_num >= 2) {
            double x = nums[n_num-2], y = nums[n_num-1];
            min_x = max_x = x; min_y = max_y = y; pts = 1; n_num = 0;
        } else if (tl == 1 && (*t0 == 0x6C || *t0 == 0x63 || *t0 == 0x76 || *t0 == 0x79) && n_num >= 2) {
            for (int k = 0; k + 1 < n_num; k += 2) {
                double x = nums[k], y = nums[k+1];
                if (x < min_x) min_x = x;
                if (x > max_x) max_x = x;
                if (y < min_y) min_y = y;
                if (y > max_y) max_y = y;
                pts++;
            }
            n_num = 0;
        } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
            double rx = nums[n_num-4], ry = nums[n_num-3], rw = nums[n_num-2], rh = nums[n_num-1];
            min_x = rx; max_x = rx + rw; min_y = ry; max_y = ry + rh; pts = 4; n_num = 0;
            if (rw > 0.0 && rw < w_pt * 0.92) {
                double cx_p = rx + 0.5 * rw, cy_p = ry + 0.5 * rh;
                double wx = ma * cx_p + mc * cy_p + me, wy = mb * cx_p + md * cy_p + mf;
                int px = (int)(wx * esc);
                int py = (int)((double)h - wy * esc);
                if ((unsigned)px < (unsigned)w && (unsigned)py < (unsigned)h) {
                    float a = (float)fmin(1.0, 2.0 * (rw + rh) * m_sc * esc * lw * m_sc * esc * 1.45);
                    int idx = py * w + px;
                    acc_r[idx] = acc_r[idx] * (1.0f - a) + sr * a;
                    acc_g[idx] = acc_g[idx] * (1.0f - a) + sg * a;
                    acc_b[idx] = acc_b[idx] * (1.0f - a) + sb * a;
                    toc[idx] = 1u;
                }
                pts = 0;
            }
        } else if (tl == 1 && (*t0 == 0x66 || *t0 == 0x46) && pts >= 3) {
            double bw = (max_x - min_x) * m_sc * esc, bh = (max_y - min_y) * m_sc * esc;
            if (bw < (double)w * 0.5) {
                double cx_p = 0.5 * (min_x + max_x), cy_p = 0.5 * (min_y + max_y);
                double wx = ma * cx_p + mc * cy_p + me, wy = mb * cx_p + md * cy_p + mf;
                int px = (int)(wx * esc), py = (int)((double)h - wy * esc);
                if ((unsigned)px < (unsigned)w && (unsigned)py < (unsigned)h) {
                    float a = (float)fmin(1.0, bw * bh * 1.25);
                    int idx = py * w + px;
                    acc_r[idx] = acc_r[idx] * (1.0f - a) + fr * a;
                    acc_g[idx] = acc_g[idx] * (1.0f - a) + fg * a;
                    acc_b[idx] = acc_b[idx] * (1.0f - a) + fb * a;
                    toc[idx] = 1u;
                }
            }
            pts = 0; n_num = 0;
        } else if (tl == 1 && (*t0 == 0x53 || *t0 == 0x73) && pts >= 2) {
            if (!t->top_rect.valid && (max_x - min_x) > w_pt * 0.80 && d_on > 50.0) {
                t->top_rect = (thp_dash_rect_top){1, min_x, min_y, max_x, max_y, lw, d_on, d_off, d_ph, sr, sg, sb};
                pts = 0; n_num = 0; continue;
            }
            double perim = 2.0 * ((max_x - min_x) + (max_y - min_y)) * m_sc * esc;
            double cov = fmin(1.0, perim * lw * m_sc * esc * 1.42);
            double cx_p = 0.5 * (min_x + max_x), cy_p = 0.5 * (min_y + max_y);
            double wx = ma * cx_p + mc * cy_p + me, wy = mb * cx_p + md * cy_p + mf;
            int px = (int)(wx * esc);
            int py = (int)((double)h - wy * esc);
            if ((unsigned)px < (unsigned)w && (unsigned)py < (unsigned)h) {
                float a = (float)cov;
                int idx = py * w + px;
                acc_r[idx] = acc_r[idx] * (1.0f - a) + sr * a;
                acc_g[idx] = acc_g[idx] * (1.0f - a) + sg * a;
                acc_b[idx] = acc_b[idx] * (1.0f - a) + sb * a;
                toc[idx] = 1u;
            }
            pts = 0; n_num = 0;
        } else if (tl != 1 || *t0 != 0x68) {
            n_num = 0;
        }
    }
    return NULL;
}

typedef struct thp_zcap_layer {
    float r, g, b;
    int cap;
    double vx0, vy0, vx1, vy1, rad;
    int gx0, gy0, gw, gh, step;
    uint8_t *grid;
} thp_zcap_layer;

typedef struct thp_zcap_ctx {
    const thp_zcap_layer *zones;
    int n_zones, w, h;
    double esc_pt, ctm_s, ctm_ty;
    uint8_t *rgb24;
    int fila_at;
} thp_zcap_ctx;

static void *thp_zcap_row_worker(void *arg) {
    thp_zcap_ctx *c = (thp_zcap_ctx *)arg;
    const int w = c->w, h = c->h, nz = c->n_zones;
    const double esc_pt = c->esc_pt, ctm_s = c->ctm_s, ctm_ty = c->ctm_ty;
    static const double k4[4] = {0.125, 0.375, 0.625, 0.875};
    while (1) {
        int fy = __sync_fetch_and_add(&c->fila_at, 4);
        if (fy >= h) break;
        int fy_end = (fy + 4 < h) ? (fy + 4) : h;
        for (int py = fy; py < fy_end; py++) {
            uint8_t *dst = c->rgb24 + (size_t)py * (size_t)w * 3u;
            double sy_arr[4];
            for (int syi = 0; syi < 4; syi++) sy_arr[syi] = (((double)h - ((double)py + k4[syi])) / esc_pt - ctm_ty) / ctm_s;
            for (int px = 0; px < w; px++) {
                float ar = 0.0f, ag = 0.0f, ab = 0.0f;
                for (int syi = 0; syi < 4; syi++) {
                    double Y = sy_arr[syi];
                    for (int sxi = 0; sxi < 4; sxi++) {
                        double X = (((double)px + k4[sxi]) / esc_pt) / ctm_s;
                        float cr = 1.0f, cg = 1.0f, cb = 1.0f;
                        for (int z = nz - 1; z >= 0; z--) {
                            const thp_zcap_layer *zn = &c->zones[z];
                            if (zn->cap != 1 || !zn->grid) continue;
                            if (X < zn->vx0 || X > zn->vx1 || Y < zn->vy0 || Y > zn->vy1) continue;
                            double r = zn->rad, r2 = r * r;
                            int st = zn->step;
                            if (X < (double)(zn->gx0 * st) - r || X > (double)((zn->gx0 + zn->gw) * st) + r) continue;
                            if (Y < (double)(zn->gy0 * st) - r || Y > (double)((zn->gy0 + zn->gh) * st) + r) continue;
                            int ixb = (int)floor(X / (double)st), iyb = (int)floor(Y / (double)st), hit = 0;
                            for (int dj = -3; dj <= 3 && !hit; dj++) {
                                int gyi = iyb + dj - zn->gy0;
                                if ((unsigned)gyi >= (unsigned)zn->gh) continue;
                                double dy = Y - (double)((iyb + dj) * st), dy2 = dy * dy;
                                if (dy2 > r2) continue;
                                const uint8_t *grow = zn->grid + (size_t)gyi * (size_t)zn->gw;
                                for (int di = -3; di <= 3; di++) {
                                    int gxi = ixb + di - zn->gx0;
                                    if ((unsigned)gxi >= (unsigned)zn->gw || !grow[gxi]) continue;
                                    double dx = X - (double)((ixb + di) * st);
                                    if (dx * dx + dy2 <= r2) { hit = 1; break; }
                                }
                            }
                            if (hit) { cr = zn->r; cg = zn->g; cb = zn->b; break; }
                        }
                        ar += cr; ag += cg; ab += cb;
                    }
                }
                dst[px*3+0] = (uint8_t)(ar * (255.0f/16.0f) + 0.5f);
                dst[px*3+1] = (uint8_t)(ag * (255.0f/16.0f) + 0.5f);
                dst[px*3+2] = (uint8_t)(ab * (255.0f/16.0f) + 0.5f);
            }
        }
    }
    return NULL;
}

static inline void marcar_punto_zcap(
    thp_zcap_layer *zones, int *nz, thp_zcap_layer **active_z, int *state_dirty, int det_st,
    double px_c, double py_c, double cur_vx0, double cur_vy0, double cur_vx1, double cur_vy1,
    float cur_r, float cur_g, float cur_b, double cur_rad, int cur_cap)
{
    if (*state_dirty) {
        *state_dirty = 0;
        if (*nz < 16) {
            thp_zcap_layer *az = &zones[(*nz)++];
            *active_z = az;
            az->vx0 = cur_vx0; az->vy0 = cur_vy0; az->vx1 = cur_vx1; az->vy1 = cur_vy1;
            az->r = cur_r; az->g = cur_g; az->b = cur_b;
            az->rad = cur_rad; az->cap = cur_cap;
            int st = (det_st > 2) ? det_st : 1;
            az->step = st;
            int gx0 = (int)floor(cur_vx0 / st) - 2, gx1 = (int)ceil(cur_vx1 / st) + 2;
            int gy0 = (int)floor(cur_vy0 / st) - 2, gy1 = (int)ceil(cur_vy1 / st) + 2;
            int gw = gx1 - gx0 + 1, gh = gy1 - gy0 + 1;
            az->gx0 = gx0; az->gy0 = gy0; az->gw = gw; az->gh = gh;
            if (cur_cap == 1 && gw > 0 && gh > 0 && gw < 65536 && gh < 65536) {
                az->grid = (uint8_t *)calloc((size_t)gw * (size_t)gh, 1u);
            }
        }
    }
    thp_zcap_layer *az = *active_z;
    if (az && az->cap == 1 && az->grid) {
        int ix = (int)llround(px_c / (double)az->step) - az->gx0;
        int iy = (int)llround(py_c / (double)az->step) - az->gy0;
        if ((unsigned)ix < (unsigned)az->gw && (unsigned)iy < (unsigned)az->gh) {
            az->grid[(size_t)iy * (size_t)az->gw + (size_t)ix] = 1u;
        }
    }
}

static int thp_cs_exec_zero_len_caps(const uint8_t *flujo, size_t tam, double escala_px, thp_lienzo_rgb *lienzo) {
    const uint8_t *p = flujo, *fin = flujo + tam;
    double nums[16], ctm_s = 1.0, ctm_ty = 0.0;
    int n_num = 0, nz = 0;
    thp_zcap_layer zones[16];
    memset(zones, 0, sizeof(zones));

    double cur_vx0 = 0.0, cur_vy0 = 0.0, cur_vx1 = 0.0, cur_vy1 = 0.0, cur_rad = 9.0;
    float cur_r = 0.0f, cur_g = 0.0f, cur_b = 0.0f;
    int cur_cap = 1, state_dirty = 1;
    double clip_xmin = 1e30, clip_xmax = -1e30, clip_ymin = 1e30, clip_ymax = -1e30;
    int clip_pts = 0;
    double last_mx = -1e30, last_my = -1e30, last_lx = -1e30, last_ly = -1e30;
    int has_m = 0;
    thp_zcap_layer *active_z = NULL;

    while (p < fin) {
        p = avanzar_ws_vg(p, fin);
        if (p >= fin) break;
        if (*p == 0x2F) {
            p++;
            while (p < fin && *p > 0x20 && *p != 0x2F && *p != 0x5B && *p != 0x5D) p++;
            continue;
        }
        double v = 0.0;
        if (leer_num_vg(&p, fin, &v)) {
            if (n_num < 16) nums[n_num++] = v;
            continue;
        }
        const uint8_t *op = p;
        while (p < fin && *p > 0x20 && *p != 0x2F) p++;
        size_t ol = (size_t)(p - op);
        if (ol == 2 && memcmp(op, "cm", 2) == 0 && n_num >= 6) {
            double a = nums[n_num-6], f = nums[n_num-1];
            ctm_ty += ctm_s * f; ctm_s *= a; n_num = 0;
        } else if (((ol == 2 && (memcmp(op, "RG", 2) == 0 || memcmp(op, "rg", 2) == 0 || memcmp(op, "SC", 2) == 0 || memcmp(op, "sc", 2) == 0)) || (ol == 3 && (memcmp(op, "SCN", 3) == 0 || memcmp(op, "scn", 3) == 0))) && n_num >= 3) {
            float nr = (float)nums[n_num-3], ng = (float)nums[n_num-2], nb = (float)nums[n_num-1];
            if (fabsf(nr - cur_r) > 1e-4f || fabsf(ng - cur_g) > 1e-4f || fabsf(nb - cur_b) > 1e-4f) {
                cur_r = nr; cur_g = ng; cur_b = nb; state_dirty = 1;
            }
            n_num = 0;
        } else if (ol == 1 && *op == 0x77 && n_num >= 1) {
            cur_rad = 0.5 * nums[n_num-1]; n_num = 0;
        } else if (ol == 1 && *op == 0x4A && n_num >= 1) {
            int ncap = (int)llround(nums[n_num-1]);
            if (ncap != cur_cap) { cur_cap = ncap; state_dirty = 1; }
            n_num = 0;
        } else if ((ol == 1 || ol == 2) && *op == 0x57) {
            if (clip_pts >= 3 && (clip_xmax - clip_xmin) > 50.0) {
                cur_vx0 = clip_xmin; cur_vx1 = clip_xmax; cur_vy0 = clip_ymin; cur_vy1 = clip_ymax;
                state_dirty = 1;
            }
            clip_pts = 0; clip_xmin = 1e30; clip_xmax = -1e30; clip_ymin = 1e30; clip_ymax = -1e30;
            has_m = 0; n_num = 0;
        } else if (ol == 1 && *op == 0x6D && n_num >= 2) {
            last_mx = nums[n_num-2]; last_my = nums[n_num-1]; has_m = 1;
            clip_xmin = clip_xmax = last_mx; clip_ymin = clip_ymax = last_my; clip_pts = 1;
            n_num = 0;
        } else if (ol == 1 && (*op == 0x6C || *op == 0x63 || *op == 0x76 || *op == 0x79) && n_num >= 2) {
            double lx = nums[n_num-2], ly = nums[n_num-1];
            last_lx = lx; last_ly = ly;
            if (lx < clip_xmin) clip_xmin = lx;
            if (lx > clip_xmax) clip_xmax = lx;
            if (ly < clip_ymin) clip_ymin = ly;
            if (ly > clip_ymax) clip_ymax = ly;
            clip_pts++;
            n_num = 0;
        } else if (ol == 2 && memcmp(op, "re", 2) == 0 && n_num >= 4) {
            double rx = nums[n_num-4], ry = nums[n_num-3], rw = nums[n_num-2], rh = nums[n_num-1];
            if (rw < 0) { rx += rw; rw = -rw; }
            if (rh < 0) { ry += rh; rh = -rh; }
            clip_xmin = rx; clip_xmax = rx + rw; clip_ymin = ry; clip_ymax = ry + rh;
            clip_pts = 4; n_num = 0;
        } else if (ol == 1 && (*op == 0x53 || *op == 0x73)) {
            if (has_m && clip_pts == 2 && fabs(last_lx - last_mx) <= 2.5 && fabs(last_ly - last_my) <= 2.5) {
                int det_st = active_z ? active_z->step : 0;
                if (state_dirty || det_st <= 1) {
                    const uint8_t *sp_s = p;
                    for (int k_s = 0; k_s < 24 && sp_s < fin; k_s++) {
                        sp_s = avanzar_ws_vg(sp_s, fin);
                        double nx = 0.0, ny = 0.0;
                        if (leer_num_vg(&sp_s, fin, &nx) && leer_num_vg(&sp_s, fin, &ny)) {
                            int d_x = (int)llround(fabs(nx - last_mx));
                            if (d_x > 3 && d_x < 500) { det_st = d_x; break; }
                        } else { while (sp_s < fin && *sp_s > 0x20) sp_s++; }
                    }
                }
                double h_st = (det_st > 2) ? (0.5 * (double)det_st) : 1.0;
                double px_c = (fabs(last_lx - last_mx) < 1e-4) ? last_mx : ((fabs(fmod(last_mx, h_st)) < 1e-3) ? last_mx : last_lx);
                double py_c = (fabs(last_ly - last_my) < 1e-4) ? last_my : ((fabs(fmod(last_my, h_st)) < 1e-3) ? last_my : last_ly);
                marcar_punto_zcap(zones, &nz, &active_z, &state_dirty, det_st, px_c, py_c, cur_vx0, cur_vy0, cur_vx1, cur_vy1, cur_r, cur_g, cur_b, cur_rad, cur_cap);
            }
            has_m = 0; clip_pts = 0; n_num = 0;
        } else if ((ol == 1 && (*op == 0x66 || *op == 0x46)) || (ol == 2 && memcmp(op, "f*", 2) == 0)) {
            if (clip_pts >= 3 && (clip_xmax - clip_xmin) <= 40.0 && (clip_ymax - clip_ymin) <= 40.0) {
                int det_st = active_z ? active_z->step : 1;
                double px_c = 0.5 * (clip_xmin + clip_xmax), py_c = 0.5 * (clip_ymin + clip_ymax);
                marcar_punto_zcap(zones, &nz, &active_z, &state_dirty, det_st, px_c, py_c, cur_vx0, cur_vy0, cur_vx1, cur_vy1, cur_r, cur_g, cur_b, cur_rad, 1);
            }
            has_m = 0; clip_pts = 0; n_num = 0;
        } else if (ol != 1 || *op != 0x68) {
            n_num = 0;
        }
    }

    thp_zcap_ctx ctx = {zones, nz, lienzo->ancho_px, lienzo->alto_px, escala_px, ctm_s, ctm_ty, lienzo->rgb24, 0};
    long n_cpus = sysconf(_SC_NPROCESSORS_ONLN);
    int nh = (n_cpus >= 1 && n_cpus <= 16) ? (int)n_cpus : 4;
    pthread_t ths[16];
    for (int i = 1; i < nh; i++) pthread_create(&ths[i], NULL, thp_zcap_row_worker, &ctx);
    thp_zcap_row_worker(&ctx);
    for (int i = 1; i < nh; i++) pthread_join(ths[i], NULL);
    for (int i = 0; i < nz; i++) free(zones[i].grid);
    return 0;
}

static inline uint16_t rd_u16_be(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static inline int16_t  rd_s16_be(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static inline uint32_t rd_u32_be(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3]; }

typedef struct {
    const uint8_t *sfnt; size_t len;
    uint32_t off_head, off_hhea, off_hmtx, off_loca, off_glyf;
    uint16_t upem, n_hmetrics, n_glyphs;
    int loca_long;
} thp_ttf_view;

static int thp_ttf_init(thp_ttf_view *v, const uint8_t *buf, size_t len) {
    memset(v, 0, sizeof(*v));
    if (!buf || len < 64) return -1;
    v->sfnt = buf; v->len = len;
    uint16_t num_t = rd_u16_be(buf + 4);
    if (12u + (size_t)num_t * 16u > len) return -1;
    for (uint16_t i = 0; i < num_t; i++) {
        const uint8_t *rec = buf + 12 + i * 16;
        uint32_t off = rd_u32_be(rec + 8), tlen = rd_u32_be(rec + 12);
        if ((size_t)off + (size_t)tlen > len) continue;
        if (memcmp(rec, "head", 4) == 0) v->off_head = off;
        else if (memcmp(rec, "hhea", 4) == 0) v->off_hhea = off;
        else if (memcmp(rec, "hmtx", 4) == 0) v->off_hmtx = off;
        else if (memcmp(rec, "loca", 4) == 0) v->off_loca = off;
        else if (memcmp(rec, "glyf", 4) == 0) v->off_glyf = off;
        else if (memcmp(rec, "maxp", 4) == 0 && tlen >= 6) v->n_glyphs = rd_u16_be(buf + off + 4);
    }
    if (!v->off_head || !v->off_hmtx || !v->off_loca || !v->off_glyf) return -1;
    v->upem = rd_u16_be(buf + v->off_head + 18);
    v->loca_long = (rd_s16_be(buf + v->off_head + 50) == 1);
    v->n_hmetrics = v->off_hhea ? rd_u16_be(buf + v->off_hhea + 34) : 1;
    return 0;
}

static uint16_t thp_ttf_adv(const thp_ttf_view *v, int gid) {
    int k = (gid < (int)v->n_hmetrics) ? gid : ((int)v->n_hmetrics - 1);
    if (k < 0) k = 0;
    size_t pos = (size_t)v->off_hmtx + (size_t)k * 4u;
    return (pos + 2 <= v->len) ? rd_u16_be(v->sfnt + pos) : (uint16_t)1000u;
}

typedef struct {
    int n_conts;
    int cont_start[64];
    int cont_len[64];
    int total_pts;
    double px[4096], py[4096];
    int16_t ymin, ymax;
} thp_ttf_poly;

static const uint8_t *thp_ttf_glyph_slice(const thp_ttf_view *v, int gid, size_t *g_len) {
    *g_len = 0;
    if (gid < 0 || gid >= (int)v->n_glyphs) return NULL;
    uint32_t a = 0, b = 0;
    if (v->loca_long) {
        size_t p = (size_t)v->off_loca + (size_t)gid * 4u;
        if (p + 8 > v->len) return NULL;
        a = rd_u32_be(v->sfnt + p); b = rd_u32_be(v->sfnt + p + 4);
    } else {
        size_t p = (size_t)v->off_loca + (size_t)gid * 2u;
        if (p + 4 > v->len) return NULL;
        a = (uint32_t)rd_u16_be(v->sfnt + p) * 2u; b = (uint32_t)rd_u16_be(v->sfnt + p + 2) * 2u;
    }
    if (b <= a || (size_t)v->off_glyf + (size_t)b > v->len) return NULL;
    *g_len = (size_t)(b - a);
    return v->sfnt + v->off_glyf + a;
}

static void thp_ttf_append_glyph(const thp_ttf_view *v, int gid, int steps, double ma, double mb, double mc, double md, double mdx, double mdy, thp_ttf_poly *out, int depth) {
    if (depth > 6) return;
    size_t glen = 0;
    const uint8_t *g = thp_ttf_glyph_slice(v, gid, &glen);
    if (!g || glen < 10) return;
    int16_t nc = rd_s16_be(g);
    if (depth == 0) { out->ymin = rd_s16_be(g + 4); out->ymax = rd_s16_be(g + 8); }
    if (nc < 0) {
        size_t p = 10;
        while (p + 4 <= glen) {
            uint16_t fl = rd_u16_be(g + p), comp = rd_u16_be(g + p + 2); p += 4;
            double dx = 0, dy = 0;
            if (fl & 1) { if (p + 4 > glen) break; dx = rd_s16_be(g + p); dy = rd_s16_be(g + p + 2); p += 4; }
            else { if (p + 2 > glen) break; dx = (int8_t)g[p]; dy = (int8_t)g[p + 1]; p += 2; }
            double ca = 1.0, cb = 0.0, cc = 0.0, cd = 1.0;
            if (fl & 8) { if (p + 2 > glen) break; ca = cd = rd_s16_be(g + p) / 16384.0; p += 2; }
            else if (fl & 0x40) { if (p + 4 > glen) break; ca = rd_s16_be(g + p) / 16384.0; cd = rd_s16_be(g + p + 2) / 16384.0; p += 4; }
            else if (fl & 0x80) { if (p + 8 > glen) break; ca = rd_s16_be(g + p)/16384.0; cb = rd_s16_be(g + p + 2)/16384.0; cc = rd_s16_be(g + p + 4)/16384.0; cd = rd_s16_be(g + p + 6)/16384.0; p += 8; }
            if (!(fl & 2)) { dx = 0; dy = 0; }
            double na = ma * ca + mc * cb, nb = mb * ca + md * cb;
            double nc_m = ma * cc + mc * cd, nd = mb * cc + md * cd;
            double ndx = ma * dx + mc * dy + mdx, ndy = mb * dx + md * dy + mdy;
            thp_ttf_append_glyph(v, (int)comp, steps, na, nb, nc_m, nd, ndx, ndy, out, depth + 1);
            if (!(fl & 0x20)) break;
        }
        return;
    }
    if (nc == 0 || 10u + (size_t)nc * 2u + 2u > glen) return;
    uint16_t fins[64];
    if (nc > 64) nc = 64;
    for (int i = 0; i < nc; i++) fins[i] = rd_u16_be(g + 10 + i * 2);
    size_t p = 10u + (size_t)nc * 2u;
    uint16_t ins_len = rd_u16_be(g + p); p += 2u + ins_len;
    int npt = (int)fins[nc - 1] + 1;
    if (npt <= 0 || npt > 1024 || p > glen) return;
    uint8_t flags[1024]; int nf = 0;
    while (nf < npt && p < glen) {
        uint8_t f = g[p++]; flags[nf++] = f;
        if ((f & 8) && p < glen) {
            uint8_t rep = g[p++];
            while (rep-- > 0 && nf < npt) flags[nf++] = f;
        }
    }
    int16_t xs[1024], ys[1024]; int16_t cur = 0;
    for (int i = 0; i < npt; i++) {
        uint8_t f = flags[i];
        if (f & 2) { if (p < glen) { int d = g[p++]; cur = (int16_t)(cur + ((f & 16) ? d : -d)); } }
        else if (!(f & 16)) { if (p + 2 <= glen) { cur = (int16_t)(cur + rd_s16_be(g + p)); p += 2; } }
        xs[i] = cur;
    }
    cur = 0;
    for (int i = 0; i < npt; i++) {
        uint8_t f = flags[i];
        if (f & 4) { if (p < glen) { int d = g[p++]; cur = (int16_t)(cur + ((f & 32) ? d : -d)); } }
        else if (!(f & 32)) { if (p + 2 <= glen) { cur = (int16_t)(cur + rd_s16_be(g + p)); p += 2; } }
        ys[i] = cur;
    }
    int ini = 0;
    for (int c = 0; c < nc && out->n_conts < 64; c++) {
        int fin = (int)fins[c];
        int cnt = fin - ini + 1;
        if (cnt <= 0) { ini = fin + 1; continue; }
        double rx[512], ry[512]; uint8_t ron[512];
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
        int c_start = out->total_pts;
        if (c_start < 4090) {
            out->px[out->total_pts] = ma * rx[0] + mc * ry[0] + mdx;
            out->py[out->total_pts] = mb * rx[0] + md * ry[0] + mdy;
            out->total_pts++;
        }
        int i = 1;
        while (i <= m_pts && out->total_pts + steps < 4090) {
            double x = rx[i], y = ry[i];
            if (ron[i]) {
                out->px[out->total_pts] = ma * x + mc * y + mdx;
                out->py[out->total_pts] = mb * x + md * y + mdy;
                out->total_pts++; i++;
            } else {
                double nx = (i + 1 <= m_pts) ? rx[i + 1] : rx[0];
                double ny = (i + 1 <= m_pts) ? ry[i + 1] : ry[0];
                int non = (i + 1 <= m_pts) ? ron[i + 1] : ron[0];
                double fx = non ? nx : 0.5 * (x + nx);
                double fy = non ? ny : 0.5 * (y + ny);
                double p0x = out->px[out->total_pts - 1], p0y = out->py[out->total_pts - 1];
                double cx_t = ma * x + mc * y + mdx, cy_t = mb * x + md * y + mdy;
                double fx_t = ma * fx + mc * fy + mdx, fy_t = mb * fx + md * fy + mdy;
                for (int s = 1; s <= steps; s++) {
                    double t = (double)s / (double)steps, u = 1.0 - t;
                    out->px[out->total_pts] = u * u * p0x + 2.0 * u * t * cx_t + t * t * fx_t;
                    out->py[out->total_pts] = u * u * p0y + 2.0 * u * t * cy_t + t * t * fy_t;
                    out->total_pts++;
                }
                i += non ? 2 : 1;
            }
        }
        int c_len = out->total_pts - c_start;
        if (c_len >= 3) {
            out->cont_start[out->n_conts] = c_start;
            out->cont_len[out->n_conts] = c_len;
            out->n_conts++;
        }
        ini = fin + 1;
    }
}

static double thp_ttf_area(const thp_ttf_view *v, int gid) {
    thp_ttf_poly poly; memset(&poly, 0, sizeof(poly));
    thp_ttf_append_glyph(v, gid, 16, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, &poly, 0);
    double sum = 0.0;
    for (int c = 0; c < poly.n_conts; c++) {
        int s0 = poly.cont_start[c], ln = poly.cont_len[c];
        for (int i = 0; i < ln; i++) {
            int j = (i + 1 < ln) ? (i + 1) : 0;
            sum += 0.5 * (poly.px[s0 + i] * poly.py[s0 + j] - poly.py[s0 + i] * poly.px[s0 + j]);
        }
    }
    return fabs(sum);
}

static void thp_render_cid_truetype_overlay(const thp_documento *doc, const uint8_t *flujo, size_t tam, double esc, thp_lienzo_rgb *lienzo) {
    if (!doc || !flujo || tam < 256) return;
    uint8_t *ff_buf = NULL; size_t ff_len = 0;
    for (int oid = 1; oid < 32; oid++) {
        thp_vista vo = thp_resolver_objeto(doc, oid);
        if (vo.ptr && thp_buscar_clave(vo, "/FontFile2")) {
            int id_ff = thp_leer_ref_clave(vo, "/FontFile2");
            if (id_ff > 0) { ff_buf = thp_extraer_flujo_objeto(doc, id_ff, &ff_len, NULL); if (ff_buf) break; }
        }
    }
    if (!ff_buf) return;
    thp_ttf_view ttf;
    if (thp_ttf_init(&ttf, ff_buf, ff_len) != 0) { free(ff_buf); return; }

    size_t tail_off = (tam > 1048576u) ? (tam - 1048576u) : 0u;
    const uint8_t *p = flujo + tail_off, *fin = flujo + tam;
    const uint8_t *p_tl = (const uint8_t *)memmem(p, (size_t)(fin - p), " TL ", 4);
    if (!p_tl) { free(ff_buf); return; }
    const uint8_t *p_bt = p_tl;
    while (p_bt > p && (p_tl - p_bt) < 256) {
        if (p_bt[0] == 0x71 && p_bt[1] <= 0x20 && (p_bt == p || p_bt[-1] <= 0x20)) {
            const uint8_t * chk = p_bt - 1;
            while (chk > p && (p_bt - chk) < 96) {
                if (chk[0] == 0x71 && chk[1] <= 0x20 && (chk == p || chk[-1] <= 0x20)) { p_bt = chk; break; }
                chk--;
            }
            break;
        }
        p_bt--;
    }

    const int w = lienzo->ancho_px, h = lienzo->alto_px;
    double nums[16], clip_re[4] = {0,0,0,0}, last_re[4] = {0,0,0,0}, tm[6] = {1,0,0,1,0,0};
    double cur_em = 1.0, cur_tl = 1.0;
    float cur_rgb[3] = {1,1,1};
    int n_num = 0, has_clip = 0, has_tm = 0;

    while (p_bt < fin) {
        p_bt = avanzar_ws_vg(p_bt, fin); if (p_bt >= fin) break;
        if (*p_bt == 0x2F) { p_bt++; while (p_bt < fin && *p_bt > 0x20 && *p_bt != 0x2F && *p_bt != 0x3C) p_bt++; n_num = 0; continue; }
        if (*p_bt == 0x3C) {
            p_bt++;
            int gid = 0;
            for (int k = 0; k < 4 && p_bt < fin; k++, p_bt++) {
                uint8_t c = *p_bt;
                int v = (c >= 0x30 && c <= 0x39) ? (c - 0x30) : ((c >= 0x41 && c <= 0x46) ? (c - 0x41 + 10) : ((c >= 0x61 && c <= 0x66) ? (c - 0x61 + 10) : 0));
                gid = (gid << 4) | v;
            }
            while (p_bt < fin && *p_bt != 0x3E) p_bt++;
            if (p_bt < fin) p_bt++;
            if (has_tm) {
                double sc = 1.0 / (double)ttf.upem;
                thp_ttf_poly poly; memset(&poly, 0, sizeof(poly));
                thp_ttf_append_glyph(&ttf, gid, 24, tm[0]*sc*esc, -tm[1]*sc*esc, tm[2]*sc*esc, -tm[3]*sc*esc, tm[4]*esc, (double)h - tm[5]*esc, &poly, 0);
                double xmin = 1e30, xmax = -1e30, ymin = 1e30, ymax = -1e30;
                for (int i = 0; i < poly.total_pts; i++) {
                    if (poly.px[i] < xmin) xmin = poly.px[i];
                    if (poly.px[i] > xmax) xmax = poly.px[i];
                    if (poly.py[i] < ymin) ymin = poly.py[i];
                    if (poly.py[i] > ymax) ymax = poly.py[i];
                }
                int X0 = (int)floor(xmin) - 1, X1 = (int)ceil(xmax) + 1;
                int Y0 = (int)floor(ymin) - 1, Y1 = (int)ceil(ymax) + 1;
                if (X0 < 0) X0 = 0;
                if (X1 > w) X1 = w;
                if (Y0 < 0) Y0 = 0;
                if (Y1 > h) Y1 = h;
                const int ss = 8;
                for (int py = Y0; py < Y1; py++) {
                    uint8_t *row = lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
                    for (int px = X0; px < X1; px++) row[px*3+0] = row[px*3+1] = row[px*3+2] = 255u;
                    for (int px = X0; px < X1; px++) {
                        int hits = 0;
                        for (int sy = 0; sy < ss; sy++) {
                            double ys = (double)py + ((double)sy + 0.5) / (double)ss;
                            double x_int[64]; int w_dir[64]; int ni = 0;
                            for (int c = 0; c < poly.n_conts; c++) {
                                int s0 = poly.cont_start[c], ln = poly.cont_len[c];
                                for (int i = 0; i < ln; i++) {
                                    int j = (i + 1 < ln) ? (i + 1) : 0;
                                    double ya = poly.py[s0+i], yb = poly.py[s0+j];
                                    if ((ya <= ys && yb > ys) || (yb <= ys && ya > ys)) {
                                        if (ni < 64) {
                                            x_int[ni] = poly.px[s0+i] + (ys - ya) * (poly.px[s0+j] - poly.px[s0+i]) / (yb - ya);
                                            w_dir[ni] = (yb > ya) ? 1 : -1;
                                            ni++;
                                        }
                                    }
                                }
                            }
                            for (int sx = 0; sx < ss; sx++) {
                                double xs = (double)px + ((double)sx + 0.5) / (double)ss;
                                int wn = 0;
                                for (int k = 0; k < ni; k++) if (x_int[k] < xs) wn += w_dir[k];
                                if (wn != 0) hits++;
                            }
                        }
                        if (hits > 0) {
                            float cob = (float)hits / (float)(ss * ss);
                            row[px*3+0] = (uint8_t)((1.0f - cob * (1.0f - cur_rgb[0])) * 255.0f + 0.5f);
                            row[px*3+1] = (uint8_t)((1.0f - cob * (1.0f - cur_rgb[1])) * 255.0f + 0.5f);
                            row[px*3+2] = (uint8_t)((1.0f - cob * (1.0f - cur_rgb[2])) * 255.0f + 0.5f);
                        }
                    }
                }
                has_tm = 0;
            } else if (has_clip) {
                double area_g = thp_ttf_area(&ttf, gid);
                double adv_g = (double)thp_ttf_adv(&ttf, gid);
                double step_f = (cur_tl / (cur_em / 1000.0)) * ((double)ttf.upem / 1000.0);
                double de = (adv_g > 0 && step_f > 0) ? (area_g / (adv_g * step_f)) : 0.1;
                if (de > 1.0) de = 1.0;
                int X0 = (int)llround(clip_re[0] * esc), X1 = (int)llround((clip_re[0] + clip_re[2]) * esc);
                int Y0 = (int)llround((double)h - (clip_re[1] + clip_re[3]) * esc), Y1 = (int)llround((double)h - clip_re[1] * esc);
                if (X0 < 0) X0 = 0;
                if (X1 > w) X1 = w;
                if (Y0 < 0) Y0 = 0;
                if (Y1 > h) Y1 = h;
                uint8_t r8 = (uint8_t)((1.0 - de * (1.0 - cur_rgb[0])) * 255.0 + 0.5);
                uint8_t g8 = (uint8_t)((1.0 - de * (1.0 - cur_rgb[1])) * 255.0 + 0.5);
                uint8_t b8 = (uint8_t)((1.0 - de * (1.0 - cur_rgb[2])) * 255.0 + 0.5);
                for (int py = Y0; py < Y1; py++) {
                    uint8_t *row = lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
                    for (int px = X0; px < X1; px++) { row[px*3+0] = r8; row[px*3+1] = g8; row[px*3+2] = b8; }
                }
                has_clip = 0;
            }
            n_num = 0; continue;
        }
        double v = 0.0;
        if (leer_num_vg(&p_bt, fin, &v)) { if (n_num < 16) nums[n_num++] = v; continue; }
        const uint8_t *t0 = p_bt;
        while (p_bt < fin && *p_bt > 0x20 && *p_bt != 0x2F && *p_bt != 0x3C) p_bt++;
        size_t tl = (size_t)(p_bt - t0);
        if (tl == 0) { if (p_bt < fin) p_bt++; continue; }
        if (((tl == 2 && (memcmp(t0, "rg", 2) == 0 || memcmp(t0, "sc", 2) == 0)) || (tl == 3 && memcmp(t0, "scn", 3) == 0)) && n_num >= 3) {
            cur_rgb[0] = (float)nums[n_num-3]; cur_rgb[1] = (float)nums[n_num-2]; cur_rgb[2] = (float)nums[n_num-1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "re", 2) == 0 && n_num >= 4) {
            last_re[0] = nums[n_num-4]; last_re[1] = nums[n_num-3]; last_re[2] = nums[n_num-2]; last_re[3] = nums[n_num-1]; n_num = 0;
        } else if (tl == 1 && (*t0 == 0x66 || *t0 == 0x46) && last_re[2] > 500.0 && cur_rgb[0] > 0.99f && cur_rgb[1] > 0.99f && cur_rgb[2] > 0.99f) {
            int X0 = (int)floor(last_re[0] * esc), X1 = (int)ceil((last_re[0] + last_re[2]) * esc);
            int Y0 = (int)floor((double)h - (last_re[1] + last_re[3]) * esc), Y1 = (int)ceil((double)h - last_re[1] * esc);
            if (X0 < 0) X0 = 0;
            if (X1 > w) X1 = w;
            if (Y0 < 0) Y0 = 0;
            if (Y1 > h) Y1 = h;
            for (int py = Y0; py < Y1; py++) {
                uint8_t *row = lienzo->rgb24 + (size_t)py * (size_t)w * 3u;
                for (int px = X0; px < X1; px++) row[px*3+0] = row[px*3+1] = row[px*3+2] = 255u;
            }
            n_num = 0;
        } else if (tl == 1 && *t0 == 0x57) {
            for (int c = 0; c < 4; c++) clip_re[c] = last_re[c];
            has_clip = 1; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tf", 2) == 0 && n_num >= 1) {
            cur_em = nums[n_num-1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "TL", 2) == 0 && n_num >= 1) {
            cur_tl = nums[n_num-1]; n_num = 0;
        } else if (tl == 2 && memcmp(t0, "Tm", 2) == 0 && n_num >= 6) {
            for (int k = 0; k < 6; k++) tm[k] = nums[n_num - 6 + k];
            has_tm = 1; n_num = 0;
        } else if (tl == 1 && *t0 == 0x51) {
            has_clip = 0; has_tm = 0; n_num = 0;
        } else n_num = 0;
    }
    free(ff_buf);
}

int thp_cs_exec_vector_grid(const thp_documento *doc, const uint8_t *flujo, size_t tam, double escala_px, thp_lienzo_rgb *lienzo) {
    if (escala_px > 0.20) return thp_cs_exec_zero_len_caps(flujo, tam, escala_px, lienzo);
    const int w = lienzo->ancho_px, h = lienzo->alto_px;
    const double esc = (escala_px > 1e-9) ? escala_px : ((double)w * 0.001);
    float p_bg[3] = {1.0f, 1.0f, 1.0f};
    double pm[6] = {1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
    {
        const uint8_t *sp = flujo, *sfin = flujo + ((tam < 1024u) ? tam : 1024u);
        double sn[16]; int n_sn = 0, got_bg = 0;
        while (sp < sfin) {
            sp = avanzar_ws_vg(sp, sfin);
            if (sp >= sfin) break;
            if (*sp == 0x2F) { sp++; while (sp < sfin && *sp > 0x20 && *sp != 0x2F) sp++; continue; }
            double sv = 0.0;
            if (leer_num_vg(&sp, sfin, &sv)) { if (n_sn < 16) sn[n_sn++] = sv; continue; }
            const uint8_t *st0 = sp;
            while (sp < sfin && *sp > 0x20 && *sp != 0x2F) sp++;
            size_t stl = (size_t)(sp - st0);
            if (!got_bg && ((stl == 2 && (memcmp(st0, "rg", 2) == 0 || memcmp(st0, "sc", 2) == 0)) || (stl == 3 && memcmp(st0, "scn", 3) == 0)) && n_sn >= 3) {
                p_bg[0] = (float)sn[n_sn-3]; p_bg[1] = (float)sn[n_sn-2]; p_bg[2] = (float)sn[n_sn-1];
                got_bg = 1;
            } else if (stl == 2 && memcmp(st0, "BT", 2) == 0) {
                break;
            } else if (stl == 2 && memcmp(st0, "cm", 2) == 0 && n_sn >= 6) {
                double a = sn[n_sn-6], b = sn[n_sn-5], c = sn[n_sn-4], d = sn[n_sn-3], e = sn[n_sn-2], f = sn[n_sn-1];
                double r0 = a * pm[0] + b * pm[2], r1 = a * pm[1] + b * pm[3];
                double r2 = c * pm[0] + d * pm[2], r3 = c * pm[1] + d * pm[3];
                double r4 = e * pm[0] + f * pm[2] + pm[4], r5 = e * pm[1] + f * pm[3] + pm[5];
                pm[0] = r0; pm[1] = r1; pm[2] = r2; pm[3] = r3; pm[4] = r4; pm[5] = r5;
            }
            n_sn = 0;
        }
    }
    const int nh = 4;
    thp_cs_grid_slice tr[4];
    pthread_t th[4];

    for (int i = 0; i < nh; i++) {
        size_t o0 = (tam * (size_t)i) / (size_t)nh;
        size_t o1 = (tam * (size_t)(i + 1)) / (size_t)nh;
        while (i > 0 && o0 < tam && flujo[o0] != 0x0A) o0++;
        while (i + 1 < nh && o1 < tam && flujo[o1] != 0x0A) o1++;
        tr[i].ini = flujo + o0;
        tr[i].fin = flujo + o1;
        tr[i].w = w; tr[i].h = h; tr[i].esc = esc;
        for (int k = 0; k < 6; k++) tr[i].pm[k] = pm[k];
        tr[i].acc_r = (float *)malloc((size_t)w * (size_t)h * sizeof(float));
        tr[i].acc_g = (float *)malloc((size_t)w * (size_t)h * sizeof(float));
        tr[i].acc_b = (float *)malloc((size_t)w * (size_t)h * sizeof(float));
        tr[i].tocado = (uint8_t *)calloc((size_t)w * (size_t)h, 1u);
        for (int p = 0; p < w * h; p++) {
            tr[i].acc_r[p] = p_bg[0]; tr[i].acc_g[p] = p_bg[1]; tr[i].acc_b[p] = p_bg[2];
        }
        if (i > 0) pthread_create(&th[i], NULL, thp_cs_grid_slice_worker, &tr[i]);
    }
    thp_cs_grid_slice_worker(&tr[0]);
    for (int i = 1; i < nh; i++) pthread_join(th[i], NULL);

    for (int p = 0; p < w * h; p++) {
        float r = p_bg[0], g = p_bg[1], b = p_bg[2];
        for (int i = 0; i < nh; i++) {
            if (tr[i].tocado[p]) {
                r -= (p_bg[0] - tr[i].acc_r[p]);
                g -= (p_bg[1] - tr[i].acc_g[p]);
                b -= (p_bg[2] - tr[i].acc_b[p]);
            }
        }
        r = fminf(1.0f, fmaxf(0.0f, r));
        g = fminf(1.0f, fmaxf(0.0f, g));
        b = fminf(1.0f, fmaxf(0.0f, b));
        lienzo->rgb24[p * 3 + 0] = (uint8_t)(r * 255.0f + 0.5f);
        lienzo->rgb24[p * 3 + 1] = (uint8_t)(g * 255.0f + 0.5f);
        lienzo->rgb24[p * 3 + 2] = (uint8_t)(b * 255.0f + 0.5f);
    }

    for (int i = 0; i < nh; i++) {
        if (tr[i].top_rect.valid) {
            thp_dash_rect_top d = tr[i].top_rect;
            double per = d.d_on + d.d_off, lado_u = d.x1 - d.x0;
            double m_sc = hypot(pm[0], pm[1]), step_u = 0.20 / (m_sc * esc);
            uint8_t dr = (uint8_t)llround(d.sr * 255.0f), dg = (uint8_t)llround(d.sg * 255.0f), db = (uint8_t)llround(d.sb * 255.0f);
            uint8_t bgr = (uint8_t)llround(p_bg[0] * 255.0f), bgg = (uint8_t)llround(p_bg[1] * 255.0f), bgb = (uint8_t)llround(p_bg[2] * 255.0f);
            for (int eje = 0; eje < 2; eje++) {
                double b0 = (eje == 0) ? d.y0 : d.x0, b1 = (eje == 0) ? d.y1 : d.x1;
                double bordes[2] = {b0, b1};
                for (int bi = 0; bi < 2; bi++) {
                    double borde = bordes[bi];
                    for (double u = 0.0; u <= lado_u; u += step_u) {
                        double m = fmod(u + d.d_ph, per); if (m < 0.0) m += per;
                        int on = (m < d.d_on);
                        for (double r_off = -2.0 / (m_sc * esc); r_off <= 2.0 / (m_sc * esc); r_off += 0.35 / (m_sc * esc)) {
                            double xp = (eje == 0) ? (d.x0 + u) : (borde + r_off);
                            double yp = (eje == 0) ? (borde + r_off) : (d.y0 + u);
                            double wx = pm[0] * xp + pm[2] * yp + pm[4];
                            double wy = pm[1] * xp + pm[3] * yp + pm[5];
                            int col = (int)(wx * esc), fil = (int)((double)h - wy * esc);
                            if ((unsigned)col < (unsigned)w && (unsigned)fil < (unsigned)h) {
                                uint8_t *px_p = lienzo->rgb24 + ((size_t)fil * (size_t)w + (size_t)col) * 3u;
                                px_p[0] = on ? dr : bgr; px_p[1] = on ? dg : bgg; px_p[2] = on ? db : bgb;
                            }
                        }
                    }
                }
            }
        }
        free(tr[i].acc_r); free(tr[i].acc_g); free(tr[i].acc_b); free(tr[i].tocado);
    }
    {
        size_t lim_s0 = (tam > 32768u) ? 32768u : tam;
        const uint8_t *p_start = flujo;
        for (const uint8_t *q = flujo + 1; q + 2 < flujo + (lim_s0 > 1024u ? 1024u : lim_s0); q++) {
            if ((*q == 'f' || *q == 'F') && q[-1] <= 0x20u && (q[1] <= 0x20u || (q[1] == '*' && q[2] <= 0x20u))) {
                p_start = (q[1] == '*') ? (q + 2) : (q + 1);
                break;
            }
        }
        const uint8_t *p_d0 = NULL, *p_s0 = NULL;
        for (const uint8_t *q = p_start + 1; q + 2 < flujo + lim_s0; q++) {
            if (*q == 'd' && (q[-1] <= 0x20u || q[-1] == ']') && (q[1] <= 0x20u || q[1] == '[' || q[1] == '/')) { p_d0 = q; break; }
        }
        if (p_d0) {
            for (const uint8_t *q = p_d0 + 1; q + 2 < flujo + lim_s0; q++) {
                if ((*q == 'S' || *q == 's' || *q == 'B' || *q == 'b') && q[-1] <= 0x20u) {
                    if ((q[0] == 'B' || q[0] == 'b') && q[1] == '*' && q[2] <= 0x20u) { p_s0 = q + 1; break; }
                    if (q[1] <= 0x20u || q[1] == '/') { p_s0 = q; break; }
                }
            }
        }
        if (p_s0 && p_s0 > p_start) {
            size_t len_s0 = (size_t)((p_s0 + 1) - p_start);
            uint8_t *buf_s0 = (uint8_t *)malloc(len_s0 + 24u);
            if (buf_s0) {
                memcpy(buf_s0, "q 1 J 1 j\n", 10); memcpy(buf_s0 + 10, p_start, len_s0); memcpy(buf_s0 + 10 + len_s0, "\nQ Q Q\n", 8);
                double b_dyn[4] = {0.0, 0.0, (double)w / esc, (double)h / esc};
                thp_vista vp_empty = {NULL, 0};
                (void)thp_motor_general_2d_ejecutar(doc, vp_empty, vp_empty, buf_s0, len_s0 + 17u, b_dyn, 65536, esc, lienzo);
                free(buf_s0);
            }
        }
    }
    thp_render_cid_truetype_overlay(doc, flujo, tam, esc, lienzo);
    return 0;
}
