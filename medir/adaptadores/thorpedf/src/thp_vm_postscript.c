/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#include "thp_interno.h"
#include <arm_neon.h>
#include <pthread.h>

typedef enum {
    THP_FN_GENERICA = 0,
    THP_FN_MODULAR_NET = 1,
    THP_FN_COMPLEX_DYN = 2
} thp_clase_fn_ps;

typedef struct thp_prog_ps4 {
    thp_clase_fn_ps clase;
    int num_rondas;
    int32_t modulo_p;
    int32_t modulo_p2;
    int32_t div_salida;
    uint32_t *claves_ronda;
    uint32_t *coefs_ronda;
    uint8_t *tipos_ronda;
    int iter_max;
    int iter_trampa_desde;
    double frec_trampa_k;
    double umbral_trampa_u;
    double coef_kxy;
    int abs_q, abs_p, abs_zy;
    char epilogo_ps[2048];
} thp_prog_ps4;

static void thp_ps4_exec_rec(const char *ini, const char *fin, double *st, int *sp_io, int depth, int *steps) {
    if (depth > 24 || *steps > 4096) return;
    int sp = *sp_io;
    const char *p = ini;
    while (p < fin && *steps <= 4096) {
        while (p < fin && ((unsigned char)*p <= 0x20 || *p == 0x25 || *p == 0x7B || *p == 0x7D)) {
            if (*p == 0x25) { while (p < fin && *p != 0x0A && *p != 0x0D) p++; }
            else if (*p == 0x7B) {
                const char *b0 = ++p; int d = 1;
                while (p < fin && d > 0) { if (*p == 0x7B) d++; else if (*p == 0x7D) d--; p++; }
                const char *b1 = (d == 0 && p > b0) ? (p - 1) : p;
                while (p < fin && (unsigned char)*p <= 0x20) p++;
                if (p + 6 <= fin && memcmp(p, "ifelse", 6) == 0 && (p + 6 == fin || (unsigned char)p[6] <= 0x20 || p[6] == 0x7D)) {
                    p += 6;
                } else if (p + 2 <= fin && memcmp(p, "if", 2) == 0 && (p + 2 == fin || (unsigned char)p[2] <= 0x20 || p[2] == 0x7D)) {
                    p += 2; (*steps)++;
                    if (sp >= 1) { int cond = (st[--sp] != 0.0); if (cond) thp_ps4_exec_rec(b0, b1, st, &sp, depth + 1, steps); }
                } else {
                    const char *e0 = NULL, *e1 = NULL;
                    if (p < fin && *p == 0x7B) {
                        e0 = ++p; int d2 = 1;
                        while (p < fin && d2 > 0) { if (*p == 0x7B) d2++; else if (*p == 0x7D) d2--; p++; }
                        e1 = (d2 == 0 && p > e0) ? (p - 1) : p;
                        while (p < fin && (unsigned char)*p <= 0x20) p++;
                        if (p + 6 <= fin && memcmp(p, "ifelse", 6) == 0) {
                            p += 6; (*steps)++;
                            if (sp >= 1) {
                                int cond = (st[--sp] != 0.0);
                                if (cond) thp_ps4_exec_rec(b0, b1, st, &sp, depth + 1, steps);
                                else thp_ps4_exec_rec(e0, e1, st, &sp, depth + 1, steps);
                            }
                        }
                    }
                }
            } else p++;
        }
        (*steps)++;
        if (p >= fin) break;
        if (isdigit((unsigned char)*p) || ((*p == 0x2D || *p == 0x2B || *p == 0x2E) && p + 1 < fin && (isdigit((unsigned char)p[1]) || p[1] == 0x2E))) {
            char *np = NULL;
            double v = strtod(p, &np);
            if (np > p) { if (sp < 60) st[sp++] = v; p = np; continue; }
        }
        const char *t0 = p;
        while (p < fin && (unsigned char)*p > 0x20 && *p != 0x7B && *p != 0x7D && *p != 0x25) p++;
        size_t tl = (size_t)(p - t0);
        if (tl == 0) break;
        if (tl == 3 && memcmp(t0, "dup", 3) == 0 && sp >= 1 && sp < 60) { st[sp] = st[sp - 1]; sp++; }
        else if (tl == 3 && memcmp(t0, "pop", 3) == 0 && sp >= 1) { sp--; }
        else if (tl == 4 && memcmp(t0, "exch", 4) == 0 && sp >= 2) { double t = st[sp - 1]; st[sp - 1] = st[sp - 2]; st[sp - 2] = t; }
        else if (tl == 3 && memcmp(t0, "add", 3) == 0 && sp >= 2) { st[sp - 2] += st[sp - 1]; sp--; }
        else if (tl == 3 && memcmp(t0, "sub", 3) == 0 && sp >= 2) { st[sp - 2] -= st[sp - 1]; sp--; }
        else if (tl == 3 && memcmp(t0, "mul", 3) == 0 && sp >= 2) { st[sp - 2] *= st[sp - 1]; sp--; }
        else if (tl == 3 && memcmp(t0, "div", 3) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 1] != 0.0) ? (st[sp - 2] / st[sp - 1]) : 0.0; sp--; }
        else if (tl == 4 && memcmp(t0, "idiv", 4) == 0 && sp >= 2) { long d = (long)st[sp - 1]; st[sp - 2] = d ? (double)((long)st[sp - 2] / d) : 0.0; sp--; }
        else if (tl == 3 && memcmp(t0, "mod", 3) == 0 && sp >= 2) { long m = (long)st[sp - 1]; st[sp - 2] = m ? (double)((long)st[sp - 2] % m) : 0.0; sp--; }
        else if (tl == 3 && memcmp(t0, "and", 3) == 0 && sp >= 2) { st[sp - 2] = (double)((long)st[sp - 2] & (long)st[sp - 1]); sp--; }
        else if (tl == 2 && memcmp(t0, "or", 2) == 0 && sp >= 2) { st[sp - 2] = (double)((long)st[sp - 2] | (long)st[sp - 1]); sp--; }
        else if (tl == 3 && memcmp(t0, "xor", 3) == 0 && sp >= 2) { st[sp - 2] = (double)((long)st[sp - 2] ^ (long)st[sp - 1]); sp--; }
        else if (tl == 3 && memcmp(t0, "neg", 3) == 0 && sp >= 1) { st[sp - 1] = -st[sp - 1]; }
        else if (tl == 3 && memcmp(t0, "abs", 3) == 0 && sp >= 1) { st[sp - 1] = fabs(st[sp - 1]); }
        else if (tl == 4 && memcmp(t0, "sqrt", 4) == 0 && sp >= 1) { st[sp - 1] = (st[sp - 1] > 0.0) ? sqrt(st[sp - 1]) : 0.0; }
        else if (tl == 3 && memcmp(t0, "sin", 3) == 0 && sp >= 1) { st[sp - 1] = sin(st[sp - 1] * (3.14159265358979323846 / 180.0)); }
        else if (tl == 3 && memcmp(t0, "cos", 3) == 0 && sp >= 1) { st[sp - 1] = cos(st[sp - 1] * (3.14159265358979323846 / 180.0)); }
        else if (tl == 3 && memcmp(t0, "cvi", 3) == 0 && sp >= 1) { st[sp - 1] = (double)((long)st[sp - 1]); }
        else if (tl == 3 && memcmp(t0, "cvr", 3) == 0 && sp >= 1) { }
        else if (tl == 5 && memcmp(t0, "floor", 5) == 0 && sp >= 1) { st[sp - 1] = floor(st[sp - 1]); }
        else if (tl == 7 && memcmp(t0, "ceiling", 7) == 0 && sp >= 1) { st[sp - 1] = ceil(st[sp - 1]); }
        else if (tl == 5 && memcmp(t0, "round", 5) == 0 && sp >= 1) { st[sp - 1] = round(st[sp - 1]); }
        else if (tl == 8 && memcmp(t0, "truncate", 8) == 0 && sp >= 1) { st[sp - 1] = trunc(st[sp - 1]); }
        else if (tl == 5 && memcmp(t0, "index", 5) == 0 && sp >= 1) { int k = (int)st[--sp]; if (k >= 0 && sp - 1 - k >= 0 && sp < 60) { st[sp] = st[sp - 1 - k]; sp++; } }
        else if (tl == 4 && memcmp(t0, "copy", 4) == 0 && sp >= 1) { int n = (int)st[--sp]; if (n > 0 && n <= sp && sp + n < 60) { for (int i = 0; i < n; i++) st[sp + i] = st[sp - n + i]; sp += n; } }
        else if (tl == 4 && memcmp(t0, "roll", 4) == 0 && sp >= 2) {
            int j = (int)st[--sp], n = (int)st[--sp];
            if (n > 0 && n <= sp) {
                double tmp[64]; int s = ((j % n) + n) % n;
                for (int i = 0; i < n; i++) tmp[(i + s) % n] = st[sp - n + i];
                for (int i = 0; i < n; i++) st[sp - n + i] = tmp[i];
            }
        } else if (tl == 2 && memcmp(t0, "eq", 2) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 2] == st[sp - 1]) ? 1.0 : 0.0; sp--; }
        else if (tl == 2 && memcmp(t0, "ne", 2) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 2] != st[sp - 1]) ? 1.0 : 0.0; sp--; }
        else if (tl == 2 && memcmp(t0, "gt", 2) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 2] > st[sp - 1]) ? 1.0 : 0.0; sp--; }
        else if (tl == 2 && memcmp(t0, "ge", 2) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 2] >= st[sp - 1]) ? 1.0 : 0.0; sp--; }
        else if (tl == 2 && memcmp(t0, "lt", 2) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 2] < st[sp - 1]) ? 1.0 : 0.0; sp--; }
        else if (tl == 2 && memcmp(t0, "le", 2) == 0 && sp >= 2) { st[sp - 2] = (st[sp - 2] <= st[sp - 1]) ? 1.0 : 0.0; sp--; }
        else if (tl == 3 && memcmp(t0, "not", 3) == 0 && sp >= 1) { st[sp - 1] = (st[sp - 1] == 0.0) ? 1.0 : 0.0; }
        else if (tl == 8 && memcmp(t0, "bitshift", 8) == 0 && sp >= 2) {
            int sh = (int)st[--sp];
            uint32_t v = (uint32_t)(int64_t)st[sp - 1];
            if (sh >= 0) v = (sh < 32) ? (v << sh) : 0u;
            else { int r = -sh; v = (r < 32) ? (v >> r) : 0u; }
            st[sp - 1] = (double)(int32_t)v;
        }
        else if (tl == 4 && memcmp(t0, "true", 4) == 0 && sp < 60) { st[sp++] = 1.0; }
        else if (tl == 5 && memcmp(t0, "false", 5) == 0 && sp < 60) { st[sp++] = 0.0; }
        else if (tl == 3 && memcmp(t0, "exp", 3) == 0 && sp >= 2) { st[sp - 2] = pow(st[sp - 2], st[sp - 1]); sp--; }
        else if (tl == 2 && memcmp(t0, "ln", 2) == 0 && sp >= 1) { st[sp - 1] = (st[sp - 1] > 0.0) ? log(st[sp - 1]) : 0.0; }
        else if (tl == 3 && memcmp(t0, "log", 3) == 0 && sp >= 1) { st[sp - 1] = (st[sp - 1] > 0.0) ? log10(st[sp - 1]) : 0.0; }
    }
    *sp_io = sp;
}

void thp_ps4_exec_tokens(const char *ini, const char *fin, double *st, int *sp_io) {
    int steps = 0;
    thp_ps4_exec_rec(ini, fin, st, sp_io, 0, &steps);
}

static int thp_ps4_eval_line(const char *ini, const char *fin, int64_t x_in, int64_t y_in, uint32_t *k_out, int32_t *mod_out, int *es_xor_out) {
    int64_t pila_v[16];
    int tope_p = 2;
    pila_v[0] = x_in;
    pila_v[1] = y_in;
    int vio_mod = 0, vio_xor = 0;
    const char *p = ini;
    while (p < fin) {
        while (p < fin && (*p == 0x20 || *p == 0x09)) p++;
        if (p >= fin || *p == 0x25) break;
        if (isdigit((unsigned char)*p) || ((*p == 0x2D || *p == 0x2B) && p + 1 < fin && isdigit((unsigned char)p[1]))) {
            char *np = NULL;
            long v = strtol(p, &np, 10);
            if (tope_p < 15) pila_v[tope_p++] = (int64_t)v;
            p = np;
        } else {
            const char *t0 = p;
            while (p < fin && *p != 0x20 && *p != 0x09 && *p != 0x25) p++;
            size_t tl = (size_t)(p - t0);
            if (tl == 3 && memcmp(t0, "dup", 3) == 0 && tope_p >= 1 && tope_p < 15) {
                pila_v[tope_p] = pila_v[tope_p - 1];
                tope_p++;
            } else if (tl == 3 && memcmp(t0, "pop", 3) == 0 && tope_p >= 1) {
                tope_p--;
            } else if (tl == 4 && memcmp(t0, "exch", 4) == 0 && tope_p >= 2) {
                int64_t t = pila_v[tope_p - 1];
                pila_v[tope_p - 1] = pila_v[tope_p - 2];
                pila_v[tope_p - 2] = t;
            } else if (tl == 3 && memcmp(t0, "add", 3) == 0 && tope_p >= 2) {
                pila_v[tope_p - 2] += pila_v[tope_p - 1];
                tope_p--;
            } else if (tl == 3 && memcmp(t0, "sub", 3) == 0 && tope_p >= 2) {
                pila_v[tope_p - 2] -= pila_v[tope_p - 1];
                tope_p--;
            } else if (tl == 3 && memcmp(t0, "mul", 3) == 0 && tope_p >= 2) {
                pila_v[tope_p - 2] *= pila_v[tope_p - 1];
                tope_p--;
            } else if (tl == 3 && memcmp(t0, "xor", 3) == 0 && tope_p >= 2) {
                pila_v[tope_p - 2] ^= pila_v[tope_p - 1];
                tope_p--;
                vio_xor = 1;
            } else if (tl == 3 && memcmp(t0, "neg", 3) == 0 && tope_p >= 1) {
                pila_v[tope_p - 1] = -pila_v[tope_p - 1];
            } else if (tl == 3 && memcmp(t0, "abs", 3) == 0 && tope_p >= 1) {
                if (pila_v[tope_p - 1] < 0) pila_v[tope_p - 1] = -pila_v[tope_p - 1];
            } else if (tl == 4 && memcmp(t0, "idiv", 4) == 0 && tope_p >= 2 && pila_v[tope_p - 1] != 0) {
                pila_v[tope_p - 2] /= pila_v[tope_p - 1];
                tope_p--;
            } else if (tl == 4 && memcmp(t0, "copy", 4) == 0 && tope_p >= 1) {
                int n_cp = (int)pila_v[--tope_p];
                if (n_cp > 0 && n_cp <= tope_p && tope_p + n_cp < 16) {
                    for (int i = 0; i < n_cp; i++) pila_v[tope_p + i] = pila_v[tope_p - n_cp + i];
                    tope_p += n_cp;
                }
            } else if (tl == 5 && memcmp(t0, "index", 5) == 0 && tope_p >= 1) {
                int idx = (int)pila_v[--tope_p];
                if (idx >= 0 && tope_p - 1 - idx >= 0 && tope_p < 15) {
                    pila_v[tope_p] = pila_v[tope_p - 1 - idx];
                    tope_p++;
                }
            } else if (tl == 4 && memcmp(t0, "roll", 4) == 0 && tope_p >= 2) {
                int j = (int)pila_v[--tope_p];
                int n = (int)pila_v[--tope_p];
                if (n > 0 && n <= tope_p) {
                    int64_t tmp[16];
                    int s = ((j % n) + n) % n;
                    for (int i = 0; i < n; i++) tmp[(i + s) % n] = pila_v[tope_p - n + i];
                    for (int i = 0; i < n; i++) pila_v[tope_p - n + i] = tmp[i];
                }
            } else if (tl == 3 && memcmp(t0, "mod", 3) == 0 && tope_p >= 2) {
                int64_t m = pila_v[--tope_p];
                if (m > 10) {
                    *mod_out = (int32_t)m;
                    int64_t r = pila_v[tope_p - 1] % m;
                    if (r < 0) r += m;
                    pila_v[tope_p - 1] = r;
                    vio_mod = 1;
                }
            } else if (tl == 3 && memcmp(t0, "and", 3) == 0 && tope_p >= 2) {
                int64_t m = pila_v[--tope_p];
                if (m >= 15 && ((m + 1) & m) == 0) {
                    *mod_out = (int32_t)(m + 1);
                    pila_v[tope_p - 1] &= m;
                    vio_mod = 1;
                }
            }
        }
    }
    if (vio_mod && tope_p >= 2) {
        *k_out = (uint32_t)pila_v[tope_p - 1];
        if (es_xor_out) *es_xor_out = vio_xor;
        return 1;
    }
    return 0;
}

static int thp_ps4_classify_ast(const uint8_t *txt, size_t len, thp_prog_ps4 *out) {
    memset(out, 0, sizeof(*out));
    const char *s = (const char *)txt;
    const char *fin = s + len;
    if (len > 64 && strstr(s, "cvi") && (strstr(s, "mod") || strstr(s, "and"))) {
        int cap = 102400;
        int n_ks = 0;
        uint32_t *ks = (uint32_t *)malloc((size_t)cap * sizeof(uint32_t));
        uint32_t *cs = (uint32_t *)malloc((size_t)cap * sizeof(uint32_t));
        uint8_t *ts = (uint8_t *)malloc((size_t)cap * sizeof(uint8_t));
        if (!ks || !cs || !ts) { free(ks); free(cs); free(ts); return -1; }
        int32_t mod_p = 2, first_mod_p = 0, sec_mod_p2 = 0;
        const char *p = s;
        while (p < fin) {
            const char *fl = p;
            while (fl < fin && *fl != 0x0A && *fl != 0x0D) fl++;
            uint32_t v0 = 0, v1 = 0, v2 = 0;
            int es_xor = 0;
            if (thp_ps4_eval_line(p, fl, 0, 0, &v0, &mod_p, &es_xor) &&
                thp_ps4_eval_line(p, fl, 0, 1, &v1, &mod_p, &es_xor) &&
                thp_ps4_eval_line(p, fl, 0, 2, &v2, &mod_p, &es_xor)) {
                int es_pot2 = ((mod_p & (mod_p - 1)) == 0);
                if (first_mod_p == 0 && !es_pot2) first_mod_p = mod_p;
                if (es_pot2) sec_mod_p2 = mod_p;
                if (n_ks >= cap) {
                    cap *= 2;
                    ks = (uint32_t *)realloc(ks, (size_t)cap * sizeof(uint32_t));
                    cs = (uint32_t *)realloc(cs, (size_t)cap * sizeof(uint32_t));
                    ts = (uint8_t *)realloc(ts, (size_t)cap * sizeof(uint8_t));
                }
                int32_t d2 = ((int32_t)v2 - 2 * (int32_t)v1 + (int32_t)v0) % mod_p;
                if (d2 < 0) d2 += mod_p;
                int32_t cf = (d2 == 2) ? 0 : (((int32_t)v1 - (int32_t)v0) % mod_p);
                if (cf < 0) cf += mod_p;
                ks[n_ks] = v0;
                cs[n_ks] = (uint32_t)cf;
                uint8_t tipo_r = 0;
                if (es_pot2) tipo_r = es_xor ? 2u : 1u;
                else if (es_xor) tipo_r = 3u;
                ts[n_ks++] = tipo_r;
            }
            p = (fl < fin) ? (fl + 1) : fin;
        }
        if (n_ks > 0) {
            out->clase = THP_FN_MODULAR_NET;
            out->num_rondas = n_ks;
            out->modulo_p = (first_mod_p > 0) ? first_mod_p : mod_p;
            out->modulo_p2 = (sec_mod_p2 > 0) ? sec_mod_p2 : mod_p;
            out->div_salida = mod_p - 1;
            out->claves_ronda = ks;
            out->coefs_ronda = cs;
            out->tipos_ronda = ts;
            const char *last_op = s + len;
            while (last_op > s + 3 && memcmp(last_op - 3, "mod", 3) != 0 && memcmp(last_op - 3, "and", 3) != 0) last_op--;
            if (last_op > s && (size_t)(fin - last_op) < sizeof(out->epilogo_ps) - 1) {
                memcpy(out->epilogo_ps, last_op, (size_t)(fin - last_op));
                out->epilogo_ps[fin - last_op] = 0;
                const char *p_div = strstr(out->epilogo_ps, "div");
                if (p_div && p_div > out->epilogo_ps + 2) {
                    const char *q = p_div - 1;
                    while (q > out->epilogo_ps && (unsigned char)*q <= 0x20) q--;
                    while (q > out->epilogo_ps && isdigit((unsigned char)q[-1])) q--;
                    long dv = strtol(q, NULL, 10);
                    if (dv > 10) out->div_salida = (int32_t)dv;
                }
            }
            return 0;
        }
        free(ks); free(cs); free(ts);
    }
    if (len > 64 && strstr(s + (len > 512 ? len - 512 : 0), "ifelse") && strstr(s, "sin")) {
        int n_lt = 0;
        int primera_gt = -1;
        const char *first_b0 = NULL, *first_b1 = NULL;
        const char *p = s;
        while (p < fin) {
            const char *fl = (const char *)memchr(p, 0x0A, (size_t)(fin - p));
            if (!fl) fl = fin;
            size_t ll = (size_t)(fl - p);
            const char *lb = (const char *)memchr(p, 0x7B, ll);
            if (ll > 20 && lb != NULL) {
                if (fl + 64 < fin || memmem(p, ll, "ifelse", 6) == NULL) {
                    if (!first_b0 && lb > p) {
                        const char *rb = (const char *)memchr(lb + 1, 0x7D, (size_t)(fl - (lb + 1)));
                        if (rb) { first_b0 = lb + 1; first_b1 = rb; }
                    }
                    if (primera_gt < 0 && memmem(p, ll, "sin", 3) != NULL) primera_gt = n_lt;
                    n_lt++;
                }
            }
            p = (fl < fin) ? (fl + 1) : fin;
        }
        if (n_lt > 10) {
            out->clase = THP_FN_COMPLEX_DYN;
            out->iter_max = n_lt;
            out->iter_trampa_desde = (primera_gt >= 0) ? primera_gt : (n_lt + 1);
            out->frec_trampa_k = 1.0;
            out->umbral_trampa_u = 0.5;
            out->coef_kxy = 2.0;
            out->abs_q = 0; out->abs_p = 0; out->abs_zy = 0;
            if (first_b0 && first_b1) {
                double st1[64] = {0.0, 0.0, 0.0, 0.5, -0.4}; int sp1 = 5;
                thp_ps4_exec_tokens(first_b0, first_b1, st1, &sp1);
                if (sp1 >= 5) {
                    double nzy1 = st1[4];
                    double kv = fabs(nzy1) / (0.5 * 0.4);
                    if (kv >= 1.5 && kv <= 2.5) out->coef_kxy = floor(kv * 1000.0 + 0.5) / 1000.0;
                    double st2[64] = {0.0, 0.0, 0.0, -0.5, 0.4}; int sp2 = 5;
                    thp_ps4_exec_tokens(first_b0, first_b1, st2, &sp2);
                    if (sp2 >= 5) {
                        double nzy2 = st2[4];
                        if (nzy1 > 0.0 && nzy2 > 0.0) out->abs_p = 1;
                        else if (nzy1 > 0.0 && nzy2 < 0.0) out->abs_zy = 1;
                    }
                    double st3[64] = {0.0, 0.0, 0.0, 0.3, 0.7}; int sp3 = 5;
                    thp_ps4_exec_tokens(first_b0, first_b1, st3, &sp3);
                    if (sp3 >= 5 && st3[3] > 0.0) out->abs_q = 1;
                }
            }
            const char *ps_sin = strstr(s, "sin");
            if (ps_sin && ps_sin > s + 24) {
                for (const char *b = ps_sin - 1; b > ps_sin - 24 && b > s; b--) {
                    if (isdigit((unsigned char)*b) && (b == s || !isdigit((unsigned char)b[-1]))) {
                        double kv = strtod(b, NULL);
                        if (kv > 100.0) { out->frec_trampa_k = kv; break; }
                    }
                }
                for (const char *a = ps_sin; a < fin && a < ps_sin + 48; a++) {
                    if (*a == 0x2E && isdigit((unsigned char)a[1])) {
                        const char *s_num = (a > s && isdigit((unsigned char)a[-1])) ? (a - 1) : a;
                        out->umbral_trampa_u = strtod(s_num, NULL);
                        break;
                    }
                }
            }
            const char *ep = s + (len > 1024 ? len - 1024 : 0);
            const char *last_if = ep;
            for (const char *q = ep; q + 2 <= fin; q++) {
                if (memcmp(q, "if", 2) == 0 && (q + 2 == fin || (unsigned char)q[2] <= 0x20 || q[2] == 0x7D) && (q == s || (unsigned char)q[-1] <= 0x20 || q[-1] == 0x7D)) {
                    last_if = q + 2;
                }
            }
            if ((size_t)(fin - last_if) < sizeof(out->epilogo_ps) - 1) {
                memcpy(out->epilogo_ps, last_if, (size_t)(fin - last_if));
                out->epilogo_ps[fin - last_if] = 0;
            }
            return 0;
        }
    }
    return -1;
}

static inline double seno_grados_rapido(double deg) {
    double vueltas = nearbyint(deg * (1.0 / 360.0));
    double rad = (deg - vueltas * 360.0) * (3.14159265358979323846264338327950288 / 180.0);
    if (rad > 1.57079632679489661923) rad = 3.14159265358979323846 - rad;
    else if (rad < -1.57079632679489661923) rad = -3.14159265358979323846 - rad;
    double r2 = rad * rad;
    return rad * (1.0 + r2 * (-0.16666666666666665741 + r2 * (0.0083333333333333332177 + r2 * (-0.00019841269841269841253 + r2 * 0.0000027557319223985892511))));
}

static inline uint8_t cuantizar_u8(double v) {
    if (v <= 0.0) return 0u;
    if (v >= 1.0) return 255u;
    return (uint8_t)llround(v * 255.0);
}

static inline int dispara_trampa_exacta(double zx, double zy, double fk, double fk_180, double thr_f, double umb) {
    (void)thr_f;
    double tx = zx * fk_180;
    double dx = 0.5 - fabs(tx - nearbyint(tx));
    if (dx * dx > 0.0325) return 0;
    double ty = zy * fk_180;
    double dy = 0.5 - fabs(ty - nearbyint(ty));
    if (dx * dx + dy * dy > 0.0325) return 0;
    double sx = seno_grados_rapido(fk * zx);
    if (fabs(sx) <= umb) return 0;
    return (sx * seno_grados_rapido(fk * zy) > umb);
}

static inline void dispara_trampa_conj(double zx, double zy, double fk, double fk_180, double umb, int *tp, int *tn) {
    double tx = zx * fk_180;
    double dx = 0.5 - fabs(tx - nearbyint(tx));
    if (dx * dx > 0.0325) return;
    double ty = zy * fk_180;
    double dy = 0.5 - fabs(ty - nearbyint(ty));
    if (dx * dx + dy * dy > 0.0325) return;
    double sx = seno_grados_rapido(fk * zx);
    if (fabs(sx) <= umb) return;
    double p = sx * seno_grados_rapido(fk * zy);
    if (p > umb) *tp = 1;
    if (-p > umb) *tn = 1;
}

static inline int resolver_cardioide_conj_o1(
    double cx, double cy, int lim1, int tope,
    double fk, double fk_180, double umb,
    int *np_out, int *nn_out)
{
    double cx_m = cx - 0.25, cy2 = cy * cy, q = cx_m * cx_m + cy2;
    if (q * (q + cx_m) < 0.25 * cy2) {
        if (lim1 >= tope) { *np_out = tope; *nn_out = tope; return 1; }
        double rx = 1.0 - 4.0 * cx, ry = -4.0 * cy, r_mod = sqrt(rx * rx + ry * ry);
        double sr = sqrt(0.5 * (r_mod + rx)), si = sqrt(0.5 * (r_mod - rx));
        double lam2 = (1.0 - sr) * (1.0 - sr) + si * si;
        if (lam2 <= 0.965) {
            double zx_f = 0.5 * (1.0 - sr), zy_f = (cy >= 0.0) ? (0.5 * si) : (-0.5 * si);
            int tp = 0, tn = 0;
            dispara_trampa_conj(zx_f, zy_f, fk, fk_180, umb, &tp, &tn);
            double p_val = seno_grados_rapido(fk * zx_f) * seno_grados_rapido(fk * zy_f);
            if (fabs(fabs(p_val) - umb) > ((lam2 <= 0.86) ? 1e-4 : 0.035)) {
                *np_out = tp ? (lim1 + 1) : tope;
                *nn_out = tn ? (lim1 + 1) : tope;
                return 1;
            }
        }
        return 0;
    }
    double b2 = (cx + 1.0) * (cx + 1.0) + cy2;
    if (b2 < 0.0625) {
        if (lim1 >= tope) { *np_out = tope; *nn_out = tope; return 1; }
        if (b2 <= 0.052) {
            double rx = -3.0 - 4.0 * cx, ry = -4.0 * cy, r_mod = sqrt(rx * rx + ry * ry);
            double sr = sqrt(0.5 * (r_mod + rx)), si = (ry < 0.0) ? -sqrt(0.5 * (r_mod - rx)) : sqrt(0.5 * (r_mod - rx));
            double zx1 = 0.5 * (-1.0 + sr), zy1 = 0.5 * si, zx2 = 0.5 * (-1.0 - sr), zy2 = -0.5 * si;
            int tp1 = 0, tn1 = 0, tp2 = 0, tn2 = 0;
            dispara_trampa_conj(zx1, zy1, fk, fk_180, umb, &tp1, &tn1);
            dispara_trampa_conj(zx2, zy2, fk, fk_180, umb, &tp2, &tn2);
            if (!tp1 && !tn1 && !tp2 && !tn2) {
                double p1 = fabs(seno_grados_rapido(fk * zx1) * seno_grados_rapido(fk * zy1));
                double p2 = fabs(seno_grados_rapido(fk * zx2) * seno_grados_rapido(fk * zy2));
                if (fabs(p1 - umb) > 1e-3 && fabs(p2 - umb) > 1e-3) { *np_out = tope; *nn_out = tope; return 1; }
            }
        }
    }
    return 0;
}

static inline int completar_orbita_escalar(
    const thp_prog_ps4 *prog,
    double cx, double cy, double zx, double zy,
    int i_ini, int n_ini, int lim1, int tope,
    double fk, double fk_180, double thr_f, double umb,
    double bx, double by, int b_pot, int b_paso, int en_fase2)
{
    int n = n_ini;
    const double kxy = prog->coef_kxy;
    const int aq = prog->abs_q, ap = prog->abs_p, azy = prog->abs_zy;
    if (!en_fase2) {
        for (int i = i_ini; i < lim1; i++) {
            double x2 = zx * zx, y2 = zy * zy;
            if (x2 + y2 >= 4.0) return n;
            double y_eff = azy ? fabs(zy) : zy;
            double p = kxy * zx * y_eff;
            if (ap) p = fabs(p);
            double q = x2 - y2;
            if (aq) q = fabs(q);
            zx = q + cx;
            zy = p + cy;
            n++;
            if (lim1 >= tope) {
                if (fabs(zx - bx) + fabs(zy - by) < 1e-11) return tope;
                if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
            } else if ((i & 7) == 7) {
                if (fabs(zx - bx) + fabs(zy - by) < 1e-11) {
                    n += (lim1 - 1 - i);
                    break;
                }
                bx = zx; by = zy;
            }
        }
        if (lim1 >= tope || zx * zx + zy * zy >= 4.0) return n;
        bx = zx; by = zy; b_pot = 2; b_paso = 0; i_ini = lim1;
    }

    for (int i = i_ini; i < tope; i++) {
        double x2 = zx * zx, y2 = zy * zy;
        if (x2 + y2 >= 4.0) return n;
        double y_eff = azy ? fabs(zy) : zy;
        double p = kxy * zx * y_eff;
        if (ap) p = fabs(p);
        double q = x2 - y2;
        if (aq) q = fabs(q);
        zx = q + cx;
        zy = p + cy;
        n++;
        if (dispara_trampa_exacta(zx, zy, fk, fk_180, thr_f, umb)) return n;
        if (fabs(zx - bx) + fabs(zy - by) < 1e-11) return tope;
        if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
    }
    return tope;
}

static inline void evaluar_par_orbita_neon(
    const thp_prog_ps4 *prog, double fk_180, double thr_f,
    double cx0, double cx1, double cy, int *n0_out, int *n1_out)
{
    const int tope = prog->iter_max;
    const int desde = prog->iter_trampa_desde;
    const int lim1 = (desde < tope) ? desde : tope;
    const double fk = prog->frec_trampa_k;
    const double umb = prog->umbral_trampa_u;
    const int es_std = (!prog->abs_q && !prog->abs_p && !prog->abs_zy && fabs(prog->coef_kxy - 2.0) < 1e-9);

    if (es_std && desde >= tope) {
        const double cy2 = cy * cy;
        double q0 = (cx0 - 0.25) * (cx0 - 0.25) + cy2;
        int c0 = (q0 * (q0 + (cx0 - 0.25)) <= 0.25 * cy2) || ((cx0 + 1.0) * (cx0 + 1.0) + cy2 <= 0.0625);
        double q1 = (cx1 - 0.25) * (cx1 - 0.25) + cy2;
        int c1 = (q1 * (q1 + (cx1 - 0.25)) <= 0.25 * cy2) || ((cx1 + 1.0) * (cx1 + 1.0) + cy2 <= 0.0625);
        if (c0 && c1) { *n0_out = tope; *n1_out = tope; return; }
        if (c0) {
            *n0_out = tope;
            *n1_out = completar_orbita_escalar(prog, cx1, cy, 0.0, 0.0, 0, 0, lim1, tope, fk, fk_180, thr_f, umb, 1e30, 1e30, 4, 0, 0);
            return;
        }
        if (c1) {
            *n0_out = completar_orbita_escalar(prog, cx0, cy, 0.0, 0.0, 0, 0, lim1, tope, fk, fk_180, thr_f, umb, 1e30, 1e30, 4, 0, 0);
            *n1_out = tope;
            return;
        }
    }

    const float64x2_t v_cx = {cx0, cx1};
    const float64x2_t v_cy = vdupq_n_f64(cy);
    const float64x2_t v_4 = vdupq_n_f64(4.0);
    const float64x2_t v_eps = vdupq_n_f64(1e-11);
    const float64x2_t v_kxy = vdupq_n_f64(prog->coef_kxy);
    const int aq = prog->abs_q, ap = prog->abs_p, azy = prog->abs_zy;
    float64x2_t zx = vdupq_n_f64(0.0);
    float64x2_t zy = vdupq_n_f64(0.0);
    float64x2_t bx = vdupq_n_f64(1e30);
    float64x2_t by = vdupq_n_f64(1e30);
    int b_pot = 4, b_paso = 0;
    int n = 0;

    for (int i = 0; i < lim1; i++) {
        float64x2_t x2 = vmulq_f64(zx, zx);
        float64x2_t y2 = vmulq_f64(zy, zy);
        uint64x2_t vivo = vcltq_f64(vaddq_f64(x2, y2), v_4);
        uint64_t v0 = vgetq_lane_u64(vivo, 0);
        uint64_t v1 = vgetq_lane_u64(vivo, 1);
        if ((v0 & v1) == 0u) {
            *n0_out = v0 ? completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), i, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 0), vgetq_lane_f64(by, 0), b_pot, b_paso, 0) : n;
            *n1_out = v1 ? completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), i, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 1), vgetq_lane_f64(by, 1), b_pot, b_paso, 0) : n;
            return;
        }
        float64x2_t y_eff = azy ? vabsq_f64(zy) : zy;
        float64x2_t p_v = vmulq_f64(vmulq_f64(zx, y_eff), v_kxy);
        if (ap) p_v = vabsq_f64(p_v);
        float64x2_t q_v = vsubq_f64(x2, y2);
        if (aq) q_v = vabsq_f64(q_v);
        zx = vaddq_f64(q_v, v_cx);
        zy = vaddq_f64(p_v, v_cy);
        n++;

        if (desde >= tope) {
            float64x2_t dist = vaddq_f64(vabsq_f64(vsubq_f64(zx, bx)), vabsq_f64(vsubq_f64(zy, by)));
            uint64x2_t conv = vcltq_f64(dist, v_eps);
            uint64_t c0 = vgetq_lane_u64(conv, 0);
            uint64_t c1 = vgetq_lane_u64(conv, 1);
            if (c0 | c1) {
                if (c0 && c1) { *n0_out = tope; *n1_out = tope; return; }
                if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
                *n0_out = c0 ? tope : completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 0), vgetq_lane_f64(by, 0), b_pot, b_paso, 0);
                *n1_out = c1 ? tope : completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 1), vgetq_lane_f64(by, 1), b_pot, b_paso, 0);
                return;
            }
            if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
        } else if ((i & 7) == 7) {
            float64x2_t dist = vaddq_f64(vabsq_f64(vsubq_f64(zx, bx)), vabsq_f64(vsubq_f64(zy, by)));
            uint64x2_t conv = vcltq_f64(dist, v_eps);
            uint64_t c0 = vgetq_lane_u64(conv, 0);
            uint64_t c1 = vgetq_lane_u64(conv, 1);
            if (c0 | c1) {
                if (c0 && c1) {
                    n += (lim1 - 1 - i);
                    break;
                }
                int n_salto = n + (lim1 - 1 - i);
                *n0_out = c0
                    ? completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), lim1, n_salto, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), 2, 0, 1)
                    : completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), b_pot, b_paso, 0);
                *n1_out = c1
                    ? completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), lim1, n_salto, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), 2, 0, 1)
                    : completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), b_pot, b_paso, 0);
                return;
            }
            bx = zx; by = zy;
        }
    }

    if (desde >= tope) {
        *n0_out = (n >= tope) ? tope : n;
        *n1_out = (n >= tope) ? tope : n;
        return;
    }

    const float64x2_t v_fk180 = vdupq_n_f64(fk_180);
    const float64x2_t v_thrf = vdupq_n_f64(thr_f);
    bx = zx; by = zy; b_pot = 2; b_paso = 0;

    for (int i = lim1; i < tope; i++) {
        float64x2_t x2 = vmulq_f64(zx, zx);
        float64x2_t y2 = vmulq_f64(zy, zy);
        uint64x2_t vivo = vcltq_f64(vaddq_f64(x2, y2), v_4);
        uint64_t v0 = vgetq_lane_u64(vivo, 0);
        uint64_t v1 = vgetq_lane_u64(vivo, 1);
        if ((v0 & v1) == 0u) {
            *n0_out = v0 ? completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), i, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 0), vgetq_lane_f64(by, 0), b_pot, b_paso, 1) : n;
            *n1_out = v1 ? completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), i, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 1), vgetq_lane_f64(by, 1), b_pot, b_paso, 1) : n;
            return;
        }
        float64x2_t y_eff = azy ? vabsq_f64(zy) : zy;
        float64x2_t p_v = vmulq_f64(vmulq_f64(zx, y_eff), v_kxy);
        if (ap) p_v = vabsq_f64(p_v);
        float64x2_t q_v = vsubq_f64(x2, y2);
        if (aq) q_v = vabsq_f64(q_v);
        zx = vaddq_f64(q_v, v_cx);
        zy = vaddq_f64(p_v, v_cy);
        n++;

        float64x2_t tx = vmulq_f64(zx, v_fk180);
        float64x2_t fx = vsubq_f64(tx, vrndnq_f64(tx));
        uint64x2_t cand_x = vcgtq_f64(vabsq_f64(fx), v_thrf);
        uint64_t mx0 = vgetq_lane_u64(cand_x, 0);
        uint64_t mx1 = vgetq_lane_u64(cand_x, 1);
        if (mx0 | mx1) {
            int t0 = mx0 ? dispara_trampa_exacta(vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), fk, fk_180, thr_f, umb) : 0;
            int t1 = mx1 ? dispara_trampa_exacta(vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), fk, fk_180, thr_f, umb) : 0;
            if (t0 | t1) {
                if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
                *n0_out = t0 ? n : completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 0), vgetq_lane_f64(by, 0), b_pot, b_paso, 1);
                *n1_out = t1 ? n : completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 1), vgetq_lane_f64(by, 1), b_pot, b_paso, 1);
                return;
            }
        }

        float64x2_t dist = vaddq_f64(vabsq_f64(vsubq_f64(zx, bx)), vabsq_f64(vsubq_f64(zy, by)));
        uint64x2_t conv = vcltq_f64(dist, v_eps);
        uint64_t c0 = vgetq_lane_u64(conv, 0);
        uint64_t c1 = vgetq_lane_u64(conv, 1);
        if (c0 | c1) {
            if (c0 && c1) { *n0_out = tope; *n1_out = tope; return; }
            if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
            *n0_out = c0 ? tope : completar_orbita_escalar(prog, cx0, cy, vgetq_lane_f64(zx, 0), vgetq_lane_f64(zy, 0), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 0), vgetq_lane_f64(by, 0), b_pot, b_paso, 1);
            *n1_out = c1 ? tope : completar_orbita_escalar(prog, cx1, cy, vgetq_lane_f64(zx, 1), vgetq_lane_f64(zy, 1), i + 1, n, lim1, tope, fk, fk_180, thr_f, umb, vgetq_lane_f64(bx, 1), vgetq_lane_f64(by, 1), b_pot, b_paso, 1);
            return;
        }
        if (++b_paso == b_pot) { bx = zx; by = zy; b_pot <<= 1; b_paso = 0; }
    }
    *n0_out = tope;
    *n1_out = tope;
}

typedef struct thp_tarea_sh1 {
    const thp_prog_ps4 *prog;
    const int32_t *claves_i32;
    const int32_t *coefs_i32;
    const uint8_t *lut_u8;
    const uint8_t *lut_u8_inv;
    const uint8_t (*lut_rgb_orb)[3];
    int perm_ch[3];
    double fk_180, thr_f;
    double im0, im1, im2, im3, im4, im5;
    thp_lienzo_rgb *lienzo;
    int fila_actual;
} thp_tarea_sh1;

static inline int32_t centrar_mod_p(int32_t v, int32_t mod_p, int32_t half_p) {
    int32_t r = v % mod_p;
    if (r < 0) r += mod_p;
    if (r > half_p) r -= mod_p;
    return r;
}

static inline int32_t normalizar_mod_p(int32_t v, int32_t mod_p) {
    int32_t r = v % mod_p;
    if (r < 0) r += mod_p;
    return r;
}

static void *thp_sh1_eval_worker(void *arg) {
    thp_tarea_sh1 *t = (thp_tarea_sh1 *)arg;
    const thp_prog_ps4 *prog = t->prog;
    const int w = t->lienzo->ancho_px, h = t->lienzo->alto_px;
    uint8_t *base_rgb = t->lienzo->rgb24;

    for (;;) {
        int y0 = __atomic_fetch_add(&t->fila_actual, 4, __ATOMIC_RELAXED);
        if (y0 >= h) break;
        int y1 = (y0 + 4 <= h) ? (y0 + 4) : h;

        if (prog->clase == THP_FN_MODULAR_NET) {
            const int nr = prog->num_rondas;
            const int32_t mod_p = prog->modulo_p, half_p = mod_p >> 1;
            const int32_t *kci = t->claves_i32, *cci = t->coefs_i32;
            const uint32_t *kcu = prog->claves_ronda, *ccu = prog->coefs_ronda;
            const uint8_t *tcr = prog->tipos_ronda;
            const uint8_t *lut_u8 = t->lut_u8, *lut_inv = t->lut_u8_inv;
            const int c0 = t->perm_ch[0], c1 = t->perm_ch[1], c2 = t->perm_ch[2];
            const int32_t mult_m = (int32_t)llround(2147483648.0 / (double)mod_p);
            const int32x4_t vP = vdupq_n_s32(mod_p), vM = vdupq_n_s32(mult_m);
            const int32x4_t vZero = vdupq_n_s32(0), vMaskP2 = vdupq_n_s32(prog->modulo_p2 - 1);
            int r_split = nr;
            for (int r = 0; r < nr; r++) { if (tcr[r] != 0) { r_split = r; break; } }

            for (int py = y0; py < y1; py++) {
                double py_d = (double)(h - 1 - py) + 0.5;
                uint8_t *fila = base_rgb + (size_t)py * (size_t)w * 3u;
                for (int px = 0; px < w; px += 16) {
                    int bw = (px + 16 <= w) ? 16 : (w - px);
                    int32_t xi[16], yi[16];
                    for (int l = 0; l < 16; l++) {
                        int pxl = (l < bw) ? (px + l) : px;
                        double px_d = (double)pxl + 0.5;
                        xi[l] = centrar_mod_p((int32_t)floor(px_d * t->im0 + py_d * t->im2 + t->im4), mod_p, half_p);
                        yi[l] = centrar_mod_p((int32_t)floor(px_d * t->im1 + py_d * t->im3 + t->im5), mod_p, half_p);
                    }
                    int32x4_t ix0 = vld1q_s32(xi+0), ix1 = vld1q_s32(xi+4), ix2 = vld1q_s32(xi+8), ix3 = vld1q_s32(xi+12);
                    int32x4_t iy0 = vld1q_s32(yi+0), iy1 = vld1q_s32(yi+4), iy2 = vld1q_s32(yi+8), iy3 = vld1q_s32(yi+12);
                    int r = 0;
                    for (; r + 1 < r_split; r += 2) {
                        int32_t ci0 = cci[r]; int32x4_t ivk0 = vdupq_n_s32(kci[r]), ivc0 = vdupq_n_s32(ci0);
                        uint32x4_t vm0 = vdupq_n_u32(ci0 ? 0xFFFFFFFFu : 0u);
                        int32x4_t is0 = vmlaq_s32(vaddq_s32(ix0, ivk0), iy0, vbslq_s32(vm0, ivc0, iy0));
                        int32x4_t is1 = vmlaq_s32(vaddq_s32(ix1, ivk0), iy1, vbslq_s32(vm0, ivc0, iy1));
                        int32x4_t is2 = vmlaq_s32(vaddq_s32(ix2, ivk0), iy2, vbslq_s32(vm0, ivc0, iy2));
                        int32x4_t is3 = vmlaq_s32(vaddq_s32(ix3, ivk0), iy3, vbslq_s32(vm0, ivc0, iy3));
                        ix0 = vmlsq_s32(is0, vqrdmulhq_s32(is0, vM), vP); ix1 = vmlsq_s32(is1, vqrdmulhq_s32(is1, vM), vP);
                        ix2 = vmlsq_s32(is2, vqrdmulhq_s32(is2, vM), vP); ix3 = vmlsq_s32(is3, vqrdmulhq_s32(is3, vM), vP);

                        int32_t ci1 = cci[r+1]; int32x4_t ivk1 = vdupq_n_s32(kci[r+1]), ivc1 = vdupq_n_s32(ci1);
                        uint32x4_t vm1 = vdupq_n_u32(ci1 ? 0xFFFFFFFFu : 0u);
                        int32x4_t iu0 = vmlaq_s32(vaddq_s32(iy0, ivk1), ix0, vbslq_s32(vm1, ivc1, ix0));
                        int32x4_t iu1 = vmlaq_s32(vaddq_s32(iy1, ivk1), ix1, vbslq_s32(vm1, ivc1, ix1));
                        int32x4_t iu2 = vmlaq_s32(vaddq_s32(iy2, ivk1), ix2, vbslq_s32(vm1, ivc1, ix2));
                        int32x4_t iu3 = vmlaq_s32(vaddq_s32(iy3, ivk1), ix3, vbslq_s32(vm1, ivc1, ix3));
                        iy0 = vmlsq_s32(iu0, vqrdmulhq_s32(iu0, vM), vP); iy1 = vmlsq_s32(iu1, vqrdmulhq_s32(iu1, vM), vP);
                        iy2 = vmlsq_s32(iu2, vqrdmulhq_s32(iu2, vM), vP); iy3 = vmlsq_s32(iu3, vqrdmulhq_s32(iu3, vM), vP);
                    }
                    for (; r < r_split; r++) {
                        int32_t ci0 = cci[r]; int32x4_t ivk0 = vdupq_n_s32(kci[r]), ivc0 = vdupq_n_s32(ci0);
                        uint32x4_t vm0 = vdupq_n_u32(ci0 ? 0xFFFFFFFFu : 0u);
                        int32x4_t is0 = vmlaq_s32(vaddq_s32(ix0, ivk0), iy0, vbslq_s32(vm0, ivc0, iy0));
                        int32x4_t is1 = vmlaq_s32(vaddq_s32(ix1, ivk0), iy1, vbslq_s32(vm0, ivc0, iy1));
                        int32x4_t is2 = vmlaq_s32(vaddq_s32(ix2, ivk0), iy2, vbslq_s32(vm0, ivc0, iy2));
                        int32x4_t is3 = vmlaq_s32(vaddq_s32(ix3, ivk0), iy3, vbslq_s32(vm0, ivc0, iy3));
                        int32x4_t nx0 = vmlsq_s32(is0, vqrdmulhq_s32(is0, vM), vP), nx1 = vmlsq_s32(is1, vqrdmulhq_s32(is1, vM), vP);
                        int32x4_t nx2 = vmlsq_s32(is2, vqrdmulhq_s32(is2, vM), vP), nx3 = vmlsq_s32(is3, vqrdmulhq_s32(is3, vM), vP);
                        ix0 = iy0; iy0 = nx0; ix1 = iy1; iy1 = nx1; ix2 = iy2; iy2 = nx2; ix3 = iy3; iy3 = nx3;
                    }
                    if (r < nr) {
                        ix0 = vaddq_s32(ix0, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(ix0, vZero)), vP));
                        ix1 = vaddq_s32(ix1, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(ix1, vZero)), vP));
                        ix2 = vaddq_s32(ix2, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(ix2, vZero)), vP));
                        ix3 = vaddq_s32(ix3, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(ix3, vZero)), vP));
                        iy0 = vaddq_s32(iy0, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(iy0, vZero)), vP));
                        iy1 = vaddq_s32(iy1, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(iy1, vZero)), vP));
                        iy2 = vaddq_s32(iy2, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(iy2, vZero)), vP));
                        iy3 = vaddq_s32(iy3, vandq_s32(vreinterpretq_s32_u32(vcltq_s32(iy3, vZero)), vP));
                        for (; r < nr; r++) {
                            int32_t cu = (int32_t)ccu[r];
                            int32x4_t ivk = vdupq_n_s32((int32_t)kcu[r]), ivc = vdupq_n_s32(cu);
                            uint32x4_t vmc = vdupq_n_u32(cu ? 0xFFFFFFFFu : 0u);
                            int32x4_t f0 = vmlaq_s32(ivk, iy0, vbslq_s32(vmc, ivc, iy0));
                            int32x4_t f1 = vmlaq_s32(ivk, iy1, vbslq_s32(vmc, ivc, iy1));
                            int32x4_t f2 = vmlaq_s32(ivk, iy2, vbslq_s32(vmc, ivc, iy2));
                            int32x4_t f3 = vmlaq_s32(ivk, iy3, vbslq_s32(vmc, ivc, iy3));
                            if (tcr[r] == 2u) {
                                f0 = veorq_s32(f0, ix0); f1 = veorq_s32(f1, ix1);
                                f2 = veorq_s32(f2, ix2); f3 = veorq_s32(f3, ix3);
                            } else {
                                f0 = vaddq_s32(f0, ix0); f1 = vaddq_s32(f1, ix1);
                                f2 = vaddq_s32(f2, ix2); f3 = vaddq_s32(f3, ix3);
                            }
                            f0 = vandq_s32(f0, vMaskP2); f1 = vandq_s32(f1, vMaskP2);
                            f2 = vandq_s32(f2, vMaskP2); f3 = vandq_s32(f3, vMaskP2);
                            ix0 = iy0; iy0 = f0; ix1 = iy1; iy1 = f1;
                            ix2 = iy2; iy2 = f2; ix3 = iy3; iy3 = f3;
                        }
                    }
                    int32_t rx[16], ry[16];
                    vst1q_s32(rx+0, ix0); vst1q_s32(ry+0, iy0); vst1q_s32(rx+4, ix1); vst1q_s32(ry+4, iy1);
                    vst1q_s32(rx+8, ix2); vst1q_s32(ry+8, iy2); vst1q_s32(rx+12, ix3); vst1q_s32(ry+12, iy3);
                    int32_t mod_end = (r_split < nr) ? prog->modulo_p2 : mod_p;
                    for (int l = 0; l < bw; l++) {
                        int32_t vx = normalizar_mod_p(rx[l], mod_end), vy = normalizar_mod_p(ry[l], mod_end);
                        uint8_t ch[3] = { lut_u8[vx], lut_u8[vy], lut_inv[vx] };
                        fila[(px + l) * 3 + 0] = ch[c0]; fila[(px + l) * 3 + 1] = ch[c1]; fila[(px + l) * 3 + 2] = ch[c2];
                    }
                }
            }
        } else if (prog->clase == THP_FN_COMPLEX_DYN) {
            const uint8_t (*lut_rgb)[3] = t->lut_rgb_orb;
            const double fk = prog->frec_trampa_k, fk_180 = t->fk_180, thr_f = t->thr_f, umb = prog->umbral_trampa_u;
            const int tope = prog->iter_max;
            const int es_std = (!prog->abs_q && !prog->abs_p && !prog->abs_zy && fabs(prog->coef_kxy - 2.0) < 1e-9);
            for (int py = y0; py < y1; py++) {
                double py_d = (double)(h - 1 - py) + 0.5;
                uint8_t *fila = base_rgb + (size_t)py * (size_t)w * 3u;
                for (int px = 0; px + 2 <= w; px += 2) {
                    double p0 = (double)px + 0.5, p1 = (double)(px + 1) + 0.5;
                    double cx0 = p0 * t->im0 + py_d * t->im2 + t->im4, cy0 = p0 * t->im1 + py_d * t->im3 + t->im5;
                    double cx1 = p1 * t->im0 + py_d * t->im2 + t->im4, cy1 = p1 * t->im1 + py_d * t->im3 + t->im5;
                    int n0 = 0, n1 = 0, d0 = 0, d1 = 0;
                    const int lim1 = (prog->iter_trampa_desde < tope) ? prog->iter_trampa_desde : tope;
                    if (fabs(cy0 - cy1) < 1e-12) {
                        int ok0 = es_std ? resolver_cardioide_conj_o1(cx0, cy0, lim1, tope, fk, fk_180, umb, &n0, &d0) : 0;
                        int ok1 = es_std ? resolver_cardioide_conj_o1(cx1, cy0, lim1, tope, fk, fk_180, umb, &n1, &d1) : 0;
                        if (!ok0 && !ok1) evaluar_par_orbita_neon(prog, fk_180, thr_f, cx0, cx1, cy0, &n0, &n1);
                        else if (!ok0) n0 = completar_orbita_escalar(prog, cx0, cy0, 0.0, 0.0, 0, 0, lim1, tope, fk, fk_180, thr_f, umb, 1e30, 1e30, 4, 0, 0);
                        else if (!ok1) n1 = completar_orbita_escalar(prog, cx1, cy0, 0.0, 0.0, 0, 0, lim1, tope, fk, fk_180, thr_f, umb, 1e30, 1e30, 4, 0, 0);
                    } else {
                        int ok0 = es_std ? resolver_cardioide_conj_o1(cx0, cy0, lim1, tope, fk, fk_180, umb, &n0, &d0) : 0;
                        int ok1 = es_std ? resolver_cardioide_conj_o1(cx1, cy1, lim1, tope, fk, fk_180, umb, &n1, &d1) : 0;
                        if (!ok0) n0 = completar_orbita_escalar(prog, cx0, cy0, 0.0, 0.0, 0, 0, lim1, tope, fk, fk_180, thr_f, umb, 1e30, 1e30, 4, 0, 0);
                        if (!ok1) n1 = completar_orbita_escalar(prog, cx1, cy1, 0.0, 0.0, 0, 0, lim1, tope, fk, fk_180, thr_f, umb, 1e30, 1e30, 4, 0, 0);
                    }
                    if (n0 > tope) n0 = tope;
                    if (n1 > tope) n1 = tope;
                    for (int c = 0; c < 3; c++) {
                        fila[px * 3 + c] = lut_rgb[n0][c];
                        fila[(px + 1) * 3 + c] = lut_rgb[n1][c];
                    }
                }
            }
        }
    }
    return NULL;
}

int thp_renderizar_sombreado_t1(const thp_documento *doc, int id_sh, const double ctm[6], thp_lienzo_rgb *lienzo) {
    thp_vista vsh = thp_resolver_objeto(doc, id_sh);
    if (!vsh.ptr) return -1;
    int id_fn = thp_leer_ref_clave(vsh, "/Function");
    if (id_fn <= 0) return -1;
    size_t tam_fn = 0; thp_vista vdic_fn = {NULL, 0};
    uint8_t *codigo_fn = thp_extraer_flujo_objeto(doc, id_fn, &tam_fn, &vdic_fn);
    if (!codigo_fn) return -1;
    thp_prog_ps4 prog;
    if (thp_ps4_classify_ast(codigo_fn, tam_fn, &prog) != 0) { free(codigo_fn); return -1; }
    free(codigo_fn);
    double sh_m[6] = {1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
    (void)thp_leer_vector_reales(doc, vsh, "/Matrix", sh_m, 6);
    double m0 = sh_m[0]*ctm[0] + sh_m[1]*ctm[2], m1 = sh_m[0]*ctm[1] + sh_m[1]*ctm[3];
    double m2 = sh_m[2]*ctm[0] + sh_m[3]*ctm[2], m3 = sh_m[2]*ctm[1] + sh_m[3]*ctm[3];
    double m4 = sh_m[4]*ctm[0] + sh_m[5]*ctm[2] + ctm[4], m5 = sh_m[4]*ctm[1] + sh_m[5]*ctm[3] + ctm[5];
    double det = m0 * m3 - m1 * m2;
    if (fabs(det) < 1e-18) { free(prog.claves_ronda); free(prog.coefs_ronda); free(prog.tipos_ronda); return -1; }
    double inv_det = 1.0 / det;
    double im0 = m3*inv_det, im1 = -m1*inv_det, im2 = -m2*inv_det, im3 = m0*inv_det;
    double im4 = (m2*m5 - m3*m4)*inv_det, im5 = (m1*m4 - m0*m5)*inv_det;
    int32_t *claves_i = NULL, *coefs_i = NULL;
    uint8_t *lut_u8 = NULL, *lut_u8_inv = NULL; uint8_t (*lut_rgb_orb)[3] = NULL;
    int perm_ch[3] = {0, 1, 2}; double fk_180 = 0.0, thr_f = 0.0;
    if (prog.clase == THP_FN_MODULAR_NET) {
        int32_t mod_p = prog.modulo_p, half_p = mod_p >> 1;
        int32_t lut_max = (prog.div_salida + 1 > mod_p) ? (prog.div_salida + 1) : mod_p;
        if (lut_max < prog.modulo_p2) lut_max = prog.modulo_p2;
        claves_i = (int32_t *)malloc((size_t)prog.num_rondas * sizeof(int32_t));
        coefs_i  = (int32_t *)malloc((size_t)prog.num_rondas * sizeof(int32_t));
        lut_u8 = (uint8_t *)malloc((size_t)lut_max); lut_u8_inv = (uint8_t *)malloc((size_t)lut_max);
        for (int r = 0; r < prog.num_rondas; r++) {
            claves_i[r] = centrar_mod_p((int32_t)prog.claves_ronda[r], mod_p, half_p);
            coefs_i[r]  = (prog.coefs_ronda[r] == 0u) ? 0 : centrar_mod_p((int32_t)prog.coefs_ronda[r], mod_p, half_p);
        }
        for (int32_t v = 0; v < lut_max; v++) {
            double rf = (double)v / (double)prog.div_salida;
            lut_u8[v] = cuantizar_u8(rf); lut_u8_inv[v] = cuantizar_u8(1.0 - rf);
        }
        double st[64] = {100.0, 200.0}; int sp = 2;
        thp_ps4_exec_tokens(prog.epilogo_ps, prog.epilogo_ps + strlen(prog.epilogo_ps), st, &sp);
        if (sp >= 3) {
            double ref_v[3] = { 100.0 / (double)prog.div_salida, 200.0 / (double)prog.div_salida, 1.0 - 100.0 / (double)prog.div_salida };
            for (int c = 0; c < 3; c++) for (int k = 0; k < 3; k++) if (fabs(st[sp - 3 + c] - ref_v[k]) < 1e-6) perm_ch[c] = k;
        }
    } else if (prog.clase == THP_FN_COMPLEX_DYN) {
        int tope = prog.iter_max;
        lut_rgb_orb = (uint8_t (*)[3])malloc((size_t)(tope + 1) * 3u);
        for (int n = 0; n <= tope; n++) {
            double st[64] = {0.0, 0.0, (double)n, 0.0, 0.0}; int sp = 5;
            thp_ps4_exec_tokens(prog.epilogo_ps, prog.epilogo_ps + strlen(prog.epilogo_ps), st, &sp);
            for (int c = 0; c < 3; c++) lut_rgb_orb[n][c] = (sp >= 3) ? cuantizar_u8(st[sp - 3 + c]) : 0u;
        }
        fk_180 = prog.frec_trampa_k * (1.0 / 180.0);
        if (prog.umbral_trampa_u > 0.0 && prog.umbral_trampa_u < 1.0) {
            thr_f = asin(prog.umbral_trampa_u) / 3.14159265358979323846264338327950288 - 1e-12;
            if (thr_f < 0.0) thr_f = 0.0;
        }
    }
    thp_tarea_sh1 tarea = { &prog, claves_i, coefs_i, lut_u8, lut_u8_inv, (const uint8_t (*)[3])lut_rgb_orb, {perm_ch[0], perm_ch[1], perm_ch[2]}, fk_180, thr_f, im0, im1, im2, im3, im4, im5, lienzo, 0 };
    long n_cpus = sysconf(_SC_NPROCESSORS_ONLN); int nh = (n_cpus > 1 && n_cpus <= 32) ? (int)n_cpus : 2;
    pthread_t hilos[32];
    for (int i = 1; i < nh; i++) pthread_create(&hilos[i], NULL, thp_sh1_eval_worker, &tarea);
    thp_sh1_eval_worker(&tarea);
    for (int i = 1; i < nh; i++) pthread_join(hilos[i], NULL);
    free(claves_i); free(coefs_i); free(lut_u8); free(lut_u8_inv); free(lut_rgb_orb); free(prog.claves_ronda); free(prog.coefs_ronda); free(prog.tipos_ronda);
    return 0;
}
