/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
/* Full ITU-T T.88 (JBIG2) decoder: MQ arithmetic, Huffman (B.1-B.15 + custom),
 * MMR (T.6), Generic, Refinement, Pattern, Halftone, Symbol Dict, Text Region,
 * Page Striping, Random-Access & File-Header support, DoS-safe. */
#include "thp_interno.h"
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>

#define JB2_MAX_DIM     524288
#define JB2_MAX_PIXELS  (64u * 1024u * 1024u)
#define JB2_MAX_SYMS    300000
#define JB2_MAX_SEGS    65536

/* ===================== BITMAP ===================== */
typedef struct {
    int w, h;
    uint8_t *px; /* 1 byte per pixel: 0 = white, 1 = black */
} jb2_bm;

static jb2_bm *jb2_bm_new(int w, int h, uint8_t fill) {
    if (w < 0 || h < 0 || w > 4194304 || h > 65536) return NULL;
    uint64_t np = (uint64_t)w * (uint64_t)h;
    if (np > JB2_MAX_PIXELS) return NULL;
    jb2_bm *b = (jb2_bm *)calloc(1, sizeof(jb2_bm));
    if (!b) return NULL;
    b->w = w; b->h = h;
    if (np > 0) {
        b->px = (uint8_t *)malloc((size_t)np);
        if (!b->px) { free(b); return NULL; }
        memset(b->px, fill ? 1 : 0, (size_t)np);
    }
    return b;
}

static void jb2_bm_free(jb2_bm *b) {
    if (!b) return;
    free(b->px);
    free(b);
}

static int jb2_bm_resize_h(jb2_bm *b, int new_h, uint8_t fill) {
    if (!b || new_h <= b->h) return 1;
    if (new_h > JB2_MAX_DIM) return 0;
    uint64_t np = (uint64_t)b->w * (uint64_t)new_h;
    if (np > JB2_MAX_PIXELS) return 0;
    uint8_t *npx = (uint8_t *)realloc(b->px, (size_t)(np ? np : 1));
    if (!npx) return 0;
    uint64_t old_np = (uint64_t)b->w * (uint64_t)b->h;
    if (np > old_np) memset(npx + old_np, fill ? 1 : 0, (size_t)(np - old_np));
    b->px = npx;
    b->h = new_h;
    return 1;
}

static inline uint8_t jb2_get(const jb2_bm *b, int x, int y) {
    if (!b || !b->px || x < 0 || y < 0 || x >= b->w || y >= b->h) return 0;
    return b->px[(size_t)y * (size_t)b->w + (size_t)x];
}

static void jb2_compose(jb2_bm *dst, const jb2_bm *src, int dx, int dy, int op) {
    if (!dst || !dst->px || !src || !src->px || src->w <= 0 || src->h <= 0) return;
    int x0 = dx < 0 ? -dx : 0;
    int y0 = dy < 0 ? -dy : 0;
    if (dx >= dst->w || dy >= dst->h || (int64_t)dx + src->w <= 0 || (int64_t)dy + src->h <= 0) return;
    int x1 = ((int64_t)dx + src->w > dst->w) ? (int)((int64_t)dst->w - dx) : src->w;
    int y1 = ((int64_t)dy + src->h > dst->h) ? (int)((int64_t)dst->h - dy) : src->h;
    if (x0 >= x1 || y0 >= y1) return;
    for (int y = y0; y < y1; y++) {
        uint8_t *dr = dst->px + (size_t)(dy + y) * (size_t)dst->w + (size_t)(dx + x0);
        const uint8_t *sr = src->px + (size_t)y * (size_t)src->w + (size_t)x0;
        int n = x1 - x0;
        switch (op) {
            case 0: /* OR */
                for (int i = 0; i < n; i++) dr[i] |= sr[i];
                break;
            case 1: /* AND */
                for (int i = 0; i < n; i++) dr[i] &= sr[i];
                break;
            case 2: /* XOR */
                for (int i = 0; i < n; i++) dr[i] ^= sr[i];
                break;
            case 3: /* XNOR */
                for (int i = 0; i < n; i++) dr[i] = (uint8_t)((dr[i] ^ sr[i]) ^ 1u);
                break;
            case 4: /* REPLACE */
            default:
                memcpy(dr, sr, (size_t)n);
                break;
        }
    }
}

static inline uint32_t jb2_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline uint16_t jb2_u16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static inline int32_t jb2_s32(const uint8_t *p) {
    return (int32_t)jb2_u32(p);
}

/* ===================== MQ ARITHMETIC DECODER (ANNEX E) ===================== */
typedef struct {
    uint16_t qe;
    uint8_t nmps, nlps, sw;
} jb2_qe_t;

static const jb2_qe_t JB2_QE[47] = {
    {0x5601,1,1,1},{0x3401,2,6,0},{0x1801,3,9,0},{0x0AC1,4,12,0},
    {0x0521,5,29,0},{0x0221,38,33,0},{0x5601,7,6,1},{0x5401,8,14,0},
    {0x4801,9,14,0},{0x3801,10,14,0},{0x3001,11,17,0},{0x2401,12,18,0},
    {0x1C01,13,20,0},{0x1601,29,21,0},{0x5601,15,14,1},{0x5401,16,14,0},
    {0x5101,17,15,0},{0x4801,18,16,0},{0x3801,19,17,0},{0x3401,20,18,0},
    {0x3001,21,19,0},{0x2801,22,19,0},{0x2401,23,20,0},{0x2201,24,21,0},
    {0x1C01,25,22,0},{0x1801,26,23,0},{0x1601,27,24,0},{0x1401,28,25,0},
    {0x1201,29,26,0},{0x1101,30,27,0},{0x0AC1,31,28,0},{0x09C1,32,29,0},
    {0x08A1,33,30,0},{0x0521,34,31,0},{0x0441,35,32,0},{0x02A1,36,33,0},
    {0x0221,37,34,0},{0x0141,38,35,0},{0x0111,39,36,0},{0x0085,40,37,0},
    {0x0049,41,38,0},{0x0025,42,39,0},{0x0015,43,40,0},{0x0009,44,41,0},
    {0x0005,45,42,0},{0x0001,45,43,0},{0x5601,46,46,0}
};

typedef struct {
    const uint8_t *buf;
    size_t len, pos;
    uint32_t C, A;
    int CT;
    uint8_t B;
    int eof;
} jb2_mq;

static void jb2_mq_bytein(jb2_mq *m) {
    if (m->B == 0xFF) {
        uint8_t b1 = (m->pos < m->len) ? m->buf[m->pos] : 0xFF;
        if (b1 > 0x8F) {
            m->C += 0xFF00u;
            m->CT = 8;
        } else {
            m->B = b1;
            if (m->pos < m->len) m->pos++;
            m->C += (uint32_t)m->B << 9;
            m->CT = 7;
        }
    } else {
        if (m->pos < m->len) {
            m->B = m->buf[m->pos++];
            m->C += (uint32_t)m->B << 8;
            m->CT = 8;
        } else {
            m->B = 0xFF;
            m->C += 0xFF00u;
            m->CT = 8;
            m->eof = 1;
        }
    }
}

static void jb2_mq_init(jb2_mq *m, const uint8_t *data, size_t len) {
    memset(m, 0, sizeof(*m));
    m->buf = data;
    m->len = len;
    if (len > 0) {
        m->B = data[0];
        m->pos = 1;
    } else {
        m->B = 0xFF;
        m->pos = 0;
        m->eof = 1;
    }
    m->C = (uint32_t)m->B << 16;
    jb2_mq_bytein(m);
    m->C <<= 7;
    m->CT -= 7;
    m->A = 0x8000u;
}

static inline int jb2_mq_dec(jb2_mq *m, uint8_t *cx) {
    uint8_t st = *cx & 0x7Fu;
    uint8_t mps = (*cx >> 7) & 1u;
    uint32_t qe = JB2_QE[st].qe;
    m->A -= qe;
    int d;
    if ((m->C >> 16) < qe) {
        if (m->A < qe) {
            m->A = qe;
            d = mps;
            st = JB2_QE[st].nmps;
        } else {
            m->A = qe;
            d = mps ^ 1;
            if (JB2_QE[st].sw) mps ^= 1;
            st = JB2_QE[st].nlps;
        }
        *cx = (uint8_t)((mps << 7) | st);
        do {
            if (m->CT == 0) jb2_mq_bytein(m);
            m->A <<= 1;
            m->C <<= 1;
            m->CT--;
        } while ((m->A & 0x8000u) == 0);
    } else {
        m->C -= qe << 16;
        if ((m->A & 0x8000u) == 0) {
            if (m->A < qe) {
                d = mps ^ 1;
                if (JB2_QE[st].sw) mps ^= 1;
                st = JB2_QE[st].nlps;
            } else {
                d = mps;
                st = JB2_QE[st].nmps;
            }
            *cx = (uint8_t)((mps << 7) | st);
            do {
                if (m->CT == 0) jb2_mq_bytein(m);
                m->A <<= 1;
                m->C <<= 1;
                m->CT--;
            } while ((m->A & 0x8000u) == 0);
        } else {
            d = mps;
        }
    }
    return d;
}

static int64_t jb2_mq_int(jb2_mq *m, uint8_t cx[512], int *oob) {
    uint32_t prev = 1;
    int s = jb2_mq_dec(m, &cx[prev]);
    prev = (prev << 1) | (uint32_t)s;

    int nbits = 0;
    int64_t offset = 0;
    int b = jb2_mq_dec(m, &cx[prev]); prev = (prev << 1) | (uint32_t)b;
    if (b == 0) {
        nbits = 2; offset = 0;
    } else {
        b = jb2_mq_dec(m, &cx[prev]); prev = (prev << 1) | (uint32_t)b;
        if (b == 0) {
            nbits = 4; offset = 4;
        } else {
            b = jb2_mq_dec(m, &cx[prev]); prev = (prev << 1) | (uint32_t)b;
            if (b == 0) {
                nbits = 6; offset = 20;
            } else {
                b = jb2_mq_dec(m, &cx[prev]); prev = (prev << 1) | (uint32_t)b;
                if (b == 0) {
                    nbits = 8; offset = 84;
                } else {
                    b = jb2_mq_dec(m, &cx[prev]); prev = (prev << 1) | (uint32_t)b;
                    if (b == 0) {
                        nbits = 12; offset = 340;
                    } else {
                        nbits = 32; offset = 4436;
                    }
                }
            }
        }
    }
    uint64_t v = 0;
    for (int i = 0; i < nbits; i++) {
        int bit = jb2_mq_dec(m, &cx[prev]);
        v = (v << 1) | (uint64_t)bit;
        if (prev < 256u) prev = (prev << 1) | (uint32_t)bit;
        else prev = (((prev << 1) | (uint32_t)bit) & 511u) | 256u;
    }
    int64_t val = (int64_t)v + offset;
    if (s == 1 && val == 0) {
        if (oob) *oob = 1;
        return 0;
    }
    if (oob) *oob = 0;
    return s ? -val : val;
}

static uint32_t jb2_mq_iaid(jb2_mq *m, uint8_t *cx, int code_len) {
    uint32_t prev = 1;
    for (int i = 0; i < code_len; i++) {
        int b = jb2_mq_dec(m, &cx[prev]);
        prev = (prev << 1) | (uint32_t)b;
    }
    return prev - (1u << code_len);
}

/* ===================== BITSTREAM & HUFFMAN (ANNEX B) ===================== */
typedef struct {
    const uint8_t *buf;
    size_t len;
    size_t bitpos;
} jb2_bits;

static inline void jb2_bits_init(jb2_bits *bs, const uint8_t *data, size_t len) {
    bs->buf = data; bs->len = len; bs->bitpos = 0;
}
static inline int jb2_bits_eof(const jb2_bits *bs) {
    return (bs->bitpos >> 3) >= bs->len;
}
static inline int jb2_bits_read1(jb2_bits *bs) {
    size_t bp = bs->bitpos >> 3;
    if (bp >= bs->len) return 0;
    int bit = (bs->buf[bp] >> (7 - (bs->bitpos & 7))) & 1;
    bs->bitpos++;
    return bit;
}
static inline uint32_t jb2_bits_read(jb2_bits *bs, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) v = (v << 1) | (uint32_t)jb2_bits_read1(bs);
    return v;
}
static inline void jb2_bits_align(jb2_bits *bs) {
    bs->bitpos = (bs->bitpos + 7u) & ~7u;
}
static inline size_t jb2_bits_bytepos(const jb2_bits *bs) {
    return (bs->bitpos + 7u) >> 3;
}

typedef struct {
    int64_t range_low;
    int pref_len;
    int range_len;
    uint8_t is_oob;
    uint8_t is_lower;
    uint32_t code;
} jb2_hline;

typedef struct {
    int left, right, line_idx;
} jb2_hnode;

typedef struct {
    jb2_hline *lines;
    int n_lines;
    int has_oob;
    jb2_hnode *tree;
    int n_nodes, cap_nodes;
} jb2_htab;

static void jb2_htab_free(jb2_htab *t) {
    if (!t) return;
    free(t->lines);
    free(t->tree);
    free(t);
}

static int jb2_htab_add_node(jb2_htab *t) {
    if (t->n_nodes >= t->cap_nodes) {
        int nc = t->cap_nodes ? t->cap_nodes * 2 : 64;
        jb2_hnode *nt = (jb2_hnode *)realloc(t->tree, (size_t)nc * sizeof(jb2_hnode));
        if (!nt) return -1;
        t->tree = nt;
        t->cap_nodes = nc;
    }
    int id = t->n_nodes++;
    t->tree[id].left = -1;
    t->tree[id].right = -1;
    t->tree[id].line_idx = -1;
    return id;
}

static void jb2_htab_assign_codes(jb2_htab *t) {
    int max_len = 0;
    for (int i = 0; i < t->n_lines; i++) {
        if (t->lines[i].pref_len > max_len) max_len = t->lines[i].pref_len;
    }
    if (max_len == 0 || max_len > 32) return;
    uint32_t len_cnt[33] = {0};
    for (int i = 0; i < t->n_lines; i++) {
        if (t->lines[i].pref_len > 0 && t->lines[i].pref_len <= 32)
            len_cnt[t->lines[i].pref_len]++;
    }
    uint32_t first_code[33] = {0};
    uint32_t cur = 0;
    for (int l = 1; l <= max_len; l++) {
        cur = (cur + len_cnt[l - 1]) << 1;
        first_code[l] = cur;
    }
    free(t->tree);
    t->tree = NULL; t->n_nodes = 0; t->cap_nodes = 0;
    if (jb2_htab_add_node(t) < 0) return;
    for (int i = 0; i < t->n_lines; i++) {
        int l = t->lines[i].pref_len;
        if (l > 0 && l <= 32) {
            uint32_t code = first_code[l]++;
            t->lines[i].code = code;
            int node = 0;
            for (int b = l - 1; b >= 0; b--) {
                int bit = (int)((code >> b) & 1u);
                int next = bit ? t->tree[node].right : t->tree[node].left;
                if (next < 0) {
                    next = jb2_htab_add_node(t);
                    if (next < 0) return;
                    if (bit) t->tree[node].right = next;
                    else t->tree[node].left = next;
                }
                node = next;
            }
            t->tree[node].line_idx = i;
        }
    }
}

static jb2_htab *jb2_htab_from_spec(const jb2_hline *spec, int n) {
    jb2_htab *t = (jb2_htab *)calloc(1, sizeof(jb2_htab));
    if (!t) return NULL;
    t->lines = (jb2_hline *)malloc((size_t)n * sizeof(jb2_hline));
    if (!t->lines) { free(t); return NULL; }
    memcpy(t->lines, spec, (size_t)n * sizeof(jb2_hline));
    t->n_lines = n;
    for (int i = 0; i < n; i++) if (spec[i].is_oob) t->has_oob = 1;
    jb2_htab_assign_codes(t);
    return t;
}

static int64_t jb2_huff_dec(jb2_bits *bs, const jb2_htab *t, int *oob) {
    if (oob) *oob = 0;
    if (!t || !t->tree || t->n_nodes == 0) { if (oob) *oob = 1; return 0; }
    int node = 0;
    for (int len = 1; len <= 32; len++) {
        if (jb2_bits_eof(bs)) { if (oob) *oob = 1; return 0; }
        int bit = jb2_bits_read1(bs);
        node = bit ? t->tree[node].right : t->tree[node].left;
        if (node < 0) { if (oob) *oob = 1; return 0; }
        int idx = t->tree[node].line_idx;
        if (idx >= 0) {
            const jb2_hline *ln = &t->lines[idx];
            if (ln->is_oob) {
                if (oob) *oob = 1;
                return 0;
            }
            uint32_t extra = ln->range_len > 0 ? jb2_bits_read(bs, ln->range_len) : 0;
            if (ln->is_lower) return ln->range_low - (int64_t)extra;
            return ln->range_low + (int64_t)extra;
        }
    }
    if (oob) *oob = 1;
    return 0;
}

static jb2_htab *jb2_std_htab(int id) {
    static const jb2_hline B1[] = {
        {0,1,4,0,0,0},{16,2,8,0,0,0},{272,3,16,0,0,0},{65808,3,32,0,0,0}
    };
    static const jb2_hline B2[] = {
        {0,1,0,0,0,0},{1,2,0,0,0,0},{2,3,0,0,0,0},{3,4,3,0,0,0},
        {11,5,6,0,0,0},{75,6,32,0,0,0},{0,6,0,1,0,0}
    };
    static const jb2_hline B3[] = {
        {-256,8,8,0,0,0},{0,1,0,0,0,0},{1,2,0,0,0,0},{2,3,0,0,0,0},
        {3,4,3,0,0,0},{11,5,6,0,0,0},{-257,8,32,0,1,0},{75,7,32,0,0,0},{0,6,0,1,0,0}
    };
    static const jb2_hline B4[] = {
        {1,1,0,0,0,0},{2,2,0,0,0,0},{3,3,0,0,0,0},{4,4,3,0,0,0},
        {12,5,6,0,0,0},{76,5,32,0,0,0}
    };
    static const jb2_hline B5[] = {
        {-255,7,8,0,0,0},{1,1,0,0,0,0},{2,2,0,0,0,0},{3,3,0,0,0,0},
        {4,4,3,0,0,0},{12,5,6,0,0,0},{-256,7,32,0,1,0},{76,6,32,0,0,0}
    };
    static const jb2_hline B6[] = {
        {-2048,5,10,0,0,0},{-1024,4,9,0,0,0},{-512,4,8,0,0,0},{-256,4,7,0,0,0},
        {-128,5,6,0,0,0},{-64,5,5,0,0,0},{-32,4,5,0,0,0},{0,2,7,0,0,0},
        {128,3,7,0,0,0},{256,3,8,0,0,0},{512,4,9,0,0,0},{1024,4,10,0,0,0},
        {-2049,6,32,0,1,0},{2048,6,32,0,0,0}
    };
    static const jb2_hline B7[] = {
        {-1024,4,9,0,0,0},{-512,3,8,0,0,0},{-256,4,7,0,0,0},{-128,5,6,0,0,0},
        {-64,5,5,0,0,0},{-32,4,5,0,0,0},{0,4,5,0,0,0},{32,5,5,0,0,0},
        {64,5,6,0,0,0},{128,4,7,0,0,0},{256,3,8,0,0,0},{512,3,9,0,0,0},
        {1024,3,10,0,0,0},{-1025,5,32,0,1,0},{2048,5,32,0,0,0}
    };
    static const jb2_hline B8[] = {
        {-15,8,3,0,0,0},{-7,9,1,0,0,0},{-5,8,1,0,0,0},{-3,9,0,0,0,0},
        {-2,7,0,0,0,0},{-1,4,0,0,0,0},{0,2,1,0,0,0},{2,5,0,0,0,0},
        {3,6,0,0,0,0},{4,3,4,0,0,0},{20,6,1,0,0,0},{22,4,4,0,0,0},
        {38,4,5,0,0,0},{70,5,6,0,0,0},{134,5,7,0,0,0},{262,6,7,0,0,0},
        {390,7,8,0,0,0},{646,6,10,0,0,0},{-16,9,32,0,1,0},{1670,9,32,0,0,0},{0,2,0,1,0,0}
    };
    static const jb2_hline B9[] = {
        {-31,8,4,0,0,0},{-15,9,2,0,0,0},{-11,8,2,0,0,0},{-7,9,1,0,0,0},
        {-5,7,1,0,0,0},{-3,4,1,0,0,0},{-1,3,1,0,0,0},{1,3,1,0,0,0},
        {3,5,1,0,0,0},{5,6,1,0,0,0},{7,3,5,0,0,0},{39,6,2,0,0,0},
        {43,4,5,0,0,0},{75,4,6,0,0,0},{139,5,7,0,0,0},{267,5,8,0,0,0},
        {523,6,8,0,0,0},{779,7,9,0,0,0},{1291,6,11,0,0,0},{-32,9,32,0,1,0},
        {3339,9,32,0,0,0},{0,2,0,1,0,0}
    };
    static const jb2_hline B10[] = {
        {-21,7,4,0,0,0},{-5,8,0,0,0,0},{-4,7,0,0,0,0},{-3,5,0,0,0,0},
        {-2,2,2,0,0,0},{2,5,0,0,0,0},{3,6,0,0,0,0},{4,7,0,0,0,0},
        {5,8,0,0,0,0},{6,2,6,0,0,0},{70,5,5,0,0,0},{102,6,5,0,0,0},
        {134,6,6,0,0,0},{198,6,7,0,0,0},{326,6,8,0,0,0},{582,6,9,0,0,0},
        {1094,6,10,0,0,0},{2118,7,11,0,0,0},{-22,8,32,0,1,0},{4166,8,32,0,0,0},{0,2,0,1,0,0}
    };
    static const jb2_hline B11[] = {
        {1,1,0,0,0,0},{2,2,1,0,0,0},{4,4,0,0,0,0},{5,4,1,0,0,0},
        {7,5,1,0,0,0},{9,5,2,0,0,0},{13,6,2,0,0,0},{17,7,2,0,0,0},
        {21,7,3,0,0,0},{29,7,4,0,0,0},{45,7,5,0,0,0},{77,7,6,0,0,0},{141,7,32,0,0,0}
    };
    static const jb2_hline B12[] = {
        {1,1,0,0,0,0},{2,2,0,0,0,0},{3,3,1,0,0,0},{5,5,0,0,0,0},
        {6,5,1,0,0,0},{8,6,1,0,0,0},{10,7,0,0,0,0},{11,7,1,0,0,0},
        {13,7,2,0,0,0},{17,7,3,0,0,0},{25,7,4,0,0,0},{41,8,5,0,0,0},{73,8,32,0,0,0}
    };
    static const jb2_hline B13[] = {
        {1,1,0,0,0,0},{2,3,0,0,0,0},{3,4,0,0,0,0},{4,5,0,0,0,0},
        {5,4,1,0,0,0},{7,3,3,0,0,0},{15,6,1,0,0,0},{17,6,2,0,0,0},
        {21,6,3,0,0,0},{29,6,4,0,0,0},{45,6,5,0,0,0},{77,7,6,0,0,0},{141,7,32,0,0,0}
    };
    static const jb2_hline B14[] = {
        {-2,3,0,0,0,0},{-1,3,0,0,0,0},{0,1,0,0,0,0},{1,3,0,0,0,0},{2,3,0,0,0,0}
    };
    static const jb2_hline B15[] = {
        {-24,7,4,0,0,0},{-8,6,2,0,0,0},{-4,5,1,0,0,0},{-2,4,0,0,0,0},
        {-1,3,0,0,0,0},{0,1,0,0,0,0},{1,3,0,0,0,0},{2,4,0,0,0,0},
        {3,5,1,0,0,0},{5,6,2,0,0,0},{9,7,4,0,0,0},{-25,7,32,0,1,0},{25,7,32,0,0,0}
    };
    switch (id) {
        case 1: return jb2_htab_from_spec(B1, (int)(sizeof(B1)/sizeof(B1[0])));
        case 2: return jb2_htab_from_spec(B2, (int)(sizeof(B2)/sizeof(B2[0])));
        case 3: return jb2_htab_from_spec(B3, (int)(sizeof(B3)/sizeof(B3[0])));
        case 4: return jb2_htab_from_spec(B4, (int)(sizeof(B4)/sizeof(B4[0])));
        case 5: return jb2_htab_from_spec(B5, (int)(sizeof(B5)/sizeof(B5[0])));
        case 6: return jb2_htab_from_spec(B6, (int)(sizeof(B6)/sizeof(B6[0])));
        case 7: return jb2_htab_from_spec(B7, (int)(sizeof(B7)/sizeof(B7[0])));
        case 8: return jb2_htab_from_spec(B8, (int)(sizeof(B8)/sizeof(B8[0])));
        case 9: return jb2_htab_from_spec(B9, (int)(sizeof(B9)/sizeof(B9[0])));
        case 10: return jb2_htab_from_spec(B10, (int)(sizeof(B10)/sizeof(B10[0])));
        case 11: return jb2_htab_from_spec(B11, (int)(sizeof(B11)/sizeof(B11[0])));
        case 12: return jb2_htab_from_spec(B12, (int)(sizeof(B12)/sizeof(B12[0])));
        case 13: return jb2_htab_from_spec(B13, (int)(sizeof(B13)/sizeof(B13[0])));
        case 14: return jb2_htab_from_spec(B14, (int)(sizeof(B14)/sizeof(B14[0])));
        case 15: return jb2_htab_from_spec(B15, (int)(sizeof(B15)/sizeof(B15[0])));
        default: return NULL;
    }
}

static jb2_htab *jb2_parse_custom_htab(const uint8_t *data, size_t len) {
    if (len < 9) return NULL;
    uint8_t flags = data[0];
    int htoob = flags & 1;
    int htps = ((flags >> 1) & 7) + 1;
    int htrs = ((flags >> 4) & 7) + 1;
    int32_t htlow = jb2_s32(data + 1);
    int32_t hthigh = jb2_s32(data + 5);
    jb2_bits bs;
    jb2_bits_init(&bs, data + 9, len - 9);

    int cap = 32, n = 0;
    jb2_hline *lines = (jb2_hline *)calloc((size_t)cap, sizeof(jb2_hline));
    if (!lines) return NULL;

    int64_t cur = htlow;
    while (cur < hthigh && !jb2_bits_eof(&bs)) {
        if (n + 4 >= cap) {
            cap *= 2;
            jb2_hline *nl = (jb2_hline *)realloc(lines, (size_t)cap * sizeof(jb2_hline));
            if (!nl) { free(lines); return NULL; }
            lines = nl;
        }
        int pl = (int)jb2_bits_read(&bs, htps);
        int rl = (int)jb2_bits_read(&bs, htrs);
        lines[n].range_low = cur;
        lines[n].pref_len = pl;
        lines[n].range_len = rl;
        lines[n].is_oob = 0;
        lines[n].is_lower = 0;
        n++;
        cur += (1LL << rl);
    }
    if (n + 4 >= cap) {
        cap += 8;
        jb2_hline *nl = (jb2_hline *)realloc(lines, (size_t)cap * sizeof(jb2_hline));
        if (!nl) { free(lines); return NULL; }
        lines = nl;
    }
    lines[n].range_low = (int64_t)htlow - 1;
    lines[n].pref_len = (int)jb2_bits_read(&bs, htps);
    lines[n].range_len = 32;
    lines[n].is_oob = 0;
    lines[n].is_lower = 1;
    n++;
    lines[n].range_low = (int64_t)hthigh;
    lines[n].pref_len = (int)jb2_bits_read(&bs, htps);
    lines[n].range_len = 32;
    lines[n].is_oob = 0;
    lines[n].is_lower = 0;
    n++;
    if (htoob) {
        lines[n].range_low = 0;
        lines[n].pref_len = (int)jb2_bits_read(&bs, htps);
        lines[n].range_len = 0;
        lines[n].is_oob = 1;
        lines[n].is_lower = 0;
        n++;
    }
    jb2_htab *t = (jb2_htab *)calloc(1, sizeof(jb2_htab));
    if (!t) { free(lines); return NULL; }
    t->lines = lines;
    t->n_lines = n;
    t->has_oob = htoob;
    jb2_htab_assign_codes(t);
    return t;
}

/* ===================== MMR (ITU-T T.6 / GROUP 4) ===================== */
typedef struct { uint16_t code; uint8_t len; uint16_t run; } jb2_t6_ent;

static const jb2_t6_ent JB2_T6_WHITE[] = {
    {0x35,8,0},{0x07,6,1},{0x07,4,2},{0x08,4,3},{0x0B,4,4},{0x0C,4,5},{0x0E,4,6},{0x0F,4,7},
    {0x13,5,8},{0x14,5,9},{0x07,5,10},{0x08,5,11},{0x08,6,12},{0x03,6,13},{0x34,6,14},{0x35,6,15},
    {0x2A,6,16},{0x2B,6,17},{0x27,7,18},{0x0C,7,19},{0x08,7,20},{0x17,7,21},{0x03,7,22},{0x04,7,23},
    {0x28,7,24},{0x2B,7,25},{0x13,7,26},{0x24,7,27},{0x18,7,28},{0x02,8,29},{0x03,8,30},{0x1A,8,31},
    {0x1B,8,32},{0x12,8,33},{0x13,8,34},{0x14,8,35},{0x15,8,36},{0x16,8,37},{0x17,8,38},{0x28,8,39},
    {0x29,8,40},{0x2A,8,41},{0x2B,8,42},{0x2C,8,43},{0x2D,8,44},{0x04,8,45},{0x05,8,46},{0x0A,8,47},
    {0x0B,8,48},{0x52,8,49},{0x53,8,50},{0x54,8,51},{0x55,8,52},{0x24,8,53},{0x25,8,54},{0x58,8,55},
    {0x59,8,56},{0x5A,8,57},{0x5B,8,58},{0x4A,8,59},{0x4B,8,60},{0x32,8,61},{0x33,8,62},{0x34,8,63},
    {0x1B,5,64},{0x12,5,128},{0x17,6,192},{0x37,7,256},{0x36,8,320},{0x37,8,384},{0x64,8,448},{0x65,8,512},
    {0x68,8,576},{0x67,8,640},{0xCC,9,704},{0xCD,9,768},{0xD2,9,832},{0xD3,9,896},{0xD4,9,960},{0xD5,9,1024},
    {0xD6,9,1088},{0xD7,9,1152},{0xD8,9,1216},{0xD9,9,1280},{0xDA,9,1344},{0xDB,9,1408},{0x98,9,1472},{0x99,9,1536},
    {0x9A,9,1600},{0x18,6,1664},{0x9B,9,1728},
    {0x08,11,1792},{0x0C,11,1856},{0x0D,11,1920},{0x12,12,1984},{0x13,12,2048},{0x14,12,2112},{0x15,12,2176},
    {0x16,12,2240},{0x17,12,2304},{0x1C,12,2368},{0x1D,12,2432},{0x1E,12,2496},{0x1F,12,2560}
};

static const jb2_t6_ent JB2_T6_BLACK[] = {
    {0x37,10,0},{0x02,3,1},{0x03,2,2},{0x02,2,3},{0x03,3,4},{0x03,4,5},{0x02,4,6},{0x03,5,7},
    {0x05,6,8},{0x04,6,9},{0x04,7,10},{0x05,7,11},{0x07,7,12},{0x04,8,13},{0x07,8,14},{0x18,9,15},
    {0x17,10,16},{0x18,10,17},{0x08,10,18},{0x67,11,19},{0x68,11,20},{0x6C,11,21},{0x37,11,22},{0x28,11,23},
    {0x17,11,24},{0x18,11,25},{0xCA,12,26},{0xCB,12,27},{0xCC,12,28},{0xCD,12,29},{0x68,12,30},{0x69,12,31},
    {0x6A,12,32},{0x6B,12,33},{0xD2,12,34},{0xD3,12,35},{0xD4,12,36},{0xD5,12,37},{0xD6,12,38},{0xD7,12,39},
    {0x6C,12,40},{0x6D,12,41},{0xDA,12,42},{0xDB,12,43},{0x54,12,44},{0x55,12,45},{0x56,12,46},{0x57,12,47},
    {0x64,12,48},{0x65,12,49},{0x52,12,50},{0x53,12,51},{0x24,12,52},{0x37,12,53},{0x38,12,54},{0x27,12,55},
    {0x28,12,56},{0x58,12,57},{0x59,12,58},{0x2B,12,59},{0x2C,12,60},{0x5A,12,61},{0x66,12,62},{0x67,12,63},
    {0x0F,10,64},{0xC8,12,128},{0xC9,12,192},{0x5B,12,256},{0x33,12,320},{0x34,12,384},{0x35,12,448},{0x6C,13,512},
    {0x6D,13,576},{0x4A,13,640},{0x4B,13,704},{0x4C,13,768},{0x4D,13,832},{0x72,13,896},{0x73,13,960},{0x74,13,1024},
    {0x75,13,1088},{0x76,13,1152},{0x77,13,1216},{0x52,13,1280},{0x53,13,1344},{0x54,13,1408},{0x55,13,1472},{0x5A,13,1536},
    {0x5B,13,1600},{0x64,13,1664},{0x65,13,1728},
    {0x08,11,1792},{0x0C,11,1856},{0x0D,11,1920},{0x12,12,1984},{0x13,12,2048},{0x14,12,2112},{0x15,12,2176},
    {0x16,12,2240},{0x17,12,2304},{0x1C,12,2368},{0x1D,12,2432},{0x1E,12,2496},{0x1F,12,2560}
};

static int jb2_t6_read_run(jb2_bits *bs, int color) {
    const jb2_t6_ent *tab = color ? JB2_T6_BLACK : JB2_T6_WHITE;
    int ntab = color ? (int)(sizeof(JB2_T6_BLACK)/sizeof(JB2_T6_BLACK[0]))
                     : (int)(sizeof(JB2_T6_WHITE)/sizeof(JB2_T6_WHITE[0]));
    int total = 0;
    for (int iter = 0; iter < 64; iter++) {
        uint32_t code = 0;
        int found = -1;
        for (int len = 1; len <= 13; len++) {
            if (jb2_bits_eof(bs)) return total;
            code = (code << 1) | (uint32_t)jb2_bits_read1(bs);
            for (int i = 0; i < ntab; i++) {
                if (tab[i].len == len && tab[i].code == code) {
                    found = tab[i].run;
                    break;
                }
            }
            if (found >= 0) break;
        }
        if (found < 0) return -1;
        total += found;
        if (found < 64) return total;
    }
    return total;
}

static size_t jb2_decode_mmr(const uint8_t *data, size_t len, jb2_bm *bm) {
    jb2_bits bs;
    jb2_bits_init(&bs, data, len);
    int w = bm->w, h = bm->h;
    int *ref = (int *)malloc((size_t)(w + 8) * sizeof(int));
    int *cur = (int *)malloc((size_t)(w + 8) * sizeof(int));
    if (!ref || !cur) { free(ref); free(cur); return 0; }
    int nref = 0;
    ref[0] = w; ref[1] = w;

    for (int y = 0; y < h; y++) {
        uint8_t *row = bm->px + (size_t)y * (size_t)w;
        memset(row, 0, (size_t)w);
        int a0 = -1, color = 0;
        int ncur = 0;
        int ridx = 0;
        while (a0 < w) {
            int b1 = w, b2 = w;
            while (ridx < nref && ref[ridx] <= a0) ridx++;
            int k = ridx;
            if (k < nref && (((k & 1) == 0 ? 1 : 0) == color)) k++;
            if (k < nref) {
                b1 = ref[k];
                if (k + 1 < nref) b2 = ref[k + 1];
            }

            if (jb2_bits_eof(&bs)) break;
            int b = jb2_bits_read1(&bs);
            if (b == 1) {
                int a1 = b1;
                if (a1 > w) a1 = w;
                if (a1 < 0) a1 = 0;
                if (color == 1) {
                    int st = a0 < 0 ? 0 : a0;
                    if (a1 > st) memset(row + st, 1, (size_t)(a1 - st));
                }
                if (a1 < w) cur[ncur++] = a1;
                a0 = a1; color ^= 1;
            } else {
                int b2_bit = jb2_bits_read1(&bs);
                if (b2_bit == 1) {
                    int s = jb2_bits_read1(&bs) ? 1 : -1;
                    int a1 = b1 + s;
                    if (a1 > w) a1 = w;
                    if (a1 < 0) a1 = 0;
                    if (color == 1) {
                        int st = a0 < 0 ? 0 : a0;
                        if (a1 > st) memset(row + st, 1, (size_t)(a1 - st));
                    }
                    if (a1 < w) cur[ncur++] = a1;
                    a0 = a1; color ^= 1;
                } else {
                    int b3_bit = jb2_bits_read1(&bs);
                    if (b3_bit == 1) {
                        int st = (a0 < 0) ? 0 : a0;
                        int r1 = jb2_t6_read_run(&bs, color);
                        int r2 = jb2_t6_read_run(&bs, color ^ 1);
                        if (r1 < 0 || r2 < 0) break;
                        int a1 = st + r1; if (a1 > w) a1 = w;
                        int a2 = a1 + r2; if (a2 > w) a2 = w;
                        if (color == 1 && a1 > st) memset(row + st, 1, (size_t)(a1 - st));
                        if (color == 0 && a2 > a1) memset(row + a1, 1, (size_t)(a2 - a1));
                        if (a1 < w) cur[ncur++] = a1;
                        if (a2 < w) cur[ncur++] = a2;
                        a0 = a2;
                    } else {
                        int b4_bit = jb2_bits_read1(&bs);
                        if (b4_bit == 1) {
                            int st = (a0 < 0) ? 0 : a0;
                            int end = b2 > w ? w : b2;
                            if (color == 1 && end > st) memset(row + st, 1, (size_t)(end - st));
                            a0 = end;
                        } else {
                            int b5_bit = jb2_bits_read1(&bs);
                            if (b5_bit == 1) {
                                int s = jb2_bits_read1(&bs) ? 2 : -2;
                                int a1 = b1 + s;
                                if (a1 > w) a1 = w;
                                if (a1 < 0) a1 = 0;
                                if (color == 1) {
                                    int st = a0 < 0 ? 0 : a0;
                                    if (a1 > st) memset(row + st, 1, (size_t)(a1 - st));
                                }
                                if (a1 < w) cur[ncur++] = a1;
                                a0 = a1; color ^= 1;
                            } else {
                                int b6_bit = jb2_bits_read1(&bs);
                                if (b6_bit == 1) {
                                    int s = jb2_bits_read1(&bs) ? 3 : -3;
                                    int a1 = b1 + s;
                                    if (a1 > w) a1 = w;
                                    if (a1 < 0) a1 = 0;
                                    if (color == 1) {
                                        int st = a0 < 0 ? 0 : a0;
                                        if (a1 > st) memset(row + st, 1, (size_t)(a1 - st));
                                    }
                                    if (a1 < w) cur[ncur++] = a1;
                                    a0 = a1; color ^= 1;
                                } else {
                                    goto mmr_done;
                                }
                            }
                        }
                    }
                }
            }
            if (ridx > 0) ridx--;
        }
        int *tmp = ref; ref = cur; cur = tmp;
        nref = ncur;
    }
mmr_done:
    if (bs.bitpos + 24 <= bs.len * 8) {
        size_t save = bs.bitpos;
        uint32_t e = jb2_bits_read(&bs, 24);
        if (e != 0x001001u) bs.bitpos = save;
    }
    jb2_bits_align(&bs);
    free(ref); free(cur);
    return jb2_bits_bytepos(&bs);
}

/* ===================== GENERIC REGION (6.2) ===================== */
static void jb2_decode_generic_mq(jb2_mq *mq, uint8_t *ctx, int tmpl, int tpgdon,
                                  const int8_t at[8], const jb2_bm *skip, jb2_bm *bm) {
    int w = bm->w, h = bm->h;
    int ltp = 0;
    const uint16_t ltp_cx[4] = {0x9B25u, 0x0795u, 0x00E5u, 0x0195u};

    for (int y = 0; y < h; y++) {
        if (tpgdon) {
            int sltp = jb2_mq_dec(mq, &ctx[ltp_cx[tmpl & 3]]);
            ltp ^= sltp;
        }
        if (ltp) {
            if (y > 0) memcpy(bm->px + (size_t)y * (size_t)w, bm->px + (size_t)(y - 1) * (size_t)w, (size_t)w);
            else memset(bm->px, 0, (size_t)w);
            continue;
        }
        for (int x = 0; x < w; x++) {
            if (skip && jb2_get(skip, x, y)) {
                bm->px[(size_t)y * (size_t)w + (size_t)x] = 0;
                continue;
            }
            uint32_t c = 0;
            if (tmpl == 0) {
                c |= (uint32_t)jb2_get(bm, x + at[6], y + at[7]) << 15;
                c |= (uint32_t)jb2_get(bm, x - 1, y - 2) << 14;
                c |= (uint32_t)jb2_get(bm, x,     y - 2) << 13;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 2) << 12;
                c |= (uint32_t)jb2_get(bm, x + at[4], y + at[5]) << 11;
                c |= (uint32_t)jb2_get(bm, x + at[2], y + at[3]) << 10;
                c |= (uint32_t)jb2_get(bm, x - 2, y - 1) << 9;
                c |= (uint32_t)jb2_get(bm, x - 1, y - 1) << 8;
                c |= (uint32_t)jb2_get(bm, x,     y - 1) << 7;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 1) << 6;
                c |= (uint32_t)jb2_get(bm, x + 2, y - 1) << 5;
                c |= (uint32_t)jb2_get(bm, x + at[0], y + at[1]) << 4;
                c |= (uint32_t)jb2_get(bm, x - 4, y) << 3;
                c |= (uint32_t)jb2_get(bm, x - 3, y) << 2;
                c |= (uint32_t)jb2_get(bm, x - 2, y) << 1;
                c |= (uint32_t)jb2_get(bm, x - 1, y);
            } else if (tmpl == 1) {
                c |= (uint32_t)jb2_get(bm, x - 1, y - 2) << 12;
                c |= (uint32_t)jb2_get(bm, x,     y - 2) << 11;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 2) << 10;
                c |= (uint32_t)jb2_get(bm, x + 2, y - 2) << 9;
                c |= (uint32_t)jb2_get(bm, x - 2, y - 1) << 8;
                c |= (uint32_t)jb2_get(bm, x - 1, y - 1) << 7;
                c |= (uint32_t)jb2_get(bm, x,     y - 1) << 6;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 1) << 5;
                c |= (uint32_t)jb2_get(bm, x + 2, y - 1) << 4;
                c |= (uint32_t)jb2_get(bm, x + at[0], y + at[1]) << 3;
                c |= (uint32_t)jb2_get(bm, x - 3, y) << 2;
                c |= (uint32_t)jb2_get(bm, x - 2, y) << 1;
                c |= (uint32_t)jb2_get(bm, x - 1, y);
            } else if (tmpl == 2) {
                c |= (uint32_t)jb2_get(bm, x - 1, y - 2) << 9;
                c |= (uint32_t)jb2_get(bm, x,     y - 2) << 8;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 2) << 7;
                c |= (uint32_t)jb2_get(bm, x - 2, y - 1) << 6;
                c |= (uint32_t)jb2_get(bm, x - 1, y - 1) << 5;
                c |= (uint32_t)jb2_get(bm, x,     y - 1) << 4;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 1) << 3;
                c |= (uint32_t)jb2_get(bm, x + at[0], y + at[1]) << 2;
                c |= (uint32_t)jb2_get(bm, x - 2, y) << 1;
                c |= (uint32_t)jb2_get(bm, x - 1, y);
            } else {
                c |= (uint32_t)jb2_get(bm, x - 3, y - 1) << 9;
                c |= (uint32_t)jb2_get(bm, x - 2, y - 1) << 8;
                c |= (uint32_t)jb2_get(bm, x - 1, y - 1) << 7;
                c |= (uint32_t)jb2_get(bm, x,     y - 1) << 6;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 1) << 5;
                c |= (uint32_t)jb2_get(bm, x + at[0], y + at[1]) << 4;
                c |= (uint32_t)jb2_get(bm, x - 4, y) << 3;
                c |= (uint32_t)jb2_get(bm, x - 3, y) << 2;
                c |= (uint32_t)jb2_get(bm, x - 2, y) << 1;
                c |= (uint32_t)jb2_get(bm, x - 1, y);
            }
            bm->px[(size_t)y * (size_t)w + (size_t)x] = (uint8_t)jb2_mq_dec(mq, &ctx[c]);
        }
    }
}

/* ===================== GENERIC REFINEMENT REGION (6.3) ===================== */
static void jb2_decode_refine_mq(jb2_mq *mq, uint8_t *ctx, int tmpl, int tpgron,
                                 const int8_t at[4], const jb2_bm *ref, int rdx, int rdy, jb2_bm *bm) {
    int w = bm->w, h = bm->h;
    int ltp = 0;
    const uint16_t ltp_cx = tmpl ? 0x0008u : 0x0010u;

    for (int y = 0; y < h; y++) {
        if (tpgron) {
            int sltp = jb2_mq_dec(mq, &ctx[ltp_cx]);
            ltp ^= sltp;
        }
        for (int x = 0; x < w; x++) {
            int rx = x - rdx, ry = y - rdy;
            if (ltp) {
                uint8_t p0 = jb2_get(ref, rx, ry);
                int same = 1;
                for (int dy = -1; dy <= 1 && same; dy++) {
                    for (int dx = -1; dx <= 1; dx++) {
                        if (jb2_get(ref, rx + dx, ry + dy) != p0) { same = 0; break; }
                    }
                }
                if (same) {
                    bm->px[(size_t)y * (size_t)w + (size_t)x] = p0;
                    continue;
                }
            }
            uint32_t c = 0;
            if (tmpl == 0) {
                c |= (uint32_t)jb2_get(bm, x + at[0], y + at[1]) << 12;
                c |= (uint32_t)jb2_get(bm, x,     y - 1) << 11;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 1) << 10;
                c |= (uint32_t)jb2_get(bm, x - 1, y) << 9;
                c |= (uint32_t)jb2_get(ref, rx + at[2], ry + at[3]) << 8;
                c |= (uint32_t)jb2_get(ref, rx,     ry - 1) << 7;
                c |= (uint32_t)jb2_get(ref, rx + 1, ry - 1) << 6;
                c |= (uint32_t)jb2_get(ref, rx - 1, ry) << 5;
                c |= (uint32_t)jb2_get(ref, rx,     ry) << 4;
                c |= (uint32_t)jb2_get(ref, rx + 1, ry) << 3;
                c |= (uint32_t)jb2_get(ref, rx - 1, ry + 1) << 2;
                c |= (uint32_t)jb2_get(ref, rx,     ry + 1) << 1;
                c |= (uint32_t)jb2_get(ref, rx + 1, ry + 1);
            } else {
                c |= (uint32_t)jb2_get(bm, x - 1, y - 1) << 9;
                c |= (uint32_t)jb2_get(bm, x,     y - 1) << 8;
                c |= (uint32_t)jb2_get(bm, x + 1, y - 1) << 7;
                c |= (uint32_t)jb2_get(bm, x - 1, y) << 6;
                c |= (uint32_t)jb2_get(ref, rx,     ry - 1) << 5;
                c |= (uint32_t)jb2_get(ref, rx - 1, ry) << 4;
                c |= (uint32_t)jb2_get(ref, rx,     ry) << 3;
                c |= (uint32_t)jb2_get(ref, rx + 1, ry) << 2;
                c |= (uint32_t)jb2_get(ref, rx,     ry + 1) << 1;
                c |= (uint32_t)jb2_get(ref, rx + 1, ry + 1);
            }
            bm->px[(size_t)y * (size_t)w + (size_t)x] = (uint8_t)jb2_mq_dec(mq, &ctx[c]);
        }
    }
}

/* ===================== SEGMENT STORE ===================== */
typedef enum {
    JB2_RES_NONE = 0,
    JB2_RES_BITMAP,
    JB2_RES_SYMDICT,
    JB2_RES_PATDICT,
    JB2_RES_HTAB
} jb2_res_kind;

typedef struct {
    uint32_t num;
    uint8_t type;
    uint32_t page;
    uint32_t *refs;
    uint32_t n_refs;
    size_t data_len;
    const uint8_t *data;
    jb2_res_kind kind;
    jb2_bm *bm;
    jb2_bm **syms;
    int n_syms;
    uint8_t *saved_gb_ctx;
    uint8_t *saved_gr_ctx;
    jb2_htab *htab;
} jb2_seg;

typedef struct {
    jb2_seg *segs;
    int n_segs, cap_segs;
    jb2_bm *page;
    int page_w, page_h;
    int page_unknown_h;
    uint8_t page_def_px;
    int page_def_op;
    int stripe_size;
    int cur_y;
} jb2_doc;

static jb2_seg *jb2_find_seg(jb2_doc *d, uint32_t num) {
    for (int i = d->n_segs - 1; i >= 0; i--) {
        if (d->segs[i].num == num) return &d->segs[i];
    }
    return NULL;
}

static void jb2_doc_free(jb2_doc *d) {
    for (int i = 0; i < d->n_segs; i++) {
        free(d->segs[i].refs);
        jb2_bm_free(d->segs[i].bm);
        if (d->segs[i].syms) {
            for (int j = 0; j < d->segs[i].n_syms; j++) jb2_bm_free(d->segs[i].syms[j]);
            free(d->segs[i].syms);
        }
        free(d->segs[i].saved_gb_ctx);
        free(d->segs[i].saved_gr_ctx);
        jb2_htab_free(d->segs[i].htab);
    }
    free(d->segs);
    jb2_bm_free(d->page);
}

static void jb2_page_compose(jb2_doc *d, const jb2_bm *bm, int rx, int ry, int op, int is_ext_comb) {
    (void)is_ext_comb;
    if (!d->page) {
        int pw = d->page_w > 0 ? d->page_w : (rx + bm->w);
        int ph = d->page_h > 0 ? d->page_h : (ry + bm->h);
        d->page = jb2_bm_new(pw, ph, d->page_def_px);
        if (!d->page) return;
    }
    if (d->page_unknown_h && ry + bm->h > d->page->h) {
        if (!jb2_bm_resize_h(d->page, ry + bm->h, d->page_def_px)) return;
    }
    jb2_compose(d->page, bm, rx, ry, op);
}

/* ===================== TEXT REGION (6.4) ===================== */
typedef struct {
    int sbhuff, sbrefine, log_sbstrips, sbstrips, refcorner, transposed;
    int comb_op, def_px, dsoffset, sbrtemplate;
    int8_t sbrat[4];
    const jb2_htab *h_fs, *h_ds, *h_dt, *h_rdw, *h_rdh, *h_rdx, *h_rdy, *h_rsize;
    const jb2_htab *h_sym;
    uint32_t num_instances;
} jb2_text_params;

typedef struct {
    uint8_t iadt[512], iafs[512], iads[512], iait[512];
    uint8_t iari[512], iardw[512], iardh[512], iardx[512], iardy[512];
    uint8_t *iaid_cx;
    int sym_code_len;
} jb2_text_ctx;

static jb2_bm *jb2_decode_text_region(const jb2_text_params *p, int w, int h,
                                      jb2_bm *const *syms, int n_syms,
                                      jb2_mq *mq_in, jb2_bits *bs_in,
                                      uint8_t *gr_ctx_in, jb2_text_ctx *tctx_in) {
    if (n_syms <= 0 || w <= 0 || h <= 0) return jb2_bm_new(w > 0 ? w : 1, h > 0 ? h : 1, (uint8_t)p->def_px);
    jb2_bm *bm = jb2_bm_new(w, h, (uint8_t)p->def_px);
    if (!bm) return NULL;

    jb2_text_ctx local_ctx;
    jb2_text_ctx *tc = tctx_in;
    int sym_code_len = 0;
    if (!tc) {
        memset(&local_ctx, 0, sizeof(local_ctx));
        while ((1 << sym_code_len) < n_syms) sym_code_len++;
        local_ctx.sym_code_len = sym_code_len;
        if (!p->sbhuff) {
            local_ctx.iaid_cx = (uint8_t *)calloc((size_t)(1u << (sym_code_len > 0 ? sym_code_len : 1)), 1);
            if (!local_ctx.iaid_cx) { jb2_bm_free(bm); return NULL; }
        }
        tc = &local_ctx;
    } else {
        sym_code_len = tc->sym_code_len;
    }
    uint8_t *gr_ctx = gr_ctx_in ? gr_ctx_in : (uint8_t *)calloc(8192, 1);

    int oob = 0;
    int64_t stript = p->sbhuff ? jb2_huff_dec(bs_in, p->h_dt, &oob) : jb2_mq_int(mq_in, tc->iadt, &oob);
    stript = -stript * p->sbstrips;
    int64_t firsts = 0;
    uint32_t ninst = 0;

    while (ninst < p->num_instances) {
        oob = 0;
        int64_t dt = p->sbhuff ? jb2_huff_dec(bs_in, p->h_dt, &oob) : jb2_mq_int(mq_in, tc->iadt, &oob);
        if (oob) break;
        stript += dt * p->sbstrips;
        int first_in_strip = 1;
        int64_t curs = 0;
        while (1) {
            if (first_in_strip) {
                if (ninst >= p->num_instances) break;
                int64_t dfs = p->sbhuff ? jb2_huff_dec(bs_in, p->h_fs, &oob) : jb2_mq_int(mq_in, tc->iafs, &oob);
                if (oob) break;
                firsts += dfs;
                curs = firsts;
                first_in_strip = 0;
            } else {
                int64_t ids = p->sbhuff ? jb2_huff_dec(bs_in, p->h_ds, &oob) : jb2_mq_int(mq_in, tc->iads, &oob);
                if (oob) break;
                if (ninst >= p->num_instances) break;
                curs += ids + p->dsoffset;
            }
            int64_t curt = stript;
            if (p->sbstrips > 1) {
                int64_t it = p->sbhuff ? (int64_t)jb2_bits_read(bs_in, p->log_sbstrips)
                                       : jb2_mq_int(mq_in, tc->iait, &oob);
                curt += it;
            }
            uint32_t sym_id = 0;
            if (p->sbhuff) {
                int soob = 0;
                sym_id = (uint32_t)jb2_huff_dec(bs_in, p->h_sym, &soob);
                if (soob) break;
            } else {
                sym_id = sym_code_len > 0 ? jb2_mq_iaid(mq_in, tc->iaid_cx, sym_code_len) : 0;
            }
            if ((int)sym_id >= n_syms || !syms[sym_id]) { ninst++; continue; }

            const jb2_bm *ib = syms[sym_id];
            jb2_bm *refined = NULL;
            int ri = 0;
            if (p->sbrefine) {
                ri = p->sbhuff ? jb2_bits_read1(bs_in) : (int)jb2_mq_int(mq_in, tc->iari, &oob);
            }
            if (ri) {
                int64_t rdw = p->sbhuff ? jb2_huff_dec(bs_in, p->h_rdw, &oob) : jb2_mq_int(mq_in, tc->iardw, &oob);
                int64_t rdh = p->sbhuff ? jb2_huff_dec(bs_in, p->h_rdh, &oob) : jb2_mq_int(mq_in, tc->iardh, &oob);
                int64_t rdx = p->sbhuff ? jb2_huff_dec(bs_in, p->h_rdx, &oob) : jb2_mq_int(mq_in, tc->iardx, &oob);
                int64_t rdy = p->sbhuff ? jb2_huff_dec(bs_in, p->h_rdy, &oob) : jb2_mq_int(mq_in, tc->iardy, &oob);
                int rw = ib->w + (int)rdw;
                int rh = ib->h + (int)rdh;
                int dx = (int)((rdw >= 0 ? rdw / 2 : (rdw - 1) / 2) + rdx);
                int dy = (int)((rdh >= 0 ? rdh / 2 : (rdh - 1) / 2) + rdy);
                if (p->sbhuff) {
                    int64_t rsize = jb2_huff_dec(bs_in, p->h_rsize, &oob);
                    jb2_bits_align(bs_in);
                    size_t bpos = jb2_bits_bytepos(bs_in);
                    if (rsize >= 0 && bpos + (size_t)rsize <= bs_in->len && rw > 0 && rh > 0) {
                        refined = jb2_bm_new(rw, rh, 0);
                        if (refined) {
                            jb2_mq rmq;
                            jb2_mq_init(&rmq, bs_in->buf + bpos, (size_t)rsize);
                            jb2_decode_refine_mq(&rmq, gr_ctx, p->sbrtemplate, 0, p->sbrat, ib, dx, dy, refined);
                        }
                        bs_in->bitpos = (bpos + (size_t)rsize) * 8u;
                    }
                } else if (rw > 0 && rh > 0) {
                    refined = jb2_bm_new(rw, rh, 0);
                    if (refined) {
                        jb2_decode_refine_mq(mq_in, gr_ctx, p->sbrtemplate, 0, p->sbrat, ib, dx, dy, refined);
                    }
                }
                if (refined) ib = refined;
            }

            int wi = ib->w, hi = ib->h;
            int step_dim = p->transposed ? hi : wi;
            if ((!p->transposed && (p->refcorner == 2 || p->refcorner == 3)) ||
                (p->transposed && (p->refcorner == 0 || p->refcorner == 2))) {
                curs += step_dim - 1;
            }
            int64_t s_pos = curs;
            int px = 0, py = 0;
            if (!p->transposed) {
                switch (p->refcorner) {
                    case 0: px = (int)s_pos; py = (int)curt - (hi - 1); break;
                    case 1: px = (int)s_pos; py = (int)curt; break;
                    case 2: px = (int)s_pos - (wi - 1); py = (int)curt - (hi - 1); break;
                    case 3: px = (int)s_pos - (wi - 1); py = (int)curt; break;
                }
            } else {
                switch (p->refcorner) {
                    case 0: px = (int)curt; py = (int)s_pos - (hi - 1); break;
                    case 1: px = (int)curt; py = (int)s_pos; break;
                    case 2: px = (int)curt - (wi - 1); py = (int)s_pos - (hi - 1); break;
                    case 3: px = (int)curt - (wi - 1); py = (int)s_pos; break;
                }
            }
            jb2_compose(bm, ib, px, py, p->comb_op);
            if ((!p->transposed && (p->refcorner == 0 || p->refcorner == 1)) ||
                (p->transposed && (p->refcorner == 1 || p->refcorner == 3))) {
                curs += step_dim - 1;
            }
            jb2_bm_free(refined);
            ninst++;
        }
    }
    if (!tctx_in) free(local_ctx.iaid_cx);
    if (!gr_ctx_in) free(gr_ctx);
    return bm;
}

static jb2_htab *jb2_read_symid_htab(jb2_bits *bs, int n_syms) {
    jb2_hline run_spec[35];
    for (int i = 0; i < 35; i++) {
        run_spec[i].range_low = i;
        run_spec[i].pref_len = (int)jb2_bits_read(bs, 4);
        run_spec[i].range_len = 0;
        run_spec[i].is_oob = 0;
        run_spec[i].is_lower = 0;
    }
    jb2_htab *run_tab = jb2_htab_from_spec(run_spec, 35);
    if (!run_tab) return NULL;

    jb2_hline *sym_lines = (jb2_hline *)calloc((size_t)(n_syms > 0 ? n_syms : 1), sizeof(jb2_hline));
    if (!sym_lines) { jb2_htab_free(run_tab); return NULL; }
    int idx = 0;
    while (idx < n_syms && !jb2_bits_eof(bs)) {
        int oob = 0;
        int rc = (int)jb2_huff_dec(bs, run_tab, &oob);
        if (oob) break;
        if (rc < 32) {
            sym_lines[idx].range_low = idx;
            sym_lines[idx].pref_len = rc;
            idx++;
        } else if (rc == 32) {
            int rep = (int)jb2_bits_read(bs, 2) + 3;
            int prev = (idx > 0) ? sym_lines[idx - 1].pref_len : 0;
            for (int r = 0; r < rep && idx < n_syms; r++) {
                sym_lines[idx].range_low = idx;
                sym_lines[idx].pref_len = prev;
                idx++;
            }
        } else if (rc == 33) {
            int rep = (int)jb2_bits_read(bs, 3) + 3;
            for (int r = 0; r < rep && idx < n_syms; r++) {
                sym_lines[idx].range_low = idx;
                sym_lines[idx].pref_len = 0;
                idx++;
            }
        } else if (rc == 34) {
            int rep = (int)jb2_bits_read(bs, 7) + 11;
            for (int r = 0; r < rep && idx < n_syms; r++) {
                sym_lines[idx].range_low = idx;
                sym_lines[idx].pref_len = 0;
                idx++;
            }
        }
    }
    jb2_bits_align(bs);
    jb2_htab_free(run_tab);
    jb2_htab *t = (jb2_htab *)calloc(1, sizeof(jb2_htab));
    if (!t) { free(sym_lines); return NULL; }
    t->lines = sym_lines;
    t->n_lines = n_syms;
    jb2_htab_assign_codes(t);
    return t;
}

/* ===================== SEGMENT HANDLERS ===================== */
static void jb2_handle_page_info(jb2_doc *d, const uint8_t *p, size_t len) {
    if (len < 19) return;
    uint32_t pw = jb2_u32(p);
    uint32_t ph = jb2_u32(p + 4);
    uint8_t flags = p[16];
    uint16_t striping = jb2_u16(p + 17);
    d->page_w = (pw <= JB2_MAX_DIM) ? (int)pw : 0;
    if (ph == 0xFFFFFFFFu) {
        d->page_unknown_h = 1;
        d->page_h = (striping & 0x8000u) ? (int)(striping & 0x7FFFu) : 0;
        if (d->page_h == 0) d->page_h = 1;
    } else {
        d->page_unknown_h = 0;
        d->page_h = (ph <= JB2_MAX_DIM) ? (int)ph : 0;
    }
    d->page_def_px = (flags >> 2) & 1u;
    d->page_def_op = (flags >> 3) & 3u;
    d->stripe_size = (striping & 0x8000u) ? (int)(striping & 0x7FFFu) : 0;
    jb2_bm_free(d->page);
    d->page = NULL;
    if (d->page_w > 0 && d->page_h > 0) {
        d->page = jb2_bm_new(d->page_w, d->page_h, d->page_def_px);
    }
}

static void jb2_handle_generic(jb2_doc *d, jb2_seg *s) {
    const uint8_t *p = s->data;
    size_t len = s->data_len;
    if (len < 18) return;
    int rw = (int)jb2_u32(p);
    int rh = (int)jb2_u32(p + 4);
    int rx = (int)jb2_s32(p + 8);
    int ry = (int)jb2_s32(p + 12);
    uint8_t comb_fl = p[16];
    int comb_op = comb_fl & 7;
    uint8_t gfl = p[17];
    int mmr = gfl & 1;
    int tmpl = (gfl >> 1) & 3;
    int tpgdon = (gfl >> 3) & 1;
    size_t off = 18;
    int8_t at[8] = {3,-1,-3,-1,2,-2,-2,-2};
    if (!mmr) {
        if (tmpl == 0) {
            if (off + 8 > len) return;
            for (int i = 0; i < 8; i++) at[i] = (int8_t)p[off + i];
            off += 8;
        } else {
            if (off + 2 > len) return;
            at[0] = (int8_t)p[off]; at[1] = (int8_t)p[off + 1];
            off += 2;
        }
    }
    jb2_bm *bm = jb2_bm_new(rw, rh, 0);
    if (!bm) return;
    if (mmr) {
        jb2_decode_mmr(p + off, len - off, bm);
    } else {
        uint8_t *ctx = (uint8_t *)calloc(65536, 1);
        if (ctx) {
            jb2_mq mq;
            jb2_mq_init(&mq, p + off, len - off);
            jb2_decode_generic_mq(&mq, ctx, tmpl, tpgdon, at, NULL, bm);
            free(ctx);
        }
    }
    if (s->type == 36) {
        s->kind = JB2_RES_BITMAP;
        s->bm = bm;
    } else {
        jb2_page_compose(d, bm, rx, ry, comb_op, (comb_fl >> 3) & 1);
        jb2_bm_free(bm);
    }
}

static void jb2_handle_refine(jb2_doc *d, jb2_seg *s) {
    const uint8_t *p = s->data;
    size_t len = s->data_len;
    if (len < 18) return;
    int rw = (int)jb2_u32(p);
    int rh = (int)jb2_u32(p + 4);
    int rx = (int)jb2_s32(p + 8);
    int ry = (int)jb2_s32(p + 12);
    uint8_t comb_fl = p[16];
    int comb_op = comb_fl & 7;
    uint8_t rfl = p[17];
    int tmpl = rfl & 1;
    int tpgron = (rfl >> 1) & 1;
    size_t off = 18;
    int8_t at[4] = {-1,-1,-1,-1};
    if (tmpl == 0) {
        if (off + 4 > len) return;
        for (int i = 0; i < 4; i++) at[i] = (int8_t)p[off + i];
        off += 4;
    }
    const jb2_bm *ref = NULL;
    int rdx = 0, rdy = 0;
    for (uint32_t i = 0; i < s->n_refs; i++) {
        jb2_seg *rs = jb2_find_seg(d, s->refs[i]);
        if (rs && rs->kind == JB2_RES_BITMAP && rs->bm) { ref = rs->bm; break; }
    }
    if (!ref && d->page) {
        ref = d->page;
        rdx = -rx;
        rdy = -ry;
    }
    jb2_bm *bm = jb2_bm_new(rw, rh, 0);
    if (!bm) return;
    uint8_t *ctx = (uint8_t *)calloc(8192, 1);
    if (ctx) {
        jb2_mq mq;
        jb2_mq_init(&mq, p + off, len - off);
        jb2_decode_refine_mq(&mq, ctx, tmpl, tpgron, at, ref, rdx, rdy, bm);
        free(ctx);
    }
    if (s->type == 40) {
        s->kind = JB2_RES_BITMAP;
        s->bm = bm;
    } else {
        jb2_page_compose(d, bm, rx, ry, comb_op, (comb_fl >> 3) & 1);
        jb2_bm_free(bm);
    }
}

static void jb2_handle_pattern_dict(jb2_seg *s) {
    const uint8_t *p = s->data;
    size_t len = s->data_len;
    if (len < 7) return;
    uint8_t fl = p[0];
    int hdmmr = fl & 1;
    int tmpl = (fl >> 1) & 3;
    int hdpw = p[1], hdph = p[2];
    uint32_t graymax = jb2_u32(p + 3);
    if (hdpw <= 0 || hdph <= 0 || graymax >= 65536u) return;
    int npats = (int)graymax + 1;
    int cw = hdpw * npats;
    if (cw > JB2_MAX_DIM) return;
    jb2_bm *col = jb2_bm_new(cw, hdph, 0);
    if (!col) return;
    if (hdmmr) {
        jb2_decode_mmr(p + 7, len - 7, col);
    } else {
        int8_t at[8] = {(int8_t)(-hdpw), 0, -3, -1, 2, -2, -2, -2};
        uint8_t *ctx = (uint8_t *)calloc(65536, 1);
        if (ctx) {
            jb2_mq mq;
            jb2_mq_init(&mq, p + 7, len - 7);
            jb2_decode_generic_mq(&mq, ctx, tmpl, 0, at, NULL, col);
            free(ctx);
        }
    }
    jb2_bm **pats = (jb2_bm **)calloc((size_t)npats, sizeof(jb2_bm *));
    if (!pats) { jb2_bm_free(col); return; }
    for (int i = 0; i < npats; i++) {
        pats[i] = jb2_bm_new(hdpw, hdph, 0);
        if (!pats[i]) continue;
        for (int y = 0; y < hdph; y++) {
            memcpy(pats[i]->px + (size_t)y * (size_t)hdpw,
                   col->px + (size_t)y * (size_t)cw + (size_t)(i * hdpw), (size_t)hdpw);
        }
    }
    jb2_bm_free(col);
    s->kind = JB2_RES_PATDICT;
    s->syms = pats;
    s->n_syms = npats;
}

static void jb2_handle_halftone(jb2_doc *d, jb2_seg *s) {
    const uint8_t *p = s->data;
    size_t len = s->data_len;
    if (len < 38) return;
    int rw = (int)jb2_u32(p);
    int rh = (int)jb2_u32(p + 4);
    int rx = (int)jb2_s32(p + 8);
    int ry = (int)jb2_s32(p + 12);
    uint8_t comb_fl = p[16];
    int comb_op = comb_fl & 7;
    uint8_t hfl = p[17];
    int hmmr = hfl & 1;
    int htmpl = (hfl >> 1) & 3;
    int henable_skip = (hfl >> 3) & 1;
    int hcomb_op = (hfl >> 4) & 7;
    uint8_t hdefpx = (hfl >> 7) & 1;
    int hgw = (int)jb2_u32(p + 18);
    int hgh = (int)jb2_u32(p + 22);
    int32_t hgx = jb2_s32(p + 26);
    int32_t hgy = jb2_s32(p + 30);
    uint16_t hrx = jb2_u16(p + 34);
    uint16_t hry = jb2_u16(p + 36);

    jb2_seg *pdict = NULL;
    for (uint32_t i = 0; i < s->n_refs; i++) {
        jb2_seg *rs = jb2_find_seg(d, s->refs[i]);
        if (rs && rs->kind == JB2_RES_PATDICT && rs->n_syms > 0) { pdict = rs; break; }
    }
    if (!pdict || hgw <= 0 || hgh <= 0 || hgw > JB2_MAX_DIM || hgh > JB2_MAX_DIM) return;
    int npats = pdict->n_syms;
    int hpw = pdict->syms[0]->w, hph = pdict->syms[0]->h;

    int hbpp = 1;
    while ((1 << hbpp) < npats) hbpp++;
    if (hbpp > 16) hbpp = 16;

    jb2_bm *hskip = NULL;
    if (henable_skip && !hmmr) {
        hskip = jb2_bm_new(hgw, hgh, 0);
        if (hskip) {
            for (int mg = 0; mg < hgh; mg++) {
                for (int ng = 0; ng < hgw; ng++) {
                    int64_t x = ((int64_t)hgx + (int64_t)mg * hry + (int64_t)ng * hrx) >> 8;
                    int64_t y = ((int64_t)hgy + (int64_t)mg * hrx - (int64_t)ng * hry) >> 8;
                    if (x + hpw <= 0 || x >= rw || y + hph <= 0 || y >= rh) {
                        hskip->px[(size_t)mg * (size_t)hgw + (size_t)ng] = 1;
                    }
                }
            }
        }
    }

    uint32_t *gvals = (uint32_t *)calloc((size_t)hgw * (size_t)hgh, sizeof(uint32_t));
    jb2_bm *plane = jb2_bm_new(hgw, hgh, 0);
    if (!gvals || !plane) { free(gvals); jb2_bm_free(plane); jb2_bm_free(hskip); return; }

    if (hmmr) {
        size_t off = 38;
        uint8_t *prev = (uint8_t *)calloc((size_t)hgw * (size_t)hgh, 1);
        for (int j = hbpp - 1; j >= 0 && off < len; j--) {
            memset(plane->px, 0, (size_t)hgw * (size_t)hgh);
            size_t used = jb2_decode_mmr(p + off, len - off, plane);
            off += used;
            for (size_t k = 0; k < (size_t)hgw * (size_t)hgh; k++) {
                uint8_t g = plane->px[k] ^ prev[k];
                prev[k] = g;
                gvals[k] |= ((uint32_t)g << j);
            }
        }
        free(prev);
    } else {
        int8_t at[8] = {2,-1,-3,-1,2,-2,-2,-2};
        if (htmpl <= 1) at[0] = 3;
        uint8_t *ctx = (uint8_t *)calloc(65536, 1);
        uint8_t *prev = (uint8_t *)calloc((size_t)hgw * (size_t)hgh, 1);
        if (ctx && prev) {
            jb2_mq mq;
            jb2_mq_init(&mq, p + 38, len - 38);
            for (int j = hbpp - 1; j >= 0; j--) {
                memset(plane->px, 0, (size_t)hgw * (size_t)hgh);
                jb2_decode_generic_mq(&mq, ctx, htmpl, 0, at, hskip, plane);
                for (size_t k = 0; k < (size_t)hgw * (size_t)hgh; k++) {
                    uint8_t g = plane->px[k] ^ prev[k];
                    prev[k] = g;
                    gvals[k] |= ((uint32_t)g << j);
                }
            }
        }
        free(ctx); free(prev);
    }
    jb2_bm_free(plane);
    jb2_bm_free(hskip);

    jb2_bm *bm = jb2_bm_new(rw, rh, hdefpx);
    if (bm) {
        for (int mg = 0; mg < hgh; mg++) {
            for (int ng = 0; ng < hgw; ng++) {
                uint32_t idx = gvals[(size_t)mg * (size_t)hgw + (size_t)ng];
                if ((int)idx >= npats) idx = (uint32_t)(npats - 1);
                int64_t x = ((int64_t)hgx + (int64_t)mg * hry + (int64_t)ng * hrx) >> 8;
                int64_t y = ((int64_t)hgy + (int64_t)mg * hrx - (int64_t)ng * hry) >> 8;
                jb2_compose(bm, pdict->syms[idx], (int)x, (int)y, hcomb_op);
            }
        }
        if (s->type == 20) {
            s->kind = JB2_RES_BITMAP;
            s->bm = bm;
        } else {
            jb2_page_compose(d, bm, rx, ry, comb_op, (comb_fl >> 3) & 1);
            jb2_bm_free(bm);
        }
    }
    free(gvals);
}

static void jb2_handle_symdict(jb2_doc *d, jb2_seg *s) {
    const uint8_t *p = s->data;
    size_t len = s->data_len;
    if (len < 10) return;
    uint16_t fl = jb2_u16(p);
    int sdhuff = fl & 1;
    int sdrefagg = (fl >> 1) & 1;
    int sdhuffdh = (fl >> 2) & 3;
    int sdhuffdw = (fl >> 4) & 3;
    int sdhuffbmsize = (fl >> 6) & 1;
    int sdhuffagginst = (fl >> 7) & 1;
    int sdused_ctx = (fl >> 8) & 1;
    int sdret_ctx = (fl >> 9) & 1;
    int sdtmpl = (fl >> 10) & 3;
    int sdrtmpl = (fl >> 12) & 1;

    size_t off = 2;
    int8_t sdat[8] = {3,-1,-3,-1,2,-2,-2,-2};
    int8_t sdrat[4] = {-1,-1,-1,-1};
    if (!sdhuff) {
        if (sdtmpl == 0) {
            if (off + 8 > len) return;
            for (int i = 0; i < 8; i++) sdat[i] = (int8_t)p[off + i];
            off += 8;
        } else {
            if (off + 2 > len) return;
            sdat[0] = (int8_t)p[off]; sdat[1] = (int8_t)p[off + 1];
            off += 2;
        }
    }
    if (sdrefagg && sdrtmpl == 0) {
        if (off + 4 > len) return;
        for (int i = 0; i < 4; i++) sdrat[i] = (int8_t)p[off + i];
        off += 4;
    }
    if (off + 8 > len) return;
    uint32_t sdnumexsyms = jb2_u32(p + off);
    uint32_t sdnumnewsyms = jb2_u32(p + off + 4);
    off += 8;
    if (sdnumexsyms > JB2_MAX_SYMS || sdnumnewsyms > JB2_MAX_SYMS) return;

    int n_in = 0;
    jb2_seg *last_sd = NULL;
    const jb2_htab *custom_ht[8] = {0};
    int n_custom_ht = 0;
    for (uint32_t i = 0; i < s->n_refs; i++) {
        jb2_seg *rs = jb2_find_seg(d, s->refs[i]);
        if (!rs) continue;
        if (rs->kind == JB2_RES_SYMDICT) {
            n_in += rs->n_syms;
            last_sd = rs;
        } else if (rs->kind == JB2_RES_HTAB && rs->htab && n_custom_ht < 8) {
            custom_ht[n_custom_ht++] = rs->htab;
        }
    }
    if (n_in + (int)sdnumnewsyms > JB2_MAX_SYMS) return;

    int total_syms = n_in + (int)sdnumnewsyms;
    jb2_bm **all_syms = (jb2_bm **)calloc((size_t)(total_syms > 0 ? total_syms : 1), sizeof(jb2_bm *));
    if (!all_syms) return;
    int pos_in = 0;
    for (uint32_t i = 0; i < s->n_refs; i++) {
        jb2_seg *rs = jb2_find_seg(d, s->refs[i]);
        if (rs && rs->kind == JB2_RES_SYMDICT) {
            for (int j = 0; j < rs->n_syms; j++) all_syms[pos_in++] = rs->syms[j];
        }
    }

    uint8_t *gb_ctx = (uint8_t *)calloc(65536, 1);
    uint8_t *gr_ctx = (uint8_t *)calloc(8192, 1);
    if (!gb_ctx || !gr_ctx) { free(gb_ctx); free(gr_ctx); free(all_syms); return; }
    if (sdused_ctx && last_sd) {
        if (last_sd->saved_gb_ctx) memcpy(gb_ctx, last_sd->saved_gb_ctx, 65536);
        if (last_sd->saved_gr_ctx) memcpy(gr_ctx, last_sd->saved_gr_ctx, 8192);
    }

    jb2_htab *owned_ht[8] = {0};
    int n_owned = 0;
    const jb2_htab *h_dh = NULL, *h_dw = NULL, *h_bmsz = NULL, *h_agg = NULL;
    jb2_htab *h_b1 = jb2_std_htab(1);
    int cur_cht = 0;
    if (sdhuff) {
        if (sdhuffdh == 0) { owned_ht[n_owned++] = jb2_std_htab(4); h_dh = owned_ht[n_owned - 1]; }
        else if (sdhuffdh == 1) { owned_ht[n_owned++] = jb2_std_htab(5); h_dh = owned_ht[n_owned - 1]; }
        else if (sdhuffdh == 3 && cur_cht < n_custom_ht) { h_dh = custom_ht[cur_cht++]; }

        if (sdhuffdw == 0) { owned_ht[n_owned++] = jb2_std_htab(2); h_dw = owned_ht[n_owned - 1]; }
        else if (sdhuffdw == 1) { owned_ht[n_owned++] = jb2_std_htab(3); h_dw = owned_ht[n_owned - 1]; }
        else if (sdhuffdw == 3 && cur_cht < n_custom_ht) { h_dw = custom_ht[cur_cht++]; }

        if (sdhuffbmsize == 0) { h_bmsz = h_b1; }
        else if (cur_cht < n_custom_ht) { h_bmsz = custom_ht[cur_cht++]; }

        if (sdhuffagginst == 0) { h_agg = h_b1; }
        else if (cur_cht < n_custom_ht) { h_agg = custom_ht[cur_cht++]; }
    }

    jb2_mq mq;
    jb2_bits bs;
    if (sdhuff) jb2_bits_init(&bs, p + off, len - off);
    else jb2_mq_init(&mq, p + off, len - off);

    uint8_t iadh[512] = {0}, iadw[512] = {0}, iaex[512] = {0}, iaai[512] = {0};
    int sym_code_len = 0;
    while ((1 << sym_code_len) < total_syms) sym_code_len++;
    jb2_text_ctx agg_ctx;
    memset(&agg_ctx, 0, sizeof(agg_ctx));
    agg_ctx.sym_code_len = sym_code_len;
    agg_ctx.iaid_cx = (uint8_t *)calloc((size_t)(1u << (sym_code_len > 0 ? sym_code_len : 1)), 1);

    int *hc_widths = (int *)malloc((size_t)(sdnumnewsyms + 1) * sizeof(int));
    int n_new = 0;
    int64_t hcheight = 0;

    while (n_new < (int)sdnumnewsyms) {
        int oob = 0;
        int64_t dh = sdhuff ? jb2_huff_dec(&bs, h_dh, &oob) : jb2_mq_int(&mq, iadh, &oob);
        if (oob) break;
        hcheight += dh;
        if (hcheight < 0 || hcheight > JB2_MAX_DIM) break;
        int64_t symwidth = 0;
        int64_t totwidth = 0;
        int hc_first = n_new;
        while (1) {
            oob = 0;
            int64_t dw = sdhuff ? jb2_huff_dec(&bs, h_dw, &oob) : jb2_mq_int(&mq, iadw, &oob);
            if (oob) break;
            if (n_new >= (int)sdnumnewsyms) break;
            symwidth += dw;
            if (symwidth < 0 || symwidth > JB2_MAX_DIM) break;
            totwidth += symwidth;
            if (!sdhuff || sdrefagg) {
                jb2_bm *sym = NULL;
                if (!sdrefagg) {
                    sym = jb2_bm_new((int)symwidth, (int)hcheight, 0);
                    if (sym) jb2_decode_generic_mq(&mq, gb_ctx, sdtmpl, 0, sdat, NULL, sym);
                } else {
                    int aoob = 0;
                    int64_t refn = sdhuff ? jb2_huff_dec(&bs, h_agg, &aoob) : jb2_mq_int(&mq, iaai, &aoob);
                    int cur_n = n_in + n_new;
                    if (refn == 1) {
                        int huff_cl = sym_code_len > 0 ? sym_code_len : 1;
                        uint32_t rid = 0;
                        int64_t rdx = 0, rdy = 0;
                        if (sdhuff) {
                            rid = jb2_bits_read(&bs, huff_cl);
                            jb2_htab *h15 = jb2_std_htab(15);
                            rdx = jb2_huff_dec(&bs, h15, &aoob);
                            rdy = jb2_huff_dec(&bs, h15, &aoob);
                            jb2_htab_free(h15);
                            int64_t bmsz = jb2_huff_dec(&bs, h_b1, &aoob);
                            jb2_bits_align(&bs);
                            size_t bpos = jb2_bits_bytepos(&bs);
                            if (bmsz >= 0 && bpos + (size_t)bmsz <= bs.len) {
                                sym = jb2_bm_new((int)symwidth, (int)hcheight, 0);
                                if (sym && (int)rid < cur_n && all_syms[rid]) {
                                    jb2_mq rmq;
                                    jb2_mq_init(&rmq, bs.buf + bpos, (size_t)bmsz);
                                    jb2_decode_refine_mq(&rmq, gr_ctx, sdrtmpl, 0, sdrat, all_syms[rid], (int)rdx, (int)rdy, sym);
                                }
                                bs.bitpos = (bpos + (size_t)bmsz) * 8u;
                            }
                        } else {
                            rid = sym_code_len > 0 ? jb2_mq_iaid(&mq, agg_ctx.iaid_cx, sym_code_len) : 0;
                            rdx = jb2_mq_int(&mq, agg_ctx.iardx, &aoob);
                            rdy = jb2_mq_int(&mq, agg_ctx.iardy, &aoob);
                            sym = jb2_bm_new((int)symwidth, (int)hcheight, 0);
                            if (sym && (int)rid < cur_n && all_syms[rid]) {
                                jb2_decode_refine_mq(&mq, gr_ctx, sdrtmpl, 0, sdrat, all_syms[rid], (int)rdx, (int)rdy, sym);
                            }
                        }
                    } else if (refn > 1) {
                        jb2_text_params tp;
                        memset(&tp, 0, sizeof(tp));
                        tp.sbhuff = sdhuff;
                        tp.sbrefine = 1;
                        tp.sbstrips = 1;
                        tp.refcorner = 1;
                        tp.comb_op = 0;
                        tp.sbrtemplate = sdrtmpl;
                        memcpy(tp.sbrat, sdrat, 4);
                        tp.num_instances = (uint32_t)refn;
                        jb2_htab *h_fs = NULL, *h_ds = NULL, *h_dt = NULL, *h_r15 = NULL, *h_sym = NULL;
                        if (sdhuff) {
                            h_fs = jb2_std_htab(6);
                            h_ds = jb2_std_htab(8);
                            h_dt = jb2_std_htab(11);
                            h_r15 = jb2_std_htab(15);
                            int cl = sym_code_len > 0 ? sym_code_len : 1;
                            jb2_hline *sl = (jb2_hline *)calloc((size_t)(total_syms > 0 ? total_syms : 1), sizeof(jb2_hline));
                            for (int k = 0; k < total_syms; k++) { sl[k].range_low = k; sl[k].pref_len = cl; }
                            h_sym = (jb2_htab *)calloc(1, sizeof(jb2_htab));
                            h_sym->lines = sl; h_sym->n_lines = total_syms;
                            jb2_htab_assign_codes(h_sym);
                            tp.h_fs = h_fs; tp.h_ds = h_ds; tp.h_dt = h_dt;
                            tp.h_rdw = h_r15; tp.h_rdh = h_r15; tp.h_rdx = h_r15; tp.h_rdy = h_r15;
                            tp.h_rsize = h_b1; tp.h_sym = h_sym;
                        }
                        sym = jb2_decode_text_region(&tp, (int)symwidth, (int)hcheight, all_syms, cur_n,
                                                     sdhuff ? NULL : &mq, sdhuff ? &bs : NULL, gr_ctx, &agg_ctx);
                        jb2_htab_free(h_fs); jb2_htab_free(h_ds); jb2_htab_free(h_dt);
                        jb2_htab_free(h_r15); jb2_htab_free(h_sym);
                    }
                }
                all_syms[n_in + n_new] = sym;
                n_new++;
            } else {
                hc_widths[n_new - hc_first] = (int)symwidth;
                n_new++;
            }
        }
        if (sdhuff && !sdrefagg && n_new > hc_first) {
            int boob = 0;
            int64_t bmsize = jb2_huff_dec(&bs, h_bmsz, &boob);
            jb2_bits_align(&bs);
            size_t bpos = jb2_bits_bytepos(&bs);
            jb2_bm *col = jb2_bm_new((int)totwidth, (int)hcheight, 0);
            if (col) {
                if (bmsize == 0) {
                    size_t row_bytes = ((size_t)totwidth + 7u) >> 3;
                    for (int y = 0; y < (int)hcheight; y++) {
                        if (bpos + row_bytes > bs.len) break;
                        for (int x = 0; x < (int)totwidth; x++) {
                            col->px[(size_t)y * (size_t)totwidth + (size_t)x] =
                                (bs.buf[bpos + (x >> 3)] >> (7 - (x & 7))) & 1u;
                        }
                        bpos += row_bytes;
                    }
                    bs.bitpos = bpos * 8u;
                } else if (bmsize > 0 && bpos + (size_t)bmsize <= bs.len) {
                    jb2_decode_mmr(bs.buf + bpos, (size_t)bmsize, col);
                    bs.bitpos = (bpos + (size_t)bmsize) * 8u;
                }
                int cx_off = 0;
                for (int k = hc_first; k < n_new; k++) {
                    int sw = hc_widths[k - hc_first];
                    jb2_bm *sb = jb2_bm_new(sw, (int)hcheight, 0);
                    if (sb && cx_off + sw <= (int)totwidth) {
                        for (int y = 0; y < (int)hcheight; y++) {
                            memcpy(sb->px + (size_t)y * (size_t)sw,
                                   col->px + (size_t)y * (size_t)totwidth + (size_t)cx_off, (size_t)sw);
                        }
                    }
                    all_syms[n_in + k] = sb;
                    cx_off += sw;
                }
                jb2_bm_free(col);
            }
        }
    }

    jb2_bm **exported = (jb2_bm **)calloc((size_t)(sdnumexsyms > 0 ? sdnumexsyms : 1), sizeof(jb2_bm *));
    int n_exp = 0;
    int exflag = 0;
    int idx = 0;
    int cur_total = n_in + n_new;
    while (idx < cur_total && n_exp <= (int)sdnumexsyms) {
        int eoob = 0;
        int64_t rlen = sdhuff ? jb2_huff_dec(&bs, h_b1, &eoob) : jb2_mq_int(&mq, iaex, &eoob);
        if (eoob || rlen < 0) break;
        for (int64_t r = 0; r < rlen && idx < cur_total; r++, idx++) {
            if (exflag && n_exp < (int)sdnumexsyms) {
                const jb2_bm *src = all_syms[idx];
                if (src) {
                    jb2_bm *cp = jb2_bm_new(src->w, src->h, 0);
                    if (cp && cp->px && src->px) memcpy(cp->px, src->px, (size_t)src->w * (size_t)src->h);
                    exported[n_exp++] = cp;
                } else {
                    exported[n_exp++] = jb2_bm_new(0, 0, 0);
                }
            }
        }
        exflag ^= 1;
    }

    for (int i = 0; i < n_new; i++) jb2_bm_free(all_syms[n_in + i]);
    free(all_syms);
    free(hc_widths);
    free(agg_ctx.iaid_cx);
    for (int i = 0; i < n_owned; i++) jb2_htab_free(owned_ht[i]);
    jb2_htab_free(h_b1);

    s->kind = JB2_RES_SYMDICT;
    s->syms = exported;
    s->n_syms = n_exp;
    if (sdret_ctx) {
        s->saved_gb_ctx = gb_ctx;
        s->saved_gr_ctx = gr_ctx;
    } else {
        free(gb_ctx);
        free(gr_ctx);
    }
}

static void jb2_handle_text(jb2_doc *d, jb2_seg *s) {
    const uint8_t *p = s->data;
    size_t len = s->data_len;
    if (len < 19) return;
    int rw = (int)jb2_u32(p);
    int rh = (int)jb2_u32(p + 4);
    int rx = (int)jb2_s32(p + 8);
    int ry = (int)jb2_s32(p + 12);
    uint8_t comb_fl = p[16];
    int comb_op = comb_fl & 7;
    uint16_t tfl = jb2_u16(p + 17);
    size_t off = 19;

    jb2_text_params tp;
    memset(&tp, 0, sizeof(tp));
    tp.sbhuff = tfl & 1;
    tp.sbrefine = (tfl >> 1) & 1;
    tp.log_sbstrips = (tfl >> 2) & 3;
    tp.sbstrips = 1 << tp.log_sbstrips;
    tp.refcorner = (tfl >> 4) & 3;
    tp.transposed = (tfl >> 6) & 1;
    tp.comb_op = (tfl >> 7) & 3;
    tp.def_px = (tfl >> 9) & 1;
    int dsoff = (tfl >> 10) & 0x1F;
    if (dsoff >= 16) dsoff -= 32;
    tp.dsoffset = dsoff;
    tp.sbrtemplate = (tfl >> 15) & 1;
    tp.sbrat[0] = -1; tp.sbrat[1] = -1; tp.sbrat[2] = -1; tp.sbrat[3] = -1;

    uint16_t hfl = 0;
    if (tp.sbhuff) {
        if (off + 2 > len) return;
        hfl = jb2_u16(p + off);
        off += 2;
    }
    if (tp.sbrefine && tp.sbrtemplate == 0) {
        if (off + 4 > len) return;
        for (int i = 0; i < 4; i++) tp.sbrat[i] = (int8_t)p[off + i];
        off += 4;
    }
    if (off + 4 > len) return;
    tp.num_instances = jb2_u32(p + off);
    off += 4;

    int n_syms = 0;
    const jb2_htab *custom_ht[16] = {0};
    int n_cht = 0;
    for (uint32_t i = 0; i < s->n_refs; i++) {
        jb2_seg *rs = jb2_find_seg(d, s->refs[i]);
        if (!rs) continue;
        if (rs->kind == JB2_RES_SYMDICT) { if (rs->n_syms < 0 || rs->n_syms > JB2_MAX_SYMS - n_syms) return; n_syms += rs->n_syms; }
        else if (rs->kind == JB2_RES_HTAB && rs->htab && n_cht < 16) custom_ht[n_cht++] = rs->htab;
    }
    if (n_syms <= 0 || n_syms > JB2_MAX_SYMS) return;
    jb2_bm **syms = (jb2_bm **)malloc((size_t)n_syms * sizeof(jb2_bm *));
    if (!syms) return;
    int k = 0;
    for (uint32_t i = 0; i < s->n_refs; i++) {
        jb2_seg *rs = jb2_find_seg(d, s->refs[i]);
        if (rs && rs->kind == JB2_RES_SYMDICT) {
            for (int j = 0; j < rs->n_syms; j++) syms[k++] = rs->syms[j];
        }
    }

    jb2_htab *owned[12] = {0};
    int n_own = 0;
    jb2_bm *bm = NULL;
    if (tp.sbhuff) {
        int c = 0;
        int fs = hfl & 3, ds = (hfl >> 2) & 3, dt = (hfl >> 4) & 3;
        int rdw = (hfl >> 6) & 3, rdh = (hfl >> 8) & 3, rdx = (hfl >> 10) & 3, rdy = (hfl >> 12) & 3;
        int rsz = (hfl >> 14) & 1;

        if (fs == 0) tp.h_fs = owned[n_own++] = jb2_std_htab(6);
        else if (fs == 1) tp.h_fs = owned[n_own++] = jb2_std_htab(7);
        else if (fs == 3 && c < n_cht) tp.h_fs = custom_ht[c++];

        if (ds == 0) tp.h_ds = owned[n_own++] = jb2_std_htab(8);
        else if (ds == 1) tp.h_ds = owned[n_own++] = jb2_std_htab(9);
        else if (ds == 2) tp.h_ds = owned[n_own++] = jb2_std_htab(10);
        else if (ds == 3 && c < n_cht) tp.h_ds = custom_ht[c++];

        if (dt == 0) tp.h_dt = owned[n_own++] = jb2_std_htab(11);
        else if (dt == 1) tp.h_dt = owned[n_own++] = jb2_std_htab(12);
        else if (dt == 2) tp.h_dt = owned[n_own++] = jb2_std_htab(13);
        else if (dt == 3 && c < n_cht) tp.h_dt = custom_ht[c++];

        if (rdw == 0) tp.h_rdw = owned[n_own++] = jb2_std_htab(14);
        else if (rdw == 1) tp.h_rdw = owned[n_own++] = jb2_std_htab(15);
        else if (rdw == 3 && c < n_cht) tp.h_rdw = custom_ht[c++];

        if (rdh == 0) tp.h_rdh = owned[n_own++] = jb2_std_htab(14);
        else if (rdh == 1) tp.h_rdh = owned[n_own++] = jb2_std_htab(15);
        else if (rdh == 3 && c < n_cht) tp.h_rdh = custom_ht[c++];

        if (rdx == 0) tp.h_rdx = owned[n_own++] = jb2_std_htab(14);
        else if (rdx == 1) tp.h_rdx = owned[n_own++] = jb2_std_htab(15);
        else if (rdx == 3 && c < n_cht) tp.h_rdx = custom_ht[c++];

        if (rdy == 0) tp.h_rdy = owned[n_own++] = jb2_std_htab(14);
        else if (rdy == 1) tp.h_rdy = owned[n_own++] = jb2_std_htab(15);
        else if (rdy == 3 && c < n_cht) tp.h_rdy = custom_ht[c++];

        if (rsz == 0) tp.h_rsize = owned[n_own++] = jb2_std_htab(1);
        else if (c < n_cht) tp.h_rsize = custom_ht[c++];

        jb2_bits bs;
        jb2_bits_init(&bs, p + off, len - off);
        jb2_htab *h_sym = jb2_read_symid_htab(&bs, n_syms);
        tp.h_sym = h_sym;
        if (h_sym) {
            bm = jb2_decode_text_region(&tp, rw, rh, syms, n_syms, NULL, &bs, NULL, NULL);
            jb2_htab_free(h_sym);
        }
    } else {
        jb2_mq mq;
        jb2_mq_init(&mq, p + off, len - off);
        bm = jb2_decode_text_region(&tp, rw, rh, syms, n_syms, &mq, NULL, NULL, NULL);
    }

    for (int i = 0; i < n_own; i++) jb2_htab_free(owned[i]);
    free(syms);

    if (bm) {
        if (s->type == 4) {
            s->kind = JB2_RES_BITMAP;
            s->bm = bm;
        } else {
            jb2_page_compose(d, bm, rx, ry, comb_op, (comb_fl >> 3) & 1);
            jb2_bm_free(bm);
        }
    }
}

static void jb2_exec_segment(jb2_doc *d, jb2_seg *s) {
    switch (s->type) {
        case 0:  jb2_handle_symdict(d, s); break;
        case 4:
        case 6:
        case 7:  jb2_handle_text(d, s); break;
        case 16: jb2_handle_pattern_dict(s); break;
        case 20:
        case 22:
        case 23: jb2_handle_halftone(d, s); break;
        case 36:
        case 38:
        case 39: jb2_handle_generic(d, s); break;
        case 40:
        case 42:
        case 43: jb2_handle_refine(d, s); break;
        case 48: jb2_handle_page_info(d, s->data, s->data_len); break;
        case 50:
            if (s->data_len >= 4) {
                int y_end = (int)jb2_u32(s->data) + 1;
                if (d->page && d->page_unknown_h && y_end > d->page->h) {
                    jb2_bm_resize_h(d->page, y_end, d->page_def_px);
                }
            }
            break;
        case 53:
            s->htab = jb2_parse_custom_htab(s->data, s->data_len);
            if (s->htab) s->kind = JB2_RES_HTAB;
            break;
        default: break;
    }
}

static void jb2_parse_stream(jb2_doc *d, const uint8_t *buf, size_t len) {
    if (!buf || len < 11) return;
    size_t pos = 0;
    int random_access = 0;

    if (len >= 9 && memcmp(buf, "\x97JB2\r\n\x1A\n", 8) == 0) {
        uint8_t fh = buf[8];
        random_access = ((fh & 1) == 0);
        pos = 9 + ((fh & 2) ? 0 : 4);
    }

    int first_seg_idx = d->n_segs;
    while (pos + 6 <= len && d->n_segs < JB2_MAX_SEGS) {
        uint32_t seg_num = jb2_u32(buf + pos);
        uint8_t fl = buf[pos + 4];
        uint8_t stype = fl & 0x3Fu;
        size_t page_sz = (fl & 0x40u) ? 4u : 1u;
        pos += 5;

        uint8_t rb = buf[pos];
        uint32_t ref_cnt = rb >> 5;
        if (ref_cnt == 7) {
            if (pos + 4 > len) break;
            ref_cnt = jb2_u32(buf + pos) & 0x1FFFFFFFu;
            pos += 4 + (size_t)((ref_cnt + 1u + 7u) / 8u);
            if (pos > len || ref_cnt > 1024u) break;
        } else {
            pos += 1;
        }

        size_t ref_sz = (seg_num <= 256u) ? 1u : ((seg_num <= 65536u) ? 2u : 4u);
        if (pos + (size_t)ref_cnt * ref_sz + page_sz + 4u > len) break;

        uint32_t *refs = NULL;
        if (ref_cnt > 0) {
            refs = (uint32_t *)malloc((size_t)ref_cnt * sizeof(uint32_t));
            if (!refs) break;
            for (uint32_t i = 0; i < ref_cnt; i++) {
                if (ref_sz == 1) refs[i] = buf[pos];
                else if (ref_sz == 2) refs[i] = jb2_u16(buf + pos);
                else refs[i] = jb2_u32(buf + pos);
                pos += ref_sz;
            }
        }

        uint32_t page_assoc = (page_sz == 4) ? jb2_u32(buf + pos) : buf[pos];
        pos += page_sz;
        uint32_t dlen = jb2_u32(buf + pos);
        pos += 4;

        if (d->n_segs >= d->cap_segs) {
            int ncap = d->cap_segs ? d->cap_segs * 2 : 64;
            jb2_seg *ns = (jb2_seg *)realloc(d->segs, (size_t)ncap * sizeof(jb2_seg));
            if (!ns) { free(refs); break; }
            d->segs = ns;
            d->cap_segs = ncap;
        }
        jb2_seg *s = &d->segs[d->n_segs++];
        memset(s, 0, sizeof(*s));
        s->num = seg_num;
        s->type = stype;
        s->page = page_assoc;
        s->refs = refs;
        s->n_refs = ref_cnt;
        s->data_len = dlen;

        if (!random_access) {
            if (dlen == 0xFFFFFFFFu) {
                s->data = buf + pos;
                size_t avail = len - pos;
                size_t found = avail;
                if (avail >= 18) {
                    int mmr = buf[pos + 17] & 1;
                    size_t hdr = 18 + (mmr ? 0 : (((buf[pos + 17] >> 1) & 3) == 0 ? 8 : 2));
                    if (!mmr) {
                        for (size_t k = hdr; k + 6 <= avail; k++) {
                            if (buf[pos + k] == 0xFF && buf[pos + k + 1] == 0xAC) {
                                found = k + 6;
                                break;
                            }
                        }
                    } else {
                        for (size_t k = hdr; k + 6 <= avail; k++) {
                            if (buf[pos + k] == 0x00 && buf[pos + k + 1] == 0x00) {
                                found = k + 6;
                                break;
                            }
                        }
                    }
                }
                s->data_len = found;
                pos += found;
            } else {
                if (pos + dlen > len) {
                    s->data = buf + pos;
                    s->data_len = len - pos;
                    pos = len;
                } else {
                    s->data = buf + pos;
                    s->data_len = dlen;
                    pos += dlen;
                }
            }
            jb2_exec_segment(d, s);
            if (stype == 51) break;
        } else {
            if (stype == 51) break;
        }
    }

    if (random_access) {
        for (int i = first_seg_idx; i < d->n_segs; i++) {
            jb2_seg *s = &d->segs[i];
            if (s->type == 51) break;
            if (s->data_len == 0xFFFFFFFFu) {
                s->data = buf + pos;
                s->data_len = len - pos;
                pos = len;
            } else if (pos + s->data_len <= len) {
                s->data = buf + pos;
                pos += s->data_len;
            } else {
                s->data = buf + pos;
                s->data_len = len - pos;
                pos = len;
            }
            jb2_exec_segment(d, s);
        }
    }
}

uint8_t *thp_jbig2_decode(const uint8_t *glob, size_t glen,
                          const uint8_t *src, size_t slen,
                          int w_def, int h_def) {
    if (!src || slen == 0 || w_def <= 0 || h_def <= 0) return NULL;
    if (w_def > JB2_MAX_DIM || h_def > JB2_MAX_DIM) return NULL;
    if ((uint64_t)w_def * (uint64_t)h_def > JB2_MAX_PIXELS) return NULL;

    jb2_doc doc;
    memset(&doc, 0, sizeof(doc));
    doc.page_w = w_def;
    doc.page_h = h_def;

    if (glob && glen > 0) jb2_parse_stream(&doc, glob, glen);
    jb2_parse_stream(&doc, src, slen);

    uint8_t *out = (uint8_t *)calloc((size_t)w_def * (size_t)h_def, 1);
    if (!out) { jb2_doc_free(&doc); return NULL; }

    if (doc.page && doc.page->px) {
        int cw = doc.page->w < w_def ? doc.page->w : w_def;
        int ch = doc.page->h < h_def ? doc.page->h : h_def;
        for (int y = 0; y < ch; y++) {
            memcpy(out + (size_t)y * (size_t)w_def,
                   doc.page->px + (size_t)y * (size_t)doc.page->w, (size_t)cw);
        }
    }
    jb2_doc_free(&doc);
    return out;
}
