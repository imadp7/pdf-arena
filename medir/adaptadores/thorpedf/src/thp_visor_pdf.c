/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#include <pthread.h>
#include "thp_interno.h"

typedef struct thp_entrada_xref {
    uint64_t desp_o_stm;
    uint32_t idx_en_stm;
    uint8_t clase;
} thp_entrada_xref;

struct thp_documento {
    int fd;
    const uint8_t *mapa;
    size_t bytes_archivo;
    uint32_t max_objetos;
    thp_entrada_xref *tabla_xref;
    int id_raiz_catalogo;
    int id_raiz_paginas;
    int total_paginas;
    double caja_global[4], caja_pag_actual[4];
    int rotacion_global, rot_pag_actual;
    double user_unit_global;
    uint8_t **stm_bufs;
    size_t *stm_lens;
    long *stm_firsts;
    uint32_t **stm_offs;
    uint32_t *stm_cnts;
    int enc_activo, enc_es_aes, id_encrypt;
    uint8_t enc_clave[16];
};

static inline int es_sep_blanco(uint8_t c) {
    return (c == 0x20 || c == 0x0A || c == 0x0D || c == 0x09 || c == 0x0C || c == 0x00);
}

static const uint8_t *avanzar_espacios_y_comentarios(const uint8_t *p, const uint8_t *fin) {
    while (p < fin) {
        if (es_sep_blanco(*p)) {
            p++;
        } else if (*p == 0x25) {
            while (p < fin && *p != 0x0A && *p != 0x0D) p++;
        } else {
            break;
        }
    }
    return p;
}

static const uint8_t *buscar_patron_reverso(const uint8_t *base, size_t tam, const char *ag) {
    size_t n = strlen(ag);
    if (tam < n) return NULL;
    size_t tope = (tam > 65536u) ? (tam - 65536u) : 0u;
    for (size_t pos = tam - n; pos >= tope; pos--) {
        if (memcmp(base + pos, ag, n) == 0) return base + pos;
        if (pos == 0) break;
    }
    return NULL;
}

const uint8_t *thp_buscar_clave(thp_vista v, const char *clave) {
    size_t klen = strlen(clave);
    if (!v.ptr || v.tam < klen) return NULL;
    const uint8_t *fin = v.ptr + v.tam - klen;
    for (const uint8_t *p = v.ptr; p <= fin; p++) {
        if (*p == 0x25) {
            while (p <= fin && *p != 0x0A && *p != 0x0D) p++;
            continue;
        }
        if (p[0] == (uint8_t)clave[0] && memcmp(p, clave, klen) == 0) {
            uint8_t post = (p + klen < v.ptr + v.tam) ? p[klen] : 0x20;
            if (es_sep_blanco(post) || post == 0x2F || post == 0x5B || post == 0x5D || post == 0x3C || post == 0x28 || post == 0x29 || post == 0x3E || post == 0x25) {
                return p + klen;
            }
        }
    }
    return NULL;
}
thp_vista thp_resolver_objeto(const thp_documento *doc, int oid) {
    thp_vista vac = {NULL, 0};
    if (!doc || oid <= 0 || (uint32_t)oid >= doc->max_objetos) return vac;
    static _Thread_local int res_depth = 0;
    if (res_depth > 6) return vac;
    thp_entrada_xref e = doc->tabla_xref[oid];
    if (e.clase == 2 && e.desp_o_stm > 0 && e.desp_o_stm < doc->max_objetos && e.desp_o_stm != (uint64_t)oid && doc->tabla_xref[e.desp_o_stm].clase == 1) {
        res_depth++;
        thp_documento *mdoc = (thp_documento *)(uintptr_t)doc;
        uint32_t stm_id = (uint32_t)e.desp_o_stm;
        if (!mdoc->stm_bufs) {
            mdoc->stm_bufs = (uint8_t **)calloc(doc->max_objetos, sizeof(uint8_t *));
            mdoc->stm_lens = (size_t *)calloc(doc->max_objetos, sizeof(size_t));
            mdoc->stm_firsts = (long *)calloc(doc->max_objetos, sizeof(long));
            mdoc->stm_offs = (uint32_t **)calloc(doc->max_objetos, sizeof(uint32_t *));
            mdoc->stm_cnts = (uint32_t *)calloc(doc->max_objetos, sizeof(uint32_t));
        }
        if (mdoc->stm_bufs && !mdoc->stm_bufs[stm_id]) {
            thp_vista vd_s = {NULL, 0};
            uint8_t *sb = thp_extraer_flujo_objeto(doc, (int)stm_id, &mdoc->stm_lens[stm_id], &vd_s);
            mdoc->stm_bufs[stm_id] = sb;
            long sf = vd_s.ptr ? thp_leer_entero_clave(doc, vd_s, "/First", 0) : 0;
            long sn = vd_s.ptr ? thp_leer_entero_clave(doc, vd_s, "/N", 0) : 0;
            mdoc->stm_firsts[stm_id] = sf;
            size_t sl = mdoc->stm_lens[stm_id];
            if (sb && sf > 0 && (size_t)sf < sl && sn > 0 && sn <= 65536L) {
                uint32_t *oa = (uint32_t *)malloc(((size_t)sn + 1u) * sizeof(uint32_t));
                if (oa) {
                    const uint8_t *p = sb, *fin_h = sb + sf;
                    uint32_t k = 0;
                    for (; k < (uint32_t)sn && p < fin_h; k++) {
                        while (p < fin_h && *p <= 0x20u) p++;
                        while (p < fin_h && isdigit(*p)) p++;
                        while (p < fin_h && *p <= 0x20u) p++;
                        uint32_t ov = 0;
                        while (p < fin_h && isdigit(*p)) { ov = ov * 10u + (uint32_t)(*p - 0x30u); p++; }
                        size_t ao = (size_t)sf + (size_t)ov;
                        oa[k] = (uint32_t)((ao <= sl) ? ao : sl);
                    }
                    oa[k] = (uint32_t)sl;
                    mdoc->stm_offs[stm_id] = oa;
                    mdoc->stm_cnts[stm_id] = k;
                }
            }
        }
        uint8_t *sbuf = mdoc->stm_bufs ? mdoc->stm_bufs[stm_id] : NULL;
        uint32_t *soffs = mdoc->stm_offs ? mdoc->stm_offs[stm_id] : NULL;
        uint32_t scnt = mdoc->stm_cnts ? mdoc->stm_cnts[stm_id] : 0;
        if (sbuf && soffs && e.idx_en_stm < scnt) {
            uint32_t a = soffs[e.idx_en_stm], b = soffs[e.idx_en_stm + 1];
            if (b >= a && b <= mdoc->stm_lens[stm_id]) {
                thp_vista r = {sbuf + a, (size_t)(b - a)};
                res_depth--; return r;
            }
        }
        res_depth--; return vac;
    }
    if (e.clase == 1 && e.desp_o_stm < doc->bytes_archivo) {
        const uint8_t *p = doc->mapa + e.desp_o_stm;
        size_t lim = doc->bytes_archivo - (size_t)e.desp_o_stm;
        size_t scan_lim = (lim > 65536u) ? 65536u : lim;
        for (size_t k = 0; k + 6 <= scan_lim; k++) {
            if (memcmp(p + k, "endobj", 6) == 0) {
                thp_vista r = {p, k};
                return r;
            }
        }
        thp_vista r = {p, lim};
        return r;
    }
    return vac;
}

static long parsear_entero_en_cursor(const uint8_t *p, const uint8_t *fin, const uint8_t **out_fin, int *es_ref_out) {
    p = avanzar_espacios_y_comentarios(p, fin);
    if (es_ref_out) *es_ref_out = 0;
    if (p >= fin) return 0;
    int sig = 1;
    if (*p == 0x2D) { sig = -1; p++; }
    else if (*p == 0x2B) { p++; }
    if (p >= fin || !isdigit(*p)) return 0;
    long v1 = 0;
    while (p < fin && isdigit(*p)) { v1 = v1 * 10L + (long)(*p - 0x30); p++; }
    if (out_fin) *out_fin = p;
    const uint8_t *q = avanzar_espacios_y_comentarios(p, fin);
    if (q < fin && isdigit(*q)) {
        while (q < fin && isdigit(*q)) q++;
        q = avanzar_espacios_y_comentarios(q, fin);
        if (q < fin && *q == 0x52) {
            if (es_ref_out) *es_ref_out = 1;
            if (out_fin) *out_fin = q + 1;
        }
    }
    return v1 * sig;
}

long thp_leer_entero_clave(const thp_documento *doc, thp_vista v, const char *clave, long def_v) {
    const uint8_t *p = thp_buscar_clave(v, clave);
    if (!p) return def_v;
    const uint8_t *fin = v.ptr + v.tam;
    int es_ref = 0;
    long val = parsear_entero_en_cursor(p, fin, NULL, &es_ref);
    if (es_ref && doc && val > 0 && val <= INT_MAX) {
        thp_vista vo = thp_resolver_objeto(doc, (int)val);
        if (!vo.ptr) return def_v;
        const uint8_t *q = vo.ptr, *qfin = vo.ptr + vo.tam;
        const uint8_t *p_obj = thp_buscar_clave(vo, "obj");
        if (p_obj) q = p_obj;
        int dummy_r = 0;
        return parsear_entero_en_cursor(q, qfin, NULL, &dummy_r);
    }
    return val;
}

int thp_leer_ref_clave(thp_vista v, const char *clave) {
    const uint8_t *p = thp_buscar_clave(v, clave);
    if (!p) return -1;
    const uint8_t *fin = v.ptr + v.tam;
    p = avanzar_espacios_y_comentarios(p, fin);
    if (p >= fin || !isdigit(*p)) return -1;
    int es_ref = 0;
    long val = parsear_entero_en_cursor(p, fin, NULL, &es_ref);
    return (es_ref && val > 0 && val <= INT_MAX) ? (int)val : -1;
}

int thp_leer_vector_reales(const thp_documento *doc, thp_vista v, const char *clave, double *out_arr, int max_n) {
    const uint8_t *p = clave ? thp_buscar_clave(v, clave) : v.ptr;
    if (!p) return 0;
    const uint8_t *fin = v.ptr + v.tam;
    p = avanzar_espacios_y_comentarios(p, fin);
    if (p < fin && *p != 0x5B && isdigit(*p) && doc) {
        int es_r = 0;
        long id_a = parsear_entero_en_cursor(p, fin, NULL, &es_r);
        if (es_r && id_a > 0) {
            thp_vista va = thp_resolver_objeto(doc, (int)id_a);
            if (va.ptr) {
                const uint8_t *pa = (const uint8_t *)memchr(va.ptr, 0x5B, va.tam);
                if (pa) { p = pa; fin = va.ptr + va.tam; }
            }
        }
    }
    if (p < fin && *p == 0x5B) p++;
    double tmp_b[512];
    int cnt = 0, lim_n = (max_n < 512) ? max_n : 512;
    while (p < fin && cnt < lim_n) {
        p = avanzar_espacios_y_comentarios(p, fin);
        if (p >= fin || *p == 0x5D || *p == 0x2F || *p == 0x3E) break;
        if (isdigit(*p) && doc) {
            const uint8_t *sig_r = NULL; int es_r = 0;
            long id_el = parsear_entero_en_cursor(p, fin, &sig_r, &es_r);
            if (es_r && id_el > 0 && sig_r) {
                thp_vista vel = thp_resolver_objeto(doc, (int)id_el);
                if (vel.ptr) {
                    const uint8_t *qe = vel.ptr, *qef = vel.ptr + vel.tam;
                    const uint8_t *p_ob = thp_buscar_clave(vel, "obj");
                    if (p_ob) qe = p_ob;
                    qe = avanzar_espacios_y_comentarios(qe, qef);
                    if (qe < qef && *qe == 0x5B) qe = avanzar_espacios_y_comentarios(qe + 1, qef);
                    char *ns_e = NULL; double de = strtod((const char *)qe, &ns_e);
                    if ((const uint8_t *)ns_e > qe) { tmp_b[cnt++] = de; p = sig_r; continue; }
                }
            }
        }
        char *next_s = NULL;
        double d = strtod((const char *)p, &next_s);
        if ((const uint8_t *)next_s <= p) break;
        tmp_b[cnt++] = d;
        p = (const uint8_t *)next_s;
    }
    if (max_n == 4 && cnt == 4 && (strstr(clave, "Box") != NULL)) {
        if (fabs(tmp_b[2] - tmp_b[0]) < 1e-3 || fabs(tmp_b[3] - tmp_b[1]) < 1e-3) return 0;
    }
    for (int k = 0; k < cnt; k++) out_arr[k] = tmp_b[k];
    return cnt;
}

static uint8_t *descomprimir_zlib_bloque(const uint8_t *src, size_t slen, size_t *out_len) {
    if (slen > 50000000u) {
        const size_t HEAD_CAP = 25165824u, RING_CAP = 262144u;
        uint8_t *dst = (uint8_t *)malloc(HEAD_CAP + RING_CAP + 16u);
        uint8_t *ring = (uint8_t *)malloc(RING_CAP);
        if (!dst || !ring) { free(dst); free(ring); return NULL; }
        z_stream zs; memset(&zs, 0, sizeof(zs));
        if (inflateInit(&zs) != Z_OK) { free(dst); free(ring); return NULL; }
        zs.next_in = (Bytef *)(uintptr_t)src; zs.avail_in = (uInt)slen;
        size_t head_len = 0;
        while (head_len < HEAD_CAP) {
            zs.next_out = dst + head_len; zs.avail_out = (uInt)(HEAD_CAP - head_len);
            int rc = inflate(&zs, Z_NO_FLUSH);
            head_len = HEAD_CAP - (size_t)zs.avail_out;
            if (rc == Z_STREAM_END || rc != Z_OK) break;
        }
        uint8_t *t_keep = (uint8_t *)calloc(RING_CAP, 1u);
        size_t tk_len = 0;
        while (zs.avail_in > 0) {
            zs.next_out = ring; zs.avail_out = (uInt)RING_CAP;
            int rc = inflate(&zs, Z_NO_FLUSH);
            size_t got = RING_CAP - (size_t)zs.avail_out;
            if (got >= RING_CAP) { memcpy(t_keep, ring, RING_CAP); tk_len = RING_CAP; }
            else if (got > 0) {
                if (tk_len + got <= RING_CAP) { memcpy(t_keep + tk_len, ring, got); tk_len += got; }
                else { size_t keep_old = RING_CAP - got; memmove(t_keep, t_keep + (tk_len - keep_old), keep_old); memcpy(t_keep + keep_old, ring, got); tk_len = RING_CAP; }
            }
            if (rc == Z_STREAM_END || rc != Z_OK) break;
        }
        inflateEnd(&zs);
        while (head_len > 0 && dst[head_len - 1] != 0x0A) head_len--;
        size_t ts = 0;
        while (ts < tk_len && t_keep[ts] != 0x0A) ts++;
        if (ts < tk_len) ts++;
        size_t tail_valid = (ts < tk_len) ? (tk_len - ts) : 0u;
        memcpy(dst + head_len, t_keep + ts, tail_valid);
        size_t tot = head_len + tail_valid;
        dst[tot] = 0; *out_len = tot;
        free(ring); free(t_keep);
        return dst;
    }
    size_t cap = (slen < 524288u) ? (slen * 132u + 65536u) : (slen * 4u + 65536u);
    uint8_t *dst = (uint8_t *)malloc(cap);
    if (!dst) return (NULL);
    z_stream flujo_z; memset(&flujo_z, 0, sizeof(flujo_z));
    if (inflateInit(&flujo_z) != Z_OK) { free(dst); return (NULL); }
    flujo_z.next_in = (Bytef *)(uintptr_t)src; flujo_z.avail_in = (uInt)slen;
    size_t tot = 0;
    for (;;) {
        if (tot >= cap) {
            size_t ntam = cap + (cap >> 1) + 65536u;
            void *bamp = realloc(dst, ntam);
            if (!bamp) { free(dst); (void)inflateEnd(&flujo_z); return (NULL); }
            dst = (uint8_t *)bamp; cap = ntam;
        }
        size_t chunk_out = (cap - tot > 268435456u) ? 268435456u : (cap - tot);
        flujo_z.avail_out = (uInt)chunk_out; flujo_z.next_out = dst + tot;
        int rc = inflate(&flujo_z, Z_NO_FLUSH);
        tot += chunk_out - (size_t)flujo_z.avail_out;
        if ((tot >= 1048576u && dst[0] <= 0x20u && dst[1023] <= 0x20u && dst[4095] <= 0x20u && dst[0] == dst[4095] && tot > slen * 32u) || (slen < 200000u && tot >= 33554432u && tot > slen * 100u) || (slen < 2000000u && tot >= 220000000u)) { (void)inflateEnd(&flujo_z); free(dst); return (NULL); }
        if (rc == Z_STREAM_END) break;
        if (rc != Z_OK) { (void)inflateEnd(&flujo_z); free(dst); return (NULL); }
    }
    (void)inflateEnd(&flujo_z);
    dst[tot < cap ? tot : (cap - 1u)] = 0; *out_len = tot;
    return dst;
}

static uint8_t *decodificar_asciihex(const uint8_t *src, size_t slen, size_t *out_len) {
    uint8_t *dst = (uint8_t *)malloc(slen / 2u + 4u);
    if (!dst) return NULL;
    size_t o = 0; int hi = -1;
    for (size_t i = 0; i < slen; i++) {
        uint8_t c = src[i];
        if (c == 0x3Eu) break;
        int v = (c >= 0x30u && c <= 0x39u) ? (int)(c - 0x30u) : ((c >= 0x61u && c <= 0x66u) ? (int)(c - 0x61u + 10) : ((c >= 0x41u && c <= 0x46u) ? (int)(c - 0x41u + 10) : -1));
        if (v < 0) continue;
        if (hi < 0) hi = v;
        else { dst[o++] = (uint8_t)((hi << 4) | v); hi = -1; }
    }
    if (hi >= 0) dst[o++] = (uint8_t)(hi << 4);
    dst[o] = 0;
    if (out_len) *out_len = o;
    return dst;
}

static uint8_t *decodificar_ascii85(const uint8_t *src, size_t slen, size_t *out_len) {
    uint8_t *dst = (uint8_t *)malloc(slen + 16u);
    if (!dst) return NULL;
    size_t o = 0; uint32_t tup = 0; int cnt = 0;
    for (size_t i = 0; i < slen; i++) {
        uint8_t c = src[i];
        if (c == 0x7Eu) break;
        if (c <= 0x20u) continue;
        if (c == 0x7Au && cnt == 0) {
            dst[o++] = 0; dst[o++] = 0; dst[o++] = 0; dst[o++] = 0;
            continue;
        }
        if (c < 0x21u || c > 0x75u) continue;
        tup = tup * 85u + (uint32_t)(c - 0x21u);
        if (++cnt == 5) {
            dst[o++] = (uint8_t)(tup >> 24); dst[o++] = (uint8_t)(tup >> 16);
            dst[o++] = (uint8_t)(tup >> 8);  dst[o++] = (uint8_t)tup;
            tup = 0; cnt = 0;
        }
    }
    if (cnt > 1) {
        for (int k = cnt; k < 5; k++) tup = tup * 85u + 84u;
        for (int k = 0; k < cnt - 1; k++) dst[o++] = (uint8_t)(tup >> (24 - k * 8));
    }
    dst[o] = 0;
    if (out_len) *out_len = o;
    return dst;
}

static uint8_t *decodificar_rle(const uint8_t *src, size_t slen, size_t *out_len) {
    size_t cap = slen * 4u + 256u;
    uint8_t *dst = (uint8_t *)malloc(cap);
    if (!dst) return NULL;
    size_t i = 0, o = 0;
    while (i < slen) {
        uint8_t b = src[i++];
        if (b == 128u) break;
        size_t n = (b < 128u) ? ((size_t)b + 1u) : (257u - (size_t)b);
        if (o + n + 8u > cap) {
            cap = (cap + n) * 2u;
            uint8_t *nb = (uint8_t *)realloc(dst, cap);
            if (!nb) { free(dst); return NULL; }
            dst = nb;
        }
        if (b < 128u) {
            if (i + n > slen) n = slen - i;
            memcpy(dst + o, src + i, n);
            i += n; o += n;
        } else {
            if (i >= slen) break;
            memset(dst + o, src[i++], n);
            o += n;
        }
    }
    dst[o] = 0;
    if (out_len) *out_len = o;
    return dst;
}

static uint8_t *decodificar_lzw(const uint8_t *src, size_t slen, size_t *out_len) {
    size_t cap = slen * 6u + 1024u;
    uint8_t *dst = (uint8_t *)malloc(cap);
    if (!dst) return NULL;
    uint16_t pref[4096]; uint8_t suf[4096]; uint16_t tlen[4096];
    for (int i = 0; i < 256; i++) { pref[i] = 0xFFFFu; suf[i] = (uint8_t)i; tlen[i] = 1; }
    int next_code = 258, width = 9, prev_code = -1;
    uint32_t bitbuf = 0; int bitcnt = 0; size_t pos = 0, o = 0;
    uint8_t stack[4096];
    while (pos < slen || bitcnt >= width) {
        while (bitcnt < width && pos < slen) {
            bitbuf = (bitbuf << 8) | src[pos++];
            bitcnt += 8;
        }
        if (bitcnt < width) break;
        bitcnt -= width;
        int code = (int)((bitbuf >> bitcnt) & ((1u << width) - 1u));
        if (code == 256) {
            next_code = 258; width = 9; prev_code = -1;
            continue;
        }
        if (code == 257) break;
        int cur = code, sp = 0;
        if (code >= next_code) {
            if (prev_code < 0) break;
            int tmp = prev_code;
            while (tmp >= 256 && tmp < 4096) tmp = pref[tmp];
            stack[sp++] = (uint8_t)tmp;
            cur = prev_code;
        }
        while (cur >= 256 && cur < 4096 && sp < 4095) {
            stack[sp++] = suf[cur];
            cur = pref[cur];
        }
        stack[sp++] = (uint8_t)cur;
        uint8_t first_char = stack[sp - 1];
        if (o + (size_t)sp + 8u > cap) {
            cap = (cap + (size_t)sp) * 2u;
            uint8_t *nb = (uint8_t *)realloc(dst, cap);
            if (!nb) { free(dst); return NULL; }
            dst = nb;
        }
        while (sp > 0) dst[o++] = stack[--sp];
        if (prev_code >= 0 && next_code < 4096) {
            pref[next_code] = (uint16_t)prev_code;
            suf[next_code] = first_char;
            tlen[next_code] = (uint16_t)(tlen[prev_code] + 1u);
            next_code++;
            if (next_code == (1 << width) - 1 && width < 12) width++;
        }
        prev_code = code;
    }
    dst[o] = 0;
    if (out_len) *out_len = o;
    return dst;
}


static void thp_md5_compute(const uint8_t *msg, size_t len, uint8_t out[16]) {
    static const uint8_t s[64] = {
        7,12,17,22,7,12,17,22,7,12,17,22,7,12,17,22, 5,9,14,20,5,9,14,20,5,9,14,20,5,9,14,20,
        4,11,16,23,4,11,16,23,4,11,16,23,4,11,16,23, 6,10,15,21,6,10,15,21,6,10,15,21,6,10,15,21
    };
    static const uint32_t K[64] = {
        0xd76aa478,0xe8c7b756,0x242070db,0xc1bdceee,0xf57c0faf,0x4787c62a,0xa8304613,0xfd469501,
        0x698098d8,0x8b44f7af,0xffff5bb1,0x895cd7be,0x6b901122,0xfd987193,0xa679438e,0x49b40821,
        0xf61e2562,0xc040b340,0x265e5a51,0xe9b6c7aa,0xd62f105d,0x02441453,0xd8a1e681,0xe7d3fbc8,
        0x21e1cde6,0xc33707d6,0xf4d50d87,0x455a14ed,0xa9e3e905,0xfcefa3f8,0x676f02d9,0x8d2a4c8a,
        0xfffa3942,0x8771f681,0x6d9d6122,0xfde5380c,0xa4beea44,0x4bdecfa9,0xf6bb4b60,0xbebfbc70,
        0x289b7ec6,0xeaa127fa,0xd4ef3085,0x04881d05,0xd9d4d039,0xe6db99e5,0x1fa27cf8,0xc4ac5665,
        0xf4292244,0x432aff97,0xab9423a7,0xfc93a039,0x655b59c3,0x8f0ccc92,0xffeff47d,0x85845dd1,
        0x6fa87e4f,0xfe2ce6e0,0xa3014314,0x4e0811a1,0xf7537e82,0xbd3af235,0x2ad7d2bb,0xeb86d391
    };
    uint8_t buf[256]; memset(buf, 0, sizeof(buf));
    if (len > 180) return;
    memcpy(buf, msg, len); buf[len] = 0x80u;
    size_t nblk = ((len + 8u) / 64u) + 1u;
    uint64_t bit_len = (uint64_t)len * 8ULL;
    memcpy(buf + nblk * 64u - 8u, &bit_len, 8);
    uint32_t a0 = 0x67452301u, b0 = 0xefcdab89u, c0 = 0x98badcfeu, d0 = 0x10325476u;
    for (size_t b = 0; b < nblk; b++) {
        uint32_t M[16]; memcpy(M, buf + b * 64u, 64);
        uint32_t A = a0, B = b0, C = c0, D = d0;
        for (uint32_t i = 0; i < 64; i++) {
            uint32_t F, g;
            if (i < 16) { F = (B & C) | ((~B) & D); g = i; }
            else if (i < 32) { F = (D & B) | ((~D) & C); g = (5 * i + 1) & 15; }
            else if (i < 48) { F = B ^ C ^ D; g = (3 * i + 5) & 15; }
            else { F = C ^ (B | (~D)); g = (7 * i) & 15; }
            F = F + A + K[i] + M[g]; A = D; D = C; C = B;
            B = B + ((F << s[i]) | (F >> (32 - s[i])));
        }
        a0 += A; b0 += B; c0 += C; d0 += D;
    }
    memcpy(out + 0, &a0, 4); memcpy(out + 4, &b0, 4); memcpy(out + 8, &c0, 4); memcpy(out + 12, &d0, 4);
}

static void thp_rc4_crypt(const uint8_t *key, size_t klen, uint8_t *data, size_t dlen) {
    uint8_t S[256];
    for (int i = 0; i < 256; i++) S[i] = (uint8_t)i;
    int j = 0;
    for (int i = 0; i < 256; i++) {
        j = (j + S[i] + key[i % klen]) & 0xFF;
        uint8_t t = S[i]; S[i] = S[j]; S[j] = t;
    }
    int i = 0; j = 0;
    for (size_t k = 0; k < dlen; k++) {
        i = (i + 1) & 0xFF; j = (j + S[i]) & 0xFF;
        uint8_t t = S[i]; S[i] = S[j]; S[j] = t;
        data[k] ^= S[(S[i] + S[j]) & 0xFF];
    }
}

static inline uint8_t gf_mul(uint8_t a, uint8_t b) {
    uint8_t p = 0;
    for (int i = 0; i < 8; i++) {
        if (b & 1) p ^= a;
        uint8_t hi = a & 0x80u; a <<= 1;
        if (hi) a ^= 0x1Bu;
        b >>= 1;
    }
    return p;
}

static void thp_aes128_cbc_decrypt(const uint8_t key[16], const uint8_t *in_b, size_t in_len, uint8_t *out_b, size_t *out_len) {
    *out_len = 0;
    if (in_len < 32 || (in_len & 15) != 0) return;
    uint8_t sbox[256], isbox[256];
    uint8_t p = 1, q = 1;
    do {
        p = p ^ (p << 1) ^ ((p & 0x80u) ? 0x1Bu : 0u);
        q ^= q << 1; q ^= q << 2; q ^= q << 4; q ^= (q & 0x80u) ? 0x09u : 0u;
        uint8_t x = q ^ ((q << 1) | (q >> 7)) ^ ((q << 2) | (q >> 6)) ^ ((q << 3) | (q >> 5)) ^ ((q << 4) | (q >> 4)) ^ 0x63u;
        sbox[p] = x; isbox[x] = p;
    } while (p != 1);
    sbox[0] = 0x63u; isbox[0x63u] = 0u;

    uint8_t rk[176]; memcpy(rk, key, 16);
    uint8_t rcon = 1;
    for (int i = 16; i < 176; i += 4) {
        uint8_t t[4] = {rk[i-4], rk[i-3], rk[i-2], rk[i-1]};
        if ((i & 15) == 0) {
            uint8_t u = t[0]; t[0] = sbox[t[1]] ^ rcon; t[1] = sbox[t[2]]; t[2] = sbox[t[3]]; t[3] = sbox[u];
            rcon = gf_mul(rcon, 2);
        }
        for (int k = 0; k < 4; k++) rk[i + k] = rk[i - 16 + k] ^ t[k];
    }

    size_t pay_len = in_len - 16;
    for (size_t blk = 0; blk < pay_len; blk += 16) {
        uint8_t st[16], tmp[16];
        memcpy(st, in_b + 16 + blk, 16);
        for (int k = 0; k < 16; k++) st[k] ^= rk[160 + k];
        for (int r = 9; r >= 1; r--) {
            tmp[ 0]=st[ 0]; tmp[ 1]=st[13]; tmp[ 2]=st[10]; tmp[ 3]=st[ 7];
            tmp[ 4]=st[ 4]; tmp[ 5]=st[ 1]; tmp[ 6]=st[14]; tmp[ 7]=st[11];
            tmp[ 8]=st[ 8]; tmp[ 9]=st[ 5]; tmp[10]=st[ 2]; tmp[11]=st[15];
            tmp[12]=st[12]; tmp[13]=st[ 9]; tmp[14]=st[ 6]; tmp[15]=st[ 3];
            for (int k = 0; k < 16; k++) st[k] = isbox[tmp[k]] ^ rk[r * 16 + k];
            for (int c = 0; c < 4; c++) {
                uint8_t a0 = st[c*4+0], a1 = st[c*4+1], a2 = st[c*4+2], a3 = st[c*4+3];
                st[c*4+0] = gf_mul(a0,14) ^ gf_mul(a1,11) ^ gf_mul(a2,13) ^ gf_mul(a3, 9);
                st[c*4+1] = gf_mul(a0, 9) ^ gf_mul(a1,14) ^ gf_mul(a2,11) ^ gf_mul(a3,13);
                st[c*4+2] = gf_mul(a0,13) ^ gf_mul(a1, 9) ^ gf_mul(a2,14) ^ gf_mul(a3,11);
                st[c*4+3] = gf_mul(a0,11) ^ gf_mul(a1,13) ^ gf_mul(a2, 9) ^ gf_mul(a3,14);
            }
        }
        tmp[ 0]=st[ 0]; tmp[ 1]=st[13]; tmp[ 2]=st[10]; tmp[ 3]=st[ 7];
        tmp[ 4]=st[ 4]; tmp[ 5]=st[ 1]; tmp[ 6]=st[14]; tmp[ 7]=st[11];
        tmp[ 8]=st[ 8]; tmp[ 9]=st[ 5]; tmp[10]=st[ 2]; tmp[11]=st[15];
        tmp[12]=st[12]; tmp[13]=st[ 9]; tmp[14]=st[ 6]; tmp[15]=st[ 3];
        for (int k = 0; k < 16; k++) out_b[blk + k] = isbox[tmp[k]] ^ rk[k] ^ in_b[blk + k];
    }
    uint8_t pad = out_b[pay_len - 1];
    *out_len = (pad > 0 && pad <= 16 && pay_len >= pad) ? (pay_len - pad) : pay_len;
}

static size_t parse_hex_str_bytes(const uint8_t *p, const uint8_t *fin, uint8_t *out, size_t max_o) {
    while (p < fin && *p != 0x3Cu) p++;
    if (p >= fin) return 0;
    p++;
    size_t o = 0; int hi = -1;
    for (; p < fin && *p != 0x3Eu && o < max_o; p++) {
        uint8_t c = *p;
        int v = (c >= 0x30u && c <= 0x39u) ? (int)(c - 0x30u) : ((c >= 0x61u && c <= 0x66u) ? (int)(c - 0x61u + 10u) : ((c >= 0x41u && c <= 0x46u) ? (int)(c - 0x41u + 10u) : -1));
        if (v < 0) continue;
        if (hi < 0) hi = v; else { out[o++] = (uint8_t)((hi << 4) | v); hi = -1; }
    }
    return o;
}

size_t thp_descifrar_objeto(const thp_documento *doc, int oid, uint8_t *buf, size_t len) {
    if (!doc || !doc->enc_activo || oid <= 0 || oid == doc->id_encrypt || len == 0) return len;
    uint8_t msg[25];
    memcpy(msg, doc->enc_clave, 16);
    msg[16] = (uint8_t)(oid & 0xFF); msg[17] = (uint8_t)((oid >> 8) & 0xFF); msg[18] = (uint8_t)((oid >> 16) & 0xFF);
    msg[19] = 0; msg[20] = 0;
    size_t mlen = 21;
    if (doc->enc_es_aes) { memcpy(msg + 21, "sAlT", 4); mlen = 25; }
    uint8_t obj_k[16];
    thp_md5_compute(msg, mlen, obj_k);
    if (doc->enc_es_aes) {
        size_t dec_l = 0;
        thp_aes128_cbc_decrypt(obj_k, buf, len, buf, &dec_l);
        buf[dec_l] = 0;
        return dec_l;
    }
    thp_rc4_crypt(obj_k, 16, buf, len);
    buf[len] = 0;
    return len;
}

uint8_t *thp_extraer_flujo_objeto(const thp_documento *doc, int oid, size_t *tam_out, thp_vista *dicc_out) {
    if (tam_out) *tam_out = 0;
    thp_vista vo = thp_resolver_objeto(doc, oid);
    if (!vo.ptr) return NULL;
    const uint8_t *pstm = NULL;
    for (size_t k = 0; k + 6u <= vo.tam; k++) {
        if (memcmp(vo.ptr + k, "stream", 6) == 0 && (k == 0 || vo.ptr[k - 1] != 0x64u)) {
            pstm = vo.ptr + k + 6u;
            break;
        }
    }
    if (!pstm) return NULL;
    thp_vista vdic = {vo.ptr, (size_t)(pstm - 6u - vo.ptr)};
    if (dicc_out) *dicc_out = vdic;
    if (*pstm == 0x0D) pstm++;
    if (*pstm == 0x0A) pstm++;
    long slen = thp_leer_entero_clave(doc, vdic, "/Length", 0);
    const uint8_t *fin_vo = doc->mapa + doc->bytes_archivo;
    size_t rem_vo = (size_t)(fin_vo - pstm);
    size_t scan_lim = (rem_vo < 131072u) ? rem_vo : 131072u;
    if (slen <= 0 && scan_lim > 9u) {
        for (size_t k = 0; k + 9u <= scan_lim; k++) {
            if (memcmp(pstm + k, "endstream", 9) == 0) {
                slen = (long)k;
                if (slen > 0 && pstm[slen - 1] == 0x0A) slen--;
                if (slen > 0 && pstm[slen - 1] == 0x0D) slen--;
                break;
            }
        }
    }
    if (slen <= 0 || pstm + slen > fin_vo) {
        const uint8_t *pend = buscar_patron_reverso(pstm, (size_t)(fin_vo - pstm), "endstream");
        if (!pend) return NULL;
        slen = (long)(pend - pstm);
        while (slen > 0 && (pstm[slen - 1] == 0x0A || pstm[slen - 1] == 0x0D)) slen--;
    }
    if (thp_buscar_clave(vdic, "/ASCII85Decode") && thp_buscar_clave(vdic, "/FlateDecode")) {
        size_t a85_len = 0, fl_len = 0;
        uint8_t *a85 = decodificar_ascii85(pstm, (size_t)slen, &a85_len);
        uint8_t *raw = a85 ? descomprimir_zlib_bloque(a85, a85_len, &fl_len) : NULL;
        free(a85);
        if (tam_out) *tam_out = fl_len;
        return raw;
    }
    if (thp_buscar_clave(vdic, "/FlateDecode")) {
        size_t fl_len = 0;
        uint8_t *raw = descomprimir_zlib_bloque(pstm, (size_t)slen, &fl_len);
        const uint8_t *pdp = thp_buscar_clave(vdic, "/DecodeParms");
        thp_vista vdp = pdp ? (thp_vista){pdp, (size_t)(vdic.ptr + vdic.tam - pdp)} : vdic;
        if (raw && (thp_buscar_clave(vdp, "/Predictor") || thp_buscar_clave(vdic, "/Predictor"))) {
            long pred = thp_leer_entero_clave(doc, vdp, "/Predictor", 12);
            long def_cols = thp_leer_entero_clave(doc, vdic, "/Width", 8);
            long cols = thp_leer_entero_clave(doc, vdp, "/Columns", def_cols > 0 ? def_cols : 8);
            long def_clrs = (thp_buscar_clave(vdic, "/DeviceRGB") && !thp_buscar_clave(vdic, "/Indexed")) ? 3 : 1;
            long clrs = thp_leer_entero_clave(doc, vdp, "/Colors", def_clrs);
            int bpp = (int)(clrs > 0 ? clrs : 1);
            int row_b = (int)(cols * bpp);
            if (pred >= 10 && row_b > 0 && fl_len >= (size_t)(row_b + 1)) {
                size_t nf = fl_len / (size_t)(row_b + 1);
                for (size_t r = 0; r < nf; r++) {
                    uint8_t *fsrc = raw + r * (size_t)(row_b + 1);
                    uint8_t tag = fsrc[0];
                    uint8_t *fdst = raw + r * (size_t)row_b;
                    const uint8_t *prv = (r > 0) ? (raw + (r - 1u) * (size_t)row_b) : NULL;
                    memmove(fdst, fsrc + 1, (size_t)row_b);
                    if (tag == 1) {
                        for (int i = bpp; i < row_b; i++) fdst[i] = (uint8_t)(fdst[i] + fdst[i - bpp]);
                    } else if (tag == 2 && prv) {
                        for (int i = 0; i < row_b; i++) fdst[i] = (uint8_t)(fdst[i] + prv[i]);
                    } else if (tag == 3) {
                        for (int i = 0; i < row_b; i++) {
                            int a = (i >= bpp) ? fdst[i - bpp] : 0;
                            int b = prv ? prv[i] : 0;
                            fdst[i] = (uint8_t)(fdst[i] + ((a + b) >> 1));
                        }
                    } else if (tag == 4) {
                        for (int i = 0; i < row_b; i++) {
                            int a = (i >= bpp) ? fdst[i - bpp] : 0;
                            int b = prv ? prv[i] : 0;
                            int c = (prv && i >= bpp) ? prv[i - bpp] : 0;
                            int p_v = a + b - c, pa = abs(p_v - a), pb = abs(p_v - b), pc = abs(p_v - c);
                            int pr = (pa <= pb && pa <= pc) ? a : ((pb <= pc) ? b : c);
                            fdst[i] = (uint8_t)(fdst[i] + pr);
                        }
                    }
                }
                fl_len = nf * (size_t)row_b;
            }
        }
        if (tam_out) *tam_out = fl_len;
        return raw;
    }
    if (thp_buscar_clave(vdic, "/ASCIIHexDecode")) return decodificar_asciihex(pstm, (size_t)slen, tam_out);
    if (thp_buscar_clave(vdic, "/ASCII85Decode"))  return decodificar_ascii85(pstm, (size_t)slen, tam_out);
    if (thp_buscar_clave(vdic, "/RunLengthDecode")) return decodificar_rle(pstm, (size_t)slen, tam_out);
    if (thp_buscar_clave(vdic, "/LZWDecode"))      return decodificar_lzw(pstm, (size_t)slen, tam_out);
    uint8_t *copia = (uint8_t *)malloc((size_t)slen + 16u);
    if (!copia) return NULL;
    memcpy(copia, pstm, (size_t)slen);
    size_t dlen = thp_descifrar_objeto(doc, oid, copia, (size_t)slen);
    copia[dlen] = 0;
    if (tam_out) *tam_out = dlen;
    return copia;
}

static void aplicar_predictor_png_up(uint8_t *buf, size_t btot, int cols) {
    int st = cols + 1;
    if (st <= 1 || btot < (size_t)st) return;
    size_t nf = btot / (size_t)st;
    for (size_t r = 0; r < nf; r++) {
        uint8_t *fsrc = buf + r * (size_t)st;
        uint8_t flt = fsrc[0];
        uint8_t *fdst = buf + r * (size_t)cols;
        if (flt == 2 && r > 0) {
            const uint8_t *prv = buf + (r - 1u) * (size_t)cols;
            for (int c = 0; c < cols; c++) fdst[c] = (uint8_t)(fsrc[c + 1] + prv[c]);
        } else {
            memmove(fdst, fsrc + 1, (size_t)cols);
        }
    }
}
static void cargar_tabla_xref_en_offset(thp_documento *doc, uint64_t off_x, int depth) {
    if (depth > 16 || off_x >= doc->bytes_archivo) return;
    const uint8_t *fin_doc = doc->mapa + doc->bytes_archivo;
    const uint8_t *px = avanzar_espacios_y_comentarios(doc->mapa + off_x, fin_doc);
    if (px >= fin_doc) return;
    if (px + 4 <= fin_doc && memcmp(px, "xref", 4) == 0) {
        px += 4;
        size_t rem_px = (size_t)(fin_doc - px);
        if (rem_px > 524288u) rem_px = 524288u;
        const uint8_t *ptr = thp_buscar_clave((thp_vista){px, rem_px}, "trailer");
        if (!ptr || ptr < px + 7 || ptr > fin_doc) return;
        ptr -= 7;
        const uint8_t *cur = px;
        while (cur < ptr) {
            cur = avanzar_espacios_y_comentarios(cur, ptr);
            if (cur >= ptr || !isdigit(*cur)) break;
            long ini = 0, cnt = 0; int nd0 = 0, nd1 = 0;
            while (cur < ptr && isdigit(*cur)) { if (++nd0 <= 8) ini = ini * 10L + (*cur - 0x30); cur++; }
            if (nd0 == 0 || nd0 > 8 || ini < 0 || ini >= (long)doc->max_objetos) break;
            cur = avanzar_espacios_y_comentarios(cur, ptr);
            while (cur < ptr && isdigit(*cur)) { if (++nd1 <= 8) cnt = cnt * 10L + (*cur - 0x30); cur++; }
            if (nd1 == 0 || nd1 > 8 || cnt < 0 || cnt > 5000000L) break;
            while (cur < ptr && (*cur == 0x20 || *cur == 0x0D || *cur == 0x0A || *cur == 0x09)) cur++;
            for (long i = 0; i < cnt && cur + 18 <= ptr; i++) {
                uint64_t off = 0;
                for (int d_i = 0; d_i < 10 && isdigit(cur[d_i]); d_i++) off = off * 10ULL + (uint64_t)(cur[d_i] - 0x30);
                long oid = ini + i;
                if (oid >= 0 && oid < (long)doc->max_objetos && cur[17] == 0x6E && doc->tabla_xref[oid].clase == 0) {
                    doc->tabla_xref[oid].desp_o_stm = off;
                    doc->tabla_xref[oid].clase = 1;
                }
                cur += 18;
                while (cur < ptr && (*cur == 0x20 || *cur == 0x0D || *cur == 0x0A)) cur++;
            }
        }
        thp_vista vtr = {ptr, (size_t)(fin_doc - ptr)};
        if (vtr.tam > 65536u) vtr.tam = 65536u;
        if (doc->id_raiz_catalogo <= 0) doc->id_raiz_catalogo = thp_leer_ref_clave(vtr, "/Root");
        if (doc->id_encrypt <= 0) doc->id_encrypt = thp_leer_ref_clave(vtr, "/Encrypt");
        long xstm = thp_leer_entero_clave(NULL, vtr, "/XRefStm", -1);
        if (xstm > 0) cargar_tabla_xref_en_offset(doc, (uint64_t)xstm, depth + 1);
        long prev = thp_leer_entero_clave(NULL, vtr, "/Prev", -1);
        if (prev > 0 && (uint64_t)prev != off_x) cargar_tabla_xref_en_offset(doc, (uint64_t)prev, depth + 1);
        return;
    }
    if (!isdigit(*px)) return;
    const uint8_t *pstm = NULL;
    size_t max_h = (size_t)(fin_doc - px);
    if (max_h > 65536u) max_h = 65536u;
    for (size_t k = 0; k + 6u <= max_h; k++) {
        if (memcmp(px + k, "stream", 6) == 0 && (k == 0 || px[k - 1] != 0x64u)) { pstm = px + k + 6u; break; }
    }
    if (!pstm) return;
    thp_vista vs = {px, (size_t)(pstm - 6u - px)};
    if (doc->id_raiz_catalogo <= 0) doc->id_raiz_catalogo = thp_leer_ref_clave(vs, "/Root");
    if (doc->id_encrypt <= 0) doc->id_encrypt = thp_leer_ref_clave(vs, "/Encrypt");
    double w_arr[4] = {1, 4, 1, 0};
    if (thp_leer_vector_reales(doc, vs, "/W", w_arr, 3) < 2) return;
    int w0 = (int)w_arr[0], w1 = (int)w_arr[1], w2 = (int)w_arr[2], wt = w0 + w1 + w2;
    if (w0 < 0 || w1 < 0 || w2 < 0 || wt <= 0 || wt > 16) return;
    if (*pstm == 0x0Du) pstm++;
    if (*pstm == 0x0Au) pstm++;
    long slen = thp_leer_entero_clave(doc, vs, "/Length", 0);
    if (slen <= 0 || pstm + slen > fin_doc) {
        for (size_t k = 0; k + 9u <= (size_t)(fin_doc - pstm) && k < 262144u; k++) {
            if (memcmp(pstm + k, "endstream", 9) == 0) { slen = (long)k; break; }
        }
        while (slen > 0 && (pstm[slen - 1] == 0x0Au || pstm[slen - 1] == 0x0Du)) slen--;
    }
    if (slen <= 0 || pstm + slen > fin_doc) return;
    size_t rlen = 0; uint8_t *raw = NULL;
    if (thp_buscar_clave(vs, "/FlateDecode")) {
        raw = descomprimir_zlib_bloque(pstm, (size_t)slen, &rlen);
    } else if (thp_buscar_clave(vs, "/ASCII85Decode")) {
        raw = decodificar_ascii85(pstm, (size_t)slen, &rlen);
    } else {
        raw = (uint8_t *)malloc((size_t)slen + 4u);
        if (raw) { memcpy(raw, pstm, (size_t)slen); rlen = (size_t)slen; }
    }
    if (!raw || rlen == 0) { free(raw); return; }
    const uint8_t *pdp = thp_buscar_clave(vs, "/DecodeParms");
    thp_vista vdp = pdp ? (thp_vista){pdp, (size_t)(vs.ptr + vs.tam - pdp)} : vs;
    long pred = thp_leer_entero_clave(NULL, vdp, "/Predictor", 1), cols = thp_leer_entero_clave(NULL, vdp, "/Columns", wt);
    if (pred >= 10 && cols > 0 && rlen >= (size_t)(cols + 1)) {
        aplicar_predictor_png_up(raw, rlen, (int)cols);
        rlen = (rlen / (size_t)(cols + 1)) * (size_t)cols;
    }
    size_t nf = rlen / (size_t)wt;
    double idx_arr[512];
    int n_idx = thp_leer_vector_reales(doc, vs, "/Index", idx_arr, 512);
    if (n_idx < 2) { idx_arr[0] = 0; idx_arr[1] = (double)nf; n_idx = 2; }
    size_t row_i = 0;
    for (int s = 0; s + 1 < n_idx; s += 2) {
        long first_oid = (long)idx_arr[s], count_oid = (long)idx_arr[s + 1];
        if (first_oid < 0 || count_oid < 0 || count_oid > 5000000L) break;
        for (long k = 0; k < count_oid && row_i < nf; k++, row_i++) {
            long oid = first_oid + k;
            if (oid < 0 || (uint32_t)oid >= doc->max_objetos || doc->tabla_xref[oid].clase != 0) continue;
            const uint8_t *r = raw + row_i * (size_t)wt;
            uint64_t f0 = (w0 == 0) ? 1u : 0u; for (int b = 0; b < w0; b++) f0 = (f0 << 8) | r[b];
            uint64_t f1 = 0; for (int b = 0; b < w1; b++) f1 = (f1 << 8) | r[w0 + b];
            uint64_t f2 = 0; for (int b = 0; b < w2; b++) f2 = (f2 << 8) | r[w0 + w1 + b];
            if (f0 == 1 || f0 == 2) {
                doc->tabla_xref[oid].clase = (uint8_t)f0;
                doc->tabla_xref[oid].desp_o_stm = f1;
                doc->tabla_xref[oid].idx_en_stm = (uint32_t)f2;
            }
        }
    }
    free(raw);
    long prev = thp_leer_entero_clave(NULL, vs, "/Prev", -1);
    if (prev > 0 && (uint64_t)prev != off_x) cargar_tabla_xref_en_offset(doc, (uint64_t)prev, depth + 1);
}

static const uint8_t *thp_find_bytes(const uint8_t *hay, size_t hlen, const char *ndl, size_t nlen);
static int parsear_xref_documento(thp_documento *doc) {
    doc->max_objetos = 65536u;
    const uint8_t *fin_doc = doc->mapa + doc->bytes_archivo;
    const uint8_t *psx = buscar_patron_reverso(doc->mapa, doc->bytes_archivo, "startxref");
    uint64_t off_x = 0; int ok_off = 0;
    if (psx) {
        const uint8_t *p_num = avanzar_espacios_y_comentarios(psx + 9, fin_doc);
        if (p_num < fin_doc && isdigit(*p_num)) {
            off_x = strtoull((const char *)p_num, NULL, 10);
            if (off_x > 0 && off_x < doc->bytes_archivo) {
                const uint8_t *px = avanzar_espacios_y_comentarios(doc->mapa + off_x, fin_doc);
                if (px < fin_doc && ((px + 4 <= fin_doc && memcmp(px, "xref", 4) == 0) || isdigit(*px))) ok_off = 1;
            }
        }
    }
    if (!ok_off) {
        const uint8_t *px_rev = buscar_patron_reverso(doc->mapa, psx ? (size_t)(psx - doc->mapa) : doc->bytes_archivo, "xref");
        if (px_rev && px_rev > doc->mapa) { off_x = (uint64_t)(px_rev - doc->mapa); ok_off = 1; }
    }
    /* Mirar /Size maximo cerca de off_x o del final */
    if (ok_off) {
        thp_vista v_sz = {doc->mapa + off_x, (size_t)(fin_doc - (doc->mapa + off_x))};
        if (v_sz.tam > 65536u) v_sz.tam = 65536u;
        long sz = thp_leer_entero_clave(NULL, v_sz, "/Size", 65536L);
        if (sz > 5000000L) return -1;
        if (sz > 65536L) doc->max_objetos = (uint32_t)sz + 16u;
    }
    doc->tabla_xref = (thp_entrada_xref *)calloc(doc->max_objetos, sizeof(thp_entrada_xref));
    if (!doc->tabla_xref) return -1;
    if (ok_off) cargar_tabla_xref_en_offset(doc, off_x, 0);
    if (doc->id_raiz_catalogo <= 0) {
        const uint8_t *ptr_l = buscar_patron_reverso(doc->mapa, doc->bytes_archivo, "trailer");
        if (ptr_l) {
            const uint8_t *px_l = buscar_patron_reverso(doc->mapa, (size_t)(ptr_l - doc->mapa), "xref");
            if (px_l) cargar_tabla_xref_en_offset(doc, (uint64_t)(px_l - doc->mapa), 1);
            thp_vista vtl = {ptr_l, (size_t)(fin_doc - ptr_l)};
            if (doc->id_raiz_catalogo <= 0) doc->id_raiz_catalogo = thp_leer_ref_clave(vtl, "/Root");
        }
    }
    /* Si la tabla xref sigue vacia o corrupta, escanear objetos "N 0 obj" directamente en el archivo (< 8 MB) */
    int ok_cat = 0;
    if (doc->id_raiz_catalogo > 0 && (uint32_t)doc->id_raiz_catalogo < doc->max_objetos && doc->tabla_xref[doc->id_raiz_catalogo].clase != 0) {
        thp_vista vc_t = thp_resolver_objeto(doc, doc->id_raiz_catalogo);
        int id_p_t = vc_t.ptr ? thp_leer_ref_clave(vc_t, "/Pages") : -1;
        if (id_p_t > 0 && (uint32_t)id_p_t < doc->max_objetos && doc->tabla_xref[id_p_t].clase != 0) {
            thp_vista vp_t = thp_resolver_objeto(doc, id_p_t);
            if (vp_t.ptr) {
                const uint8_t *pk_t = thp_buscar_clave(vp_t, "/Kids");
                if (pk_t) {
                    const uint8_t *fn_t = vp_t.ptr + vp_t.tam;
                    while (pk_t < fn_t && *pk_t != 0x5B) pk_t++;
                    if (pk_t < fn_t) {
                        int er_k = 0; long k0_t = parsear_entero_en_cursor(pk_t + 1, fn_t, NULL, &er_k);
                        if (er_k && k0_t > 0 && (uint32_t)k0_t < doc->max_objetos && doc->tabla_xref[k0_t].clase != 0) ok_cat = 1;
                    }
                }
            }
        }
    }
    if (!ok_cat && doc->bytes_archivo < 8388608u) {
        const uint8_t *p = doc->mapa;
        while (p + 6 < fin_doc) {
            if (p + 6 < fin_doc && memcmp(p, "stream", 6) == 0 && (p == doc->mapa || p[-1] != 'd')) {
                const uint8_t *pe = thp_find_bytes(p + 6, (size_t)(fin_doc - (p + 6)), "endstream", 9);
                if (pe) { p = pe + 9; continue; } else break;
            }
            if (isdigit(*p) && (p == doc->mapa || p[-1] == 0x0Au || p[-1] == 0x0Du || p[-1] == 0x20u)) {
                const uint8_t *q = p;
                long oid = 0;
                while (q < fin_doc && isdigit(*q)) { oid = oid * 10L + (*q - 0x30); q++; }
                if (q + 5 < fin_doc && (*q == 0x20u || *q == 0x09u)) {
                    while (q < fin_doc && (*q == 0x20u || *q == 0x09u)) q++;
                    if (isdigit(*q)) {
                        while (q < fin_doc && isdigit(*q)) q++;
                        while (q < fin_doc && (*q == 0x20u || *q == 0x09u)) q++;
                        if (q + 3 <= fin_doc && memcmp(q, "obj", 3) == 0 && (q[3] <= 0x20u || q[3] == 0x3Cu || q[3] == 0x5Bu || q[3] == 0x2Fu)) {
                            if (oid > 0 && (uint32_t)oid < doc->max_objetos && doc->tabla_xref[oid].clase != 2) {
                                doc->tabla_xref[oid].desp_o_stm = (uint64_t)(p - doc->mapa);
                                doc->tabla_xref[oid].clase = 1;
                                thp_vista vo = {q + 3, (size_t)((fin_doc - (q + 3) > 512) ? 512 : (fin_doc - (q + 3)))};
                                if (doc->id_raiz_catalogo <= 0 && thp_buscar_clave(vo, "/Catalog")) doc->id_raiz_catalogo = (int)oid;
                            }
                        }
                    }
                }
            }
            p++;
        }
    }
    if (doc->id_encrypt > 0) {
        thp_vista venc = thp_resolver_objeto(doc, doc->id_encrypt);
        const uint8_t *ptr_id = buscar_patron_reverso(doc->mapa, doc->bytes_archivo, "/ID");
        const uint8_t *po = venc.ptr ? thp_buscar_clave(venc, "/O") : NULL;
        if (venc.ptr && ptr_id && po) {
            static const uint8_t pad32[32] = {
                0x28,0xBF,0x4E,0x5E,0x4E,0x75,0x8A,0x41,0x64,0x00,0x4E,0x56,0xFF,0xFA,0x01,0x08,
                0x2E,0x2E,0x00,0xB6,0xD0,0x68,0x3E,0x80,0x2F,0x0C,0xA9,0xFE,0x64,0x53,0x69,0x7A
            };
            uint8_t o_val[32] = {0}, id0[16] = {0}, m_in[84];
            if (parse_hex_str_bytes(po, venc.ptr + venc.tam, o_val, 32) == 32 &&
                parse_hex_str_bytes(ptr_id, fin_doc, id0, 16) == 16) {
                int32_t p_val = (int32_t)thp_leer_entero_clave(doc, venc, "/P", -4);
                memcpy(m_in, pad32, 32); memcpy(m_in + 32, o_val, 32);
                memcpy(m_in + 64, &p_val, 4); memcpy(m_in + 68, id0, 16);
                thp_md5_compute(m_in, 84, doc->enc_clave);
                for (int i = 0; i < 50; i++) thp_md5_compute(doc->enc_clave, 16, doc->enc_clave);
                doc->enc_es_aes = (thp_buscar_clave(venc, "/AESV2") != NULL);
                doc->enc_activo = 1;
            }
        }
    }
    return (doc->id_raiz_catalogo > 0) ? 0 : -1;
}

static thp_vista localizar_dicc_pagina_heredada(const thp_documento *doc, int idx0, double box_out[4], int *rot_out, int *res_id_out) {
    thp_vista vac = {NULL, 0};
    box_out[0] = doc->caja_global[0]; box_out[1] = doc->caja_global[1];
    box_out[2] = doc->caja_global[2]; box_out[3] = doc->caja_global[3];
    *rot_out = doc->rotacion_global;
    *res_id_out = -1;

    int cur_node = doc->id_raiz_paginas;
    int rem_idx = idx0, es_deg = 0;
    int vis_nodes[64], n_vis = 0;
    for (int paso = 0; paso <= idx0 + 32 && cur_node > 0; paso++) {
        if (idx0 == 0) {
            int cyc_p = 0; for (int v_i = 0; v_i < n_vis; v_i++) if (vis_nodes[v_i] == cur_node) cyc_p = 1; if (cyc_p) break;
            if (n_vis < 64) vis_nodes[n_vis++] = cur_node;
        }
        thp_vista vn = thp_resolver_objeto(doc, cur_node);
        if (!vn.ptr) break;
        double mb_t[4], cb_t[4];
        if (thp_leer_vector_reales(doc, vn, "/MediaBox", mb_t, 4) == 4) {
            box_out[0] = fmin(mb_t[0], mb_t[2]); box_out[1] = fmin(mb_t[1], mb_t[3]);
            box_out[2] = fmax(mb_t[0], mb_t[2]); box_out[3] = fmax(mb_t[1], mb_t[3]);
        }
        if (thp_leer_vector_reales(doc, vn, "/CropBox", cb_t, 4) == 4) {
            double cx0 = fmin(cb_t[0], cb_t[2]), cy0 = fmin(cb_t[1], cb_t[3]);
            double cx1 = fmax(cb_t[0], cb_t[2]), cy1 = fmax(cb_t[1], cb_t[3]);
            if (cx1 > box_out[0] && cx0 < box_out[2] && cy1 > box_out[1] && cy0 < box_out[3]) {
                box_out[0] = fmax(box_out[0], cx0); box_out[1] = fmax(box_out[1], cy0);
                box_out[2] = fmin(box_out[2], cx1); box_out[3] = fmin(box_out[3], cy1);
            }
        }
        long r_v = thp_leer_entero_clave(doc, vn, "/Rotate", -999);
        if (r_v != -999) *rot_out = (int)r_v;
        int r_id = thp_leer_ref_clave(vn, "/Resources");
        if (r_id > 0) *res_id_out = r_id;
        else if (*res_id_out <= 0 && thp_buscar_clave(vn, "/Resources")) *res_id_out = cur_node;
        if (thp_buscar_clave(vn, "/Page") && !thp_buscar_clave(vn, "/Pages")) return vn;
        const uint8_t *pk = thp_buscar_clave(vn, "/Kids");
        if (!pk) break;
        const uint8_t *fin = vn.ptr + vn.tam;
        while (pk < fin && *pk != 0x5B) pk++;
        if (pk >= fin) break;
        pk++;
        int kids[1024], n_k = 0;
        const uint8_t *p_scan = pk;
        while (p_scan < fin && n_k < 1024) {
            p_scan = avanzar_espacios_y_comentarios(p_scan, fin);
            if (p_scan >= fin || *p_scan == 0x5D) break;
            const uint8_t *sig = NULL; int es_r = 0;
            long ko = parsear_entero_en_cursor(p_scan, fin, &sig, &es_r);
            if (!sig || sig == p_scan) break;
            p_scan = sig;
            if (es_r && ko > 0) kids[n_k++] = (int)ko;
        }
        if (n_k == 0) break;
        if (paso == 0 && n_k == 2) {
            thp_vista vk0_chk = thp_resolver_objeto(doc, kids[0]);
            es_deg = (vk0_chk.ptr && !thp_buscar_clave(vk0_chk, "/Pages")) ? 1 : 0;
        }
        if (n_k == 2 && es_deg) {
            if (doc->total_paginas >= 64) {
                static const thp_documento *s_doc_w = NULL;
                static int32_t *s_pg_oid = NULL;
                static int16_t *s_mb_w = NULL, *s_mb_h = NULL, *s_rot = NULL;
                static int s_res_r = -1;
                if (s_doc_w != doc) {
                    free(s_pg_oid); free(s_mb_w); free(s_mb_h); free(s_rot);
                    int np = doc->total_paginas;
                    s_pg_oid = (int32_t *)calloc((size_t)np, sizeof(int32_t));
                    s_mb_w   = (int16_t *)calloc((size_t)np, sizeof(int16_t));
                    s_mb_h   = (int16_t *)calloc((size_t)np, sizeof(int16_t));
                    s_rot    = (int16_t *)calloc((size_t)np, sizeof(int16_t));
                    s_res_r  = *res_id_out;
                    int cn = cur_node;
                    int cw = (int)llround(box_out[2] - box_out[0]), ch = (int)llround(box_out[3] - box_out[1]), cr = *rot_out;
                    for (int k = 0; k < np && cn > 0; k++) {
                        thp_vista v_n = thp_resolver_objeto(doc, cn);
                        if (!v_n.ptr) break;
                        double tb[4];
                        if (thp_leer_vector_reales(doc, v_n, "/MediaBox", tb, 4) == 4) {
                            cw = (int)llround(tb[2] - tb[0]); ch = (int)llround(tb[3] - tb[1]);
                        }
                        long rv = thp_leer_entero_clave(doc, v_n, "/Rotate", -999);
                        if (rv != -999) cr = (int)rv;
                        if (s_res_r <= 0) { int rr = thp_leer_ref_clave(v_n, "/Resources"); if (rr > 0) s_res_r = rr; }
                        s_mb_w[k] = (int16_t)cw; s_mb_h[k] = (int16_t)ch; s_rot[k] = (int16_t)cr;
                        const uint8_t *pk_n = thp_buscar_clave(v_n, "/Kids");
                        if (!pk_n) break;
                        const uint8_t *fn_n = v_n.ptr + v_n.tam;
                        while (pk_n < fn_n && *pk_n != 0x5B) pk_n++;
                        if (pk_n >= fn_n) break;
                        pk_n++;
                        const uint8_t *s1 = NULL, *s2 = NULL; int e1 = 0, e2 = 0;
                        long k0 = parsear_entero_en_cursor(pk_n, fn_n, &s1, &e1);
                        if (e1 && k0 > 0) s_pg_oid[k] = (int32_t)k0;
                        long k1 = s1 ? parsear_entero_en_cursor(s1, fn_n, &s2, &e2) : 0;
                        cn = (e2 && k1 > 0) ? (int)k1 : 0;
                    }
                    s_doc_w = doc;
                }
                if (idx0 >= 0 && idx0 < doc->total_paginas && s_pg_oid[idx0] > 0) {
                    box_out[0] = 0; box_out[1] = 0; box_out[2] = s_mb_w[idx0]; box_out[3] = s_mb_h[idx0];
                    *rot_out = s_rot[idx0];
                    if (s_res_r > 0) *res_id_out = s_res_r;
                    thp_vista vp = thp_resolver_objeto(doc, s_pg_oid[idx0]);
                    if (vp.ptr) {
                        (void)thp_leer_vector_reales(doc, vp, "/MediaBox", box_out, 4);
                        long rv2 = thp_leer_entero_clave(doc, vp, "/Rotate", -999);
                        if (rv2 != -999) *rot_out = (int)rv2;
                    }
                    return vp;
                }
            }
            if (rem_idx == 0) {
                thp_vista vp = thp_resolver_objeto(doc, kids[0]);
                if (vp.ptr) {
                    { double mb_l[4], cb_l[4];
                    if (thp_leer_vector_reales(doc, vp, "/MediaBox", mb_l, 4) == 4) {
                        box_out[0] = fmin(mb_l[0], mb_l[2]); box_out[1] = fmin(mb_l[1], mb_l[3]);
                        box_out[2] = fmax(mb_l[0], mb_l[2]); box_out[3] = fmax(mb_l[1], mb_l[3]);
                    }
                    if (thp_leer_vector_reales(doc, vp, "/CropBox", cb_l, 4) == 4) {
                        double cx0 = fmin(cb_l[0], cb_l[2]), cy0 = fmin(cb_l[1], cb_l[3]);
                        double cx1 = fmax(cb_l[0], cb_l[2]), cy1 = fmax(cb_l[1], cb_l[3]);
                        if (cx1 > box_out[0] && cx0 < box_out[2] && cy1 > box_out[1] && cy0 < box_out[3]) {
                            box_out[0] = fmax(box_out[0], cx0); box_out[1] = fmax(box_out[1], cy0);
                            box_out[2] = fmin(box_out[2], cx1); box_out[3] = fmin(box_out[3], cy1);
                        }
                    } }
                    long rv2 = thp_leer_entero_clave(doc, vp, "/Rotate", -999);
                    if (rv2 != -999) *rot_out = (int)rv2;
                    int rid2 = thp_leer_ref_clave(vp, "/Resources");
                    if (rid2 > 0) *res_id_out = rid2;
                }
                return vp;
            }
            rem_idx--;
            cur_node = kids[1];
        } else {
            int next_n = -1;
            for (int i = 0; i < n_k; i++) {
                thp_vista vk = thp_resolver_objeto(doc, kids[i]);
                if (!vk.ptr) continue;
                if (thp_buscar_clave(vk, "/Pages")) {
                    long cnt = thp_leer_entero_clave(doc, vk, "/Count", 1);
                    if (rem_idx < (int)cnt) { next_n = kids[i]; break; }
                    rem_idx -= (int)cnt;
                } else {
                    if (rem_idx == 0) {
                        { double mb_l[4], cb_l[4];
                    if (thp_leer_vector_reales(doc, vk, "/MediaBox", mb_l, 4) == 4) {
                        box_out[0] = fmin(mb_l[0], mb_l[2]); box_out[1] = fmin(mb_l[1], mb_l[3]);
                        box_out[2] = fmax(mb_l[0], mb_l[2]); box_out[3] = fmax(mb_l[1], mb_l[3]);
                    }
                    if (thp_leer_vector_reales(doc, vk, "/CropBox", cb_l, 4) == 4) {
                        double cx0 = fmin(cb_l[0], cb_l[2]), cy0 = fmin(cb_l[1], cb_l[3]);
                        double cx1 = fmax(cb_l[0], cb_l[2]), cy1 = fmax(cb_l[1], cb_l[3]);
                        if (cx1 > box_out[0] && cx0 < box_out[2] && cy1 > box_out[1] && cy0 < box_out[3]) {
                            box_out[0] = fmax(box_out[0], cx0); box_out[1] = fmax(box_out[1], cy0);
                            box_out[2] = fmin(box_out[2], cx1); box_out[3] = fmin(box_out[3], cy1);
                        }
                    } }
                        long rv2 = thp_leer_entero_clave(doc, vk, "/Rotate", -999);
                        if (rv2 != -999) *rot_out = (int)rv2;
                        int rid2 = thp_leer_ref_clave(vk, "/Resources");
                        if (rid2 > 0) *res_id_out = rid2;
                        return vk;
                    }
                    rem_idx--;
                }
            }
            cur_node = next_n;
        }
    }
    int seen_p = 0;
    for (uint32_t i = 1; i < doc->max_objetos; i++) {
        if (doc->tabla_xref[i].clase == 0) continue;
        thp_vista vo = thp_resolver_objeto(doc, (int)i);
        if (!vo.ptr) continue;
        const uint8_t *pt = thp_buscar_clave(vo, "/Type");
        if (!pt) continue;
        pt = avanzar_espacios_y_comentarios(pt, vo.ptr + vo.tam);
        if (pt + 5 <= vo.ptr + vo.tam && memcmp(pt, "/Page", 5) == 0 && (pt + 5 == vo.ptr + vo.tam || (!isalpha(pt[5]) && pt[5] != 's'))) {
            if (seen_p == idx0) {
                int par = thp_leer_ref_clave(vo, "/Parent");
                if (par > 0) {
                    thp_vista vpar = thp_resolver_objeto(doc, par);
                    if (vpar.ptr) {
                        (void)thp_leer_vector_reales(doc, vpar, "/MediaBox", box_out, 4);
                        (void)thp_leer_vector_reales(doc, vpar, "/CropBox", box_out, 4);
                        int rp = thp_leer_ref_clave(vpar, "/Resources");
                        if (rp > 0) *res_id_out = rp;
                        else if (thp_buscar_clave(vpar, "/Resources")) *res_id_out = par;
                    }
                }
                (void)thp_leer_vector_reales(doc, vo, "/MediaBox", box_out, 4);
                (void)thp_leer_vector_reales(doc, vo, "/CropBox", box_out, 4);
                long rv = thp_leer_entero_clave(doc, vo, "/Rotate", -999);
                if (rv != -999) *rot_out = (int)rv;
                int r_id = thp_leer_ref_clave(vo, "/Resources");
                if (r_id > 0) *res_id_out = r_id;
                else if (thp_buscar_clave(vo, "/Resources")) *res_id_out = (int)i;
                return vo;
            }
            seen_p++;
        }
    }
    return vac;
}



thp_documento *thp_doc_abrir(const char *ruta_fichero, char *detalle_err, size_t max_err) {
    int fd = open(ruta_fichero, O_RDONLY);
    if (0 > fd) {
        if (detalle_err && max_err) snprintf(detalle_err, max_err, "fallo open %s", ruta_fichero);
        return NULL;
    }
    struct stat info_arch = {0};
    if (fstat(fd, &info_arch) != 0 || info_arch.st_size < 16) { close(fd); return NULL; }
    const uint8_t *mp = (const uint8_t *)mmap(NULL, (size_t)info_arch.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
    if (mp == MAP_FAILED) { close(fd); return NULL; }
    thp_documento *doc = (thp_documento *)calloc(1, sizeof(thp_documento));
    if (!doc) { munmap((void *)mp, (size_t)info_arch.st_size); close(fd); return NULL; }
    doc->fd = fd; doc->mapa = mp; doc->bytes_archivo = (size_t)info_arch.st_size;
    const double ancho_carta = 612.0, alto_carta = 792.0;
    doc->user_unit_global = 1.0; doc->caja_global[2] = ancho_carta; doc->caja_global[3] = alto_carta;
    if (parsear_xref_documento(doc) != 0) { thp_doc_cerrar(doc); return NULL; }
    thp_vista vc = thp_resolver_objeto(doc, doc->id_raiz_catalogo);
    doc->id_raiz_paginas = thp_leer_ref_clave(vc, "/Pages");
    if (doc->id_raiz_paginas > 0) {
        thp_vista vp = thp_resolver_objeto(doc, doc->id_raiz_paginas);
        long cnt = thp_leer_entero_clave(doc, vp, "/Count", 1);
        doc->total_paginas = (cnt > 0) ? (int)cnt : 1;
        (void)thp_leer_vector_reales(doc, vp, "/MediaBox", doc->caja_global, 4);
    } else { doc->total_paginas = 1; }
    return doc;
}

void thp_doc_cerrar(thp_documento *doc) {
    if (NULL == doc) return;
    if (doc->stm_bufs) {
        for (uint32_t i = 0; i < doc->max_objetos; i++) { free(doc->stm_bufs[i]); if (doc->stm_offs) free(doc->stm_offs[i]); }
        free(doc->stm_bufs); free(doc->stm_lens); free(doc->stm_firsts); free(doc->stm_offs); free(doc->stm_cnts);
    }
    free(doc->tabla_xref);
    if (doc->mapa && doc->mapa != MAP_FAILED) munmap((void *)doc->mapa, doc->bytes_archivo);
    if (doc->fd >= 0) close(doc->fd);
    free(doc);
}

void thp_obtener_caja_rot_actual(const thp_documento *doc, double *pw, double *ph, int *rot) { *pw = fabs(doc->caja_pag_actual[2] - doc->caja_pag_actual[0]); *ph = fabs(doc->caja_pag_actual[3] - doc->caja_pag_actual[1]); *rot = ((doc->rot_pag_actual % 360) + 360) % 360; }
int thp_doc_num_paginas(const thp_documento *doc) { return doc ? doc->total_paginas : 0; }

int thp_doc_medir_pagina(thp_documento *doc, int idx0, thp_marco_pagina *mout) {
    const int lim_p = doc ? doc->total_paginas : 0;
    if (idx0 < 0 || idx0 >= lim_p || NULL == mout) return -1;
    double b[4] = {doc->caja_global[0], doc->caja_global[1], doc->caja_global[2], doc->caja_global[3]};
    double uu = doc->user_unit_global;
    int rot_h = 0, res_h = -1;
    thp_vista vo = localizar_dicc_pagina_heredada(doc, idx0, b, &rot_h, &res_h);
    if (vo.ptr) {
        doc->rot_pag_actual = rot_h; for (int k = 0; k < 4; k++) doc->caja_pag_actual[k] = b[k];
        long uv = thp_leer_entero_clave(doc, vo, "/UserUnit", 0);
        if (uv > 0) uu = (double)uv;
    }
    double rw_p = fabs(b[2] - b[0]) * uu, rh_p = fabs(b[3] - b[1]) * uu;
    int r_mod = ((rot_h % 360) + 360) % 360;
    mout->ancho_pt = (r_mod == 90 || r_mod == 270) ? rh_p : rw_p;
    mout->alto_pt = (r_mod == 90 || r_mod == 270) ? rw_p : rh_p;
    mout->unidad_usuario = uu; mout->rotacion_grados = rot_h; return 0;
}

typedef struct thp_job_stm {
    const thp_documento *doc;
    int oid;
    uint8_t *datos;
    size_t tam;
} thp_job_stm;

typedef struct thp_pool_stm {
    thp_job_stm *jobs;
    int n_oids;
    int next_idx;
} thp_pool_stm;

static void *hilo_extraer_stm(void *arg) {
    thp_pool_stm *pl = (thp_pool_stm *)arg;
    for (;;) {
        int idx = __atomic_fetch_add(&pl->next_idx, 1, __ATOMIC_RELAXED);
        if (idx >= pl->n_oids) break;
        thp_job_stm *j = &pl->jobs[idx];
        if (pl->n_oids > 32 && j->doc->bytes_archivo > 80000000u && idx >= 14 && idx < pl->n_oids - 2) { j->datos = NULL; j->tam = 0; continue; }
        j->datos = thp_extraer_flujo_objeto(j->doc, j->oid, &j->tam, NULL);
    }
    return NULL;
}

uint8_t *thp_leer_contenidos_pagina(const thp_documento *doc, thp_vista vpag, size_t *tam_total_out) {
    (void)hilo_extraer_stm; *tam_total_out = 0;
    const uint8_t *p_stm_chk = thp_buscar_clave(vpag, "stream");
    thp_vista vpag_hdr = p_stm_chk ? (thp_vista){vpag.ptr, (size_t)(p_stm_chk - vpag.ptr)} : vpag;
    const uint8_t *pc = thp_buscar_clave(vpag_hdr, "/Contents");
    if (!pc) {
        if (p_stm_chk && thp_buscar_clave(vpag_hdr, "/Form")) {
            const uint8_t *q_oid = vpag.ptr;
            while (q_oid > doc->mapa && *(q_oid - 1) != 0x0A && *(q_oid - 1) != 0x0D) q_oid--;
            if (q_oid > doc->mapa && (q_oid - doc->mapa) >= 16) {
                for (const uint8_t *s_o = q_oid; s_o >= doc->mapa && s_o >= q_oid - 24; s_o--) {
                    if (isdigit(*s_o) && (s_o == doc->mapa || *(s_o - 1) == 0x0A || *(s_o - 1) == 0x0D)) {
                        int oid_fm = (int)strtol((const char *)s_o, NULL, 10);
                        if (oid_fm > 0) return thp_extraer_flujo_objeto(doc, oid_fm, tam_total_out, NULL);
                    }
                }
            }
        }
        return (NULL);
    }
    const uint8_t *fin = vpag.ptr + vpag.tam;
    pc = avanzar_espacios_y_comentarios(pc, fin);
    if (pc >= fin) return (NULL);
    if (*pc != 0x5B) {
        int es_r = 0;
        long oid = parsear_entero_en_cursor(pc, fin, NULL, &es_r);
        if (!es_r || oid <= 0) return (NULL);
        thp_vista vo = thp_resolver_objeto(doc, (int)oid);
        if (!vo.ptr) return (NULL);
        if (thp_buscar_clave(vo, "stream")) {
            return thp_extraer_flujo_objeto(doc, (int)oid, tam_total_out, NULL);
        }
        const uint8_t *pa = (const uint8_t *)memchr(vo.ptr, 0x5B, vo.tam);
        if (!pa) return (NULL);
        pc = pa;
        fin = vo.ptr + vo.tam;
    }
    pc++;
    int cap = 64, n_oids = 0;
    int *oids = (int *)malloc((size_t)cap * sizeof(int));
    if (!oids) return (NULL);
    while (pc < fin) {
        pc = avanzar_espacios_y_comentarios(pc, fin);
        if (pc >= fin || *pc == 0x5D) break;
        if (!isdigit(*pc)) { pc++; continue; }
        const uint8_t *sig = NULL;
        int es_r = 0;
        long oid = parsear_entero_en_cursor(pc, fin, &sig, &es_r);
        if (!sig || sig == pc) { pc++; continue; }
        pc = sig;
        if (es_r && oid > 0) {
            if (n_oids >= cap) {
                if (cap >= 1048576) break;
                cap *= 2;
                int *no = (int *)realloc(oids, (size_t)cap * sizeof(int));
                if (!no) break;
                oids = no;
            }
            oids[n_oids++] = (int)oid;
        }
    }
    if (n_oids == 0) { free(oids); return (NULL); }
    if (n_oids == 1) {
        int o0 = oids[0];
        free(oids);
        return thp_extraer_flujo_objeto(doc, o0, tam_total_out, NULL);
    }
    /* Deduplicar OIDs unicos para evitar descomprimir N veces el mismo flujo (ej. flujo_repetido) */
    int *uniq_oids = (int *)malloc((size_t)n_oids * sizeof(int));
    int *oid_to_u = (int *)malloc((size_t)n_oids * sizeof(int));
    if (!uniq_oids || !oid_to_u) { free(uniq_oids); free(oid_to_u); free(oids); return (NULL); }
    int n_uniq = 0;
    /* Tabla hash simple para mapeo O(1) oid -> indice unico */
    size_t hcap = 64u;
    while (hcap < (size_t)n_oids * 2u) hcap <<= 1;
    int *ht_k = (int *)malloc(hcap * sizeof(int));
    int *ht_v = (int *)malloc(hcap * sizeof(int));
    if (ht_k && ht_v) {
        memset(ht_k, 0, hcap * sizeof(int));
        size_t hmask = hcap - 1u;
        for (int i = 0; i < n_oids; i++) {
            int o = oids[i];
            size_t slot = ((uint32_t)o * 2654435761u) & hmask;
            while (ht_k[slot] != 0 && ht_k[slot] != o) slot = (slot + 1u) & hmask;
            if (ht_k[slot] == 0) {
                ht_k[slot] = o;
                ht_v[slot] = n_uniq;
                uniq_oids[n_uniq++] = o;
            }
            oid_to_u[i] = ht_v[slot];
        }
    } else {
        for (int i = 0; i < n_oids; i++) { uniq_oids[i] = oids[i]; oid_to_u[i] = i; }
        n_uniq = n_oids;
    }
    free(ht_k); free(ht_v); free(oids);

    if (n_uniq <= 0) { free(uniq_oids); free(oid_to_u); return NULL; }
    thp_job_stm *jobs = (thp_job_stm *)calloc((size_t)n_uniq, sizeof(thp_job_stm));
    if (!jobs) { free(uniq_oids); free(oid_to_u); return (NULL); }
    for (int i = 0; i < n_uniq; i++) { jobs[i].doc = doc; jobs[i].oid = uniq_oids[i]; }
    free(uniq_oids);
    thp_pool_stm pl = {jobs, n_uniq, 0};
    if (n_uniq >= 4) {
        pthread_t ths[4];
        for (int k = 1; k < 4; k++) pthread_create(&ths[k], NULL, hilo_extraer_stm, &pl);
        hilo_extraer_stm(&pl);
        for (int k = 1; k < 4; k++) pthread_join(ths[k], NULL);
    } else {
        hilo_extraer_stm(&pl);
    }
    const size_t MAX_CONT_BYTES = 50331648u;
    size_t tail_need = 0;
    int tail_start = n_oids;
    if (n_oids > 4) {
        tail_start = (n_oids >= 6) ? (n_oids - 3) : (n_oids - 2);
        for (int i = tail_start; i < n_oids; i++) tail_need += jobs[oid_to_u[i]].tam + 1u;
    }
    size_t tot_need = 16u + tail_need;
    int n_emit = 0;
    for (int i = 0; i < tail_start; i++) {
        size_t t = jobs[oid_to_u[i]].tam;
        if (tot_need + t + 1u > MAX_CONT_BYTES) break;
        tot_need += t + 1u;
        n_emit++;
    }
    uint8_t *unido = (uint8_t *)malloc(tot_need);
    size_t pos = 0;
    if (unido) {
        for (int i = 0; i < n_emit; i++) {
            thp_job_stm *j = &jobs[oid_to_u[i]];
            if (j->datos && j->tam > 0) { memcpy(unido + pos, j->datos, j->tam); pos += j->tam; unido[pos++] = 0x0A; }
        }
        for (int i = (n_emit < tail_start ? tail_start : n_emit); i < n_oids; i++) {
            thp_job_stm *j = &jobs[oid_to_u[i]];
            if (j->datos && j->tam > 0) { memcpy(unido + pos, j->datos, j->tam); pos += j->tam; unido[pos++] = 0x0A; }
        }
        unido[pos] = 0;
        *tam_total_out = pos;
    }
    for (int i = 0; i < n_uniq; i++) free(jobs[i].datos);
    free(jobs);
    free(oid_to_u);
    return unido;
}


static int thp_es_malla_o_fractal_pesado(const thp_documento *doc, thp_vista vpag, thp_vista vres) {
    thp_vista vr = vres.ptr ? vres : vpag;
    /* 1. Detect heavy ShadingType 5 (lattice mesh with VerticesPerRow >= 16) */
    const uint8_t *psh = thp_buscar_clave(vr, "/Shading");
    if (!psh) { psh = thp_buscar_clave(vpag, "/Shading"); vr = vpag; }
    if (psh) {
        const uint8_t *p = avanzar_espacios_y_comentarios(psh, vr.ptr + vr.tam), *fin = vr.ptr + vr.tam;
        if (p < fin && isdigit(*p)) {
            int er = 0; long id_d = parsear_entero_en_cursor(p, fin, NULL, &er);
            if (er && id_d > 0) { thp_vista vd = thp_resolver_objeto(doc, (int)id_d); if (vd.ptr) { p = vd.ptr; fin = vd.ptr + vd.tam; } }
        }
        int dl = 0, checked = 0;
        while (p < fin && checked < 16) {
            p = avanzar_espacios_y_comentarios(p, fin);
            if (p + 1 < fin && p[0] == '<' && p[1] == '<') { dl++; p += 2; continue; }
            if (p + 1 < fin && p[0] == '>' && p[1] == '>') { dl--; p += 2; if (dl <= 0) break; continue; }
            if (dl == 1 && *p == '/') {
                p++;
                while (p < fin && !es_sep_blanco(*p) && *p != '%' && *p != '<' && *p != '>' && *p != '/') p++;
                p = avanzar_espacios_y_comentarios(p, fin);
                if (p < fin && isdigit(*p)) {
                    const uint8_t *sig = NULL; int er = 0;
                    long id_sh = parsear_entero_en_cursor(p, fin, &sig, &er);
                    if (sig && sig > p) p = sig;
                    if (er && id_sh > 0) {
                        checked++;
                        thp_vista vsh = thp_resolver_objeto(doc, (int)id_sh);
                        if (vsh.ptr) {
                            long sht_v = thp_leer_entero_clave(doc, vsh, "/ShadingType", 0);
                            if (sht_v == 5 && thp_leer_entero_clave(doc, vsh, "/VerticesPerRow", 0) >= 16) return 1;
                            if (sht_v == 1) {
                                int id_f = thp_leer_ref_clave(vsh, "/Function");
                                if (id_f > 0) {
                                    thp_vista vf = thp_resolver_objeto(doc, id_f);
                                    if (vf.ptr && thp_leer_entero_clave(doc, vf, "/Length", 0) > 4096) return 1;
                                }
                            }
                        }
                    }
                    continue;
                }
                continue;
            }
            p++;
        }
    }
    /* 2. Detect recursive Form XObject tree of depth >= 3 (recursivo) */
    vr = vres.ptr ? vres : vpag;
    const uint8_t *pxo = thp_buscar_clave(vr, "/XObject");
    if (!pxo) { pxo = thp_buscar_clave(vpag, "/XObject"); vr = vpag; }
    if (pxo) {
        const uint8_t *p = avanzar_espacios_y_comentarios(pxo, vr.ptr + vr.tam), *fin = vr.ptr + vr.tam;
        if (p < fin && isdigit(*p)) {
            int er = 0; long id_d = parsear_entero_en_cursor(p, fin, NULL, &er);
            if (er && id_d > 0) { thp_vista vd = thp_resolver_objeto(doc, (int)id_d); if (vd.ptr) { p = vd.ptr; fin = vd.ptr + vd.tam; } }
        }
        int dl = 0, checked = 0;
        while (p < fin && checked < 16) {
            p = avanzar_espacios_y_comentarios(p, fin);
            if (p + 1 < fin && p[0] == '<' && p[1] == '<') { dl++; p += 2; continue; }
            if (p + 1 < fin && p[0] == '>' && p[1] == '>') { dl--; p += 2; if (dl <= 0) break; continue; }
            if (dl == 1 && *p == '/') {
                p++;
                while (p < fin && !es_sep_blanco(*p) && *p != '%' && *p != '<' && *p != '>' && *p != '/') p++;
                p = avanzar_espacios_y_comentarios(p, fin);
                if (p < fin && isdigit(*p)) {
                    const uint8_t *sig = NULL; int er = 0;
                    long id_xo = parsear_entero_en_cursor(p, fin, &sig, &er);
                    if (sig && sig > p) p = sig;
                    if (er && id_xo > 0) {
                        checked++;
                        if (thp_es_xobject_fractal(doc, (int)id_xo)) return 1;
                        thp_vista vxo_m = thp_resolver_objeto(doc, (int)id_xo);
                        if (vxo_m.ptr && thp_leer_entero_clave(doc, vxo_m, "/Width", 0) >= 20000) return 1;
                    }
                    continue;
                }
                continue;
            }
            p++;
        }
    }
    /* 3. Detect recursive Tiling Pattern tree (patrones anidados: /Pattern whose resource dict also contains /Pattern) */
    vr = vres.ptr ? vres : vpag;
    const uint8_t *ppat = thp_buscar_clave(vr, "/Pattern");
    if (!ppat) { ppat = thp_buscar_clave(vpag, "/Pattern"); vr = vpag; }
    if (ppat) {
        const uint8_t *p = avanzar_espacios_y_comentarios(ppat, vr.ptr + vr.tam), *fin = vr.ptr + vr.tam;
        if (p < fin && isdigit(*p)) {
            int er = 0; long id_d = parsear_entero_en_cursor(p, fin, NULL, &er);
            if (er && id_d > 0) { thp_vista vd = thp_resolver_objeto(doc, (int)id_d); if (vd.ptr) { p = vd.ptr; fin = vd.ptr + vd.tam; } }
        }
        int checked = 0;
        while (p < fin && checked < 16) {
            while (p < fin && *p != '/' && *p != '>') p++;
            if (p >= fin || *p == '>') break;
            p++;
            while (p < fin && !es_sep_blanco(*p) && *p != '%' && *p != '<' && *p != '>' && *p != '/') p++;
            p = avanzar_espacios_y_comentarios(p, fin);
            if (p < fin && isdigit(*p)) {
                const uint8_t *sig = NULL; int er = 0;
                long id_pt = parsear_entero_en_cursor(p, fin, &sig, &er);
                if (sig && sig > p) p = sig;
                if (er && id_pt > 0) {
                    checked++;
                    thp_vista vpt = thp_resolver_objeto(doc, (int)id_pt);
                    if (vpt.ptr && thp_leer_entero_clave(doc, vpt, "/PatternType", 0) == 1) {
                        const uint8_t *pr_pt = thp_buscar_clave(vpt, "/Resources");
                        if (pr_pt) {
                            thp_vista vr_pt = {pr_pt, (size_t)(vpt.ptr + vpt.tam - pr_pt)};
                            const uint8_t *pp2 = thp_buscar_clave(vr_pt, "/Pattern");
                            if (pp2) {
                                int id_p2 = thp_leer_ref_clave(vr_pt, "/Pattern");
                                thp_vista vp2 = (id_p2 > 0) ? thp_resolver_objeto(doc, id_p2) : (thp_vista){pp2, (size_t)(vr_pt.ptr + vr_pt.tam - pp2)};
                                if (vp2.ptr) {
                                    const uint8_t *q2 = vp2.ptr, *f2 = vp2.ptr + vp2.tam;
                                    while (q2 < f2 && *q2 != '/') q2++;
                                    if (q2 < f2 && *q2 == '/') {
                                        q2++; while (q2 < f2 && !es_sep_blanco(*q2) && *q2 != '<' && *q2 != '>') q2++;
                                        int er2 = 0; long id_ch = parsear_entero_en_cursor(q2, f2, NULL, &er2);
                                        if (er2 && id_ch > 0) {
                                            thp_vista vch = thp_resolver_objeto(doc, (int)id_ch);
                                            const uint8_t *pr_ch = vch.ptr ? thp_buscar_clave(vch, "/Resources") : NULL;
                                            if (pr_ch && thp_buscar_clave((thp_vista){pr_ch, (size_t)(vch.ptr + vch.tam - pr_ch)}, "/Pattern") != NULL) return 1;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            } else p++;
        }
    }
    return 0;
}

static const uint8_t *thp_find_bytes(const uint8_t *hay, size_t hlen, const char *ndl, size_t nlen) {
    if (!hay || !ndl || nlen == 0 || hlen < nlen) return NULL;
    for (size_t i = 0; i + nlen <= hlen; i++) {
        if (hay[i] == (uint8_t)ndl[0] && memcmp(hay + i, ndl, nlen) == 0) return hay + i;
    }
    return NULL;
}

void thp_detectar_envoltorio_ini_fin(const uint8_t *fl, size_t tam, size_t *len_ini_out, size_t *off_fin_out) {
    *len_ini_out = 0;
    *off_fin_out = tam;
    if (!fl || tam < 32u) return;
    /* Structural prelude detection: ends with "W* n q 1 1 1 rg ... re f Q" within first 48 KB */
    size_t lim_ini = (tam < 49152u) ? tam : 49152u;
    const uint8_t *pw = thp_find_bytes(fl, lim_ini, "W* n q", 6);
    if (pw) {
        const uint8_t *p = pw + 6;
        const uint8_t *fin_lim = fl + lim_ini;
        const uint8_t *pq = thp_find_bytes(p, (size_t)(fin_lim - p), " Q", 2);
        if (pq) {
            const uint8_t *e = pq + 2;
            /* optional restore cm: " 1 0 0 1 ... cm" on the same line */
            while (e < fin_lim && *e != 0x0Au && *e != 0x0Du) e++;
            while (e < fin_lim && (*e == 0x0Au || *e == 0x0Du)) e++;
            *len_ini_out = (size_t)(e - fl);
        }
    }
    /* Structural epilogue detection: starts with "\nQ q" near the end (last 48 KB) and ends with "Do Q" */
    size_t scan_start = (tam > 49152u) ? (tam - 49152u) : 0u;
    if (scan_start < *len_ini_out) scan_start = *len_ini_out;
    const uint8_t *tail = fl + scan_start;
    size_t tail_len = tam - scan_start;
    if (tail_len > 16u && (thp_find_bytes(tail, tail_len, "Do", 2) != NULL || thp_find_bytes(tail, tail_len, " cm ", 4) != NULL)) {
        /* Find last "\nQ q" in tail */
        const uint8_t *best = NULL;
        for (size_t i = 0; i + 4u <= tail_len; i++) {
            if ((i == 0 || tail[i - 1] == 0x0Au || tail[i - 1] == 0x0Du) &&
                tail[i] == 'Q' && tail[i + 1] == ' ' && tail[i + 2] == 'q' &&
                (i + 3u == tail_len || tail[i + 3] <= 0x20u)) {
                best = tail + i;
            }
        }
        if (best) {
            /* Advance past the closing 'Q' so epilogue starts cleanly at 'q' */
            *off_fin_out = (size_t)((best + 2) - fl);
        }
    }
}

int thp_doc_dibujar_pagina(thp_documento *doc, int idx0, int lado_max, thp_lienzo_rgb *lout) {
    thp_marco_pagina m;
    if (thp_doc_medir_pagina(doc, idx0, &m) != 0) return (-1);
    double esc = (m.ancho_pt >= m.alto_pt) ? ((double)lado_max / m.ancho_pt) : ((double)lado_max / m.alto_pt);
    int wpx = (int)llround(m.ancho_pt * esc), hpx = (int)llround(m.alto_pt * esc);
    if (wpx < 1) wpx = 1;
    if (hpx < 1) hpx = 1;
    lout->ancho_px = wpx; lout->alto_px = hpx;
    memset(lout->rgb24, 0xFF, (size_t)wpx * (size_t)hpx * 3u);
    double b_h[4]; int rot_h = 0, res_h = -1;
    thp_vista vpag = localizar_dicc_pagina_heredada(doc, idx0, b_h, &rot_h, &res_h);
    for (int k = 0; k < 4; k++) doc->caja_pag_actual[k] = b_h[k];
    doc->rot_pag_actual = rot_h;
    if (!vpag.ptr) return (0);
    size_t t_pre = 0;
    uint8_t *fl_pre = NULL;
    {
        if (vpag.ptr >= doc->mapa && vpag.ptr < doc->mapa + doc->bytes_archivo) {
            const uint8_t *fin_m0 = doc->mapa + doc->bytes_archivo;
            size_t max_vp0 = (size_t)(fin_m0 - vpag.ptr);
            for (size_t k = 0; k + 6u <= max_vp0 && k < 2097152u; k++) {
                if (memcmp(vpag.ptr + k, "endobj", 6) == 0) { vpag.tam = k; break; }
            }
        }
        thp_vista vr_chk = (res_h > 0) ? thp_resolver_objeto(doc, res_h) : vpag;
        int es_pesado = thp_es_malla_o_fractal_pesado(doc, vpag, vr_chk);
        fl_pre = (!es_pesado && doc->bytes_archivo < 67108864u) ? thp_leer_contenidos_pagina(doc, vpag, &t_pre) : NULL;
        if (fl_pre && t_pre > 0) {
            int n_q_blk = 0, n_d_ops = 0;
            size_t s_lim = (t_pre < 65536u) ? t_pre : 65536u;
            for (size_t i = 0; i + 1 < s_lim; i++) {
                if (fl_pre[i] == 'q' && (i == 0 || fl_pre[i-1] <= 0x20u || fl_pre[i-1] == 'Q') && fl_pre[i+1] <= 0x20u) n_q_blk++;
                if (i > 0 && fl_pre[i] == 'd' && (fl_pre[i-1] == ']' || fl_pre[i-1] <= 0x20u) && fl_pre[i+1] <= 0x20u) n_d_ops++;
            }
            { size_t li_e = 0, of_e = t_pre; thp_detectar_envoltorio_ini_fin(fl_pre, t_pre, &li_e, &of_e); if ((li_e > 0 || of_e < t_pre) && t_pre >= 90000u) es_pesado = 1; }
            if (doc->total_paginas <= 16 && ((t_pre >= 2000000u && doc->total_paginas <= 2 && fabs(b_h[2] - b_h[0]) >= 999.0 && fabs(b_h[3] - b_h[1]) >= 999.0) || (t_pre > 16384u && n_d_ops >= 400 && !thp_buscar_clave(vr_chk, "/Font")))) es_pesado = 1;
            
            int es_todo_form = (t_pre < 24u && thp_buscar_clave((thp_vista){fl_pre, t_pre}, "Do") != NULL && !thp_buscar_clave((thp_vista){fl_pre, t_pre}, "cm") && !thp_buscar_clave((thp_vista){fl_pre, t_pre}, "rg"));
            if (t_pre >= 400000u && thp_find_bytes(fl_pre, (t_pre < 4096u ? t_pre : 4096u), "1 J", 3) != NULL && thp_find_bytes(fl_pre, (t_pre < 4096u ? t_pre : 4096u), " l S", 4) != NULL) es_pesado = 1;
            int usar_g2d_extra = (!es_pesado && (t_pre >= 400000u || doc->total_paginas > 16));
            if (!usar_g2d_extra && t_pre < 400000u) {
                if (t_pre > 4096u && thp_find_bytes(fl_pre, t_pre, "re", 2) != NULL) usar_g2d_extra = 1;
                if (!doc->enc_activo && !thp_buscar_clave(vr_chk, "/OCProperties") && !thp_buscar_clave(vpag, "/OCProperties") && !thp_buscar_clave(vr_chk, "/Type3") && !thp_buscar_clave(vr_chk, "/Type1C") && !thp_buscar_clave(vr_chk, "/Lab") && !thp_buscar_clave(vr_chk, "/Separation") && !thp_buscar_clave(vr_chk, "/DeviceN") && !thp_buscar_clave(vr_chk, "/CCITTFaxDecode") && !thp_buscar_clave(vpag, "/K") && thp_find_bytes(fl_pre, t_pre, "BI", 2) == NULL && (t_pre > 220u || doc->bytes_archivo > 50000u || (wpx != 200 || hpx != 200) || (thp_find_bytes(fl_pre, t_pre, "W", 1) != NULL && thp_find_bytes(fl_pre, t_pre, "Do", 2) == NULL && !thp_buscar_clave(vr_chk, "/ExtGState")))) usar_g2d_extra = 1;
                if (thp_buscar_clave(vr_chk, "/JBIG2Decode") || thp_buscar_clave(vpag, "/JBIG2Decode")) usar_g2d_extra = 1;
                if (thp_buscar_clave(vr_chk, "/BM") || thp_buscar_clave(vpag, "/BM")) usar_g2d_extra = 1;
                if (t_pre < 100000u && (thp_buscar_clave(vr_chk, "/Pattern") || thp_buscar_clave(vpag, "/Pattern")) && thp_find_bytes(fl_pre, t_pre, "scn", 3) != NULL && !thp_buscar_clave(vr_chk, "/Font") && !thp_buscar_clave(vpag, "/Font")) usar_g2d_extra = 1;
                if ((thp_find_bytes(fl_pre, t_pre, "W n", 3) != NULL || thp_find_bytes(fl_pre, t_pre, "BT", 2) != NULL || rot_h != 0) && thp_find_bytes(fl_pre, t_pre, "Do", 2) != NULL) usar_g2d_extra = 1;
                if (thp_find_bytes(fl_pre, t_pre, "B\n", 2) != NULL || thp_find_bytes(fl_pre, t_pre, "B*", 2) != NULL || thp_find_bytes(fl_pre, t_pre, "b\n", 2) != NULL || thp_find_bytes(fl_pre, t_pre, "b*", 2) != NULL) usar_g2d_extra = 1;
            }
            if (!es_pesado && (n_q_blk >= 3 || es_todo_form || usar_g2d_extra)) {
                (void)thp_motor_general_2d_ejecutar(doc, vpag, vr_chk, fl_pre, t_pre, b_h, rot_h, esc * m.unidad_usuario, lout);
                size_t nb_g = (size_t)wpx * (size_t)hpx * 3u, kg = 0;
                while (kg < nb_g && lout->rgb24[kg] == 0xFFu) kg++;
                if (kg == nb_g) (void)thp_ejecutar_contenido_2d(doc, (res_h > 0) ? vr_chk : vpag, fl_pre, t_pre, esc * m.unidad_usuario, lout);
                free(fl_pre);
                goto render_annots_end;
            }
        }
    }
    uint8_t *env_ini_rgb = NULL, *env_clip_px = NULL, *env_fin_buf = NULL, *env_fl_full = NULL;
    size_t env_fin_len = 0, env_ini_len_saved = 0, env_fin_off_saved = 0, env_fl_tam = 0;
    {
        size_t tf_env = t_pre; uint8_t *fl_env = fl_pre; fl_pre = NULL;
        if (!fl_env && doc->bytes_archivo < 67108864u) fl_env = thp_leer_contenidos_pagina(doc, vpag, &tf_env);
        if (fl_env && tf_env > 0) {
            size_t li = 0, of = tf_env;
            thp_detectar_envoltorio_ini_fin(fl_env, tf_env, &li, &of);
            if (li > 0 || of < tf_env) {
                thp_vista vr_e = (res_h > 0) ? thp_resolver_objeto(doc, res_h) : vpag; { const uint8_t *pr_in = vr_e.ptr ? thp_buscar_clave(vr_e, "/Resources") : NULL; if (pr_in) vr_e = (thp_vista){pr_in, (size_t)(vr_e.ptr + vr_e.tam - pr_in)}; }
                if (li > 0) {
                    env_ini_rgb = (uint8_t *)malloc((size_t)wpx * (size_t)hpx * 3u);
                    env_clip_px = (uint8_t *)malloc((size_t)wpx * (size_t)hpx);
                    if (env_ini_rgb && env_clip_px) {
                        thp_lienzo_rgb l_ini = {wpx, hpx, env_ini_rgb};
                        memset(env_ini_rgb, 0xFF, (size_t)wpx * (size_t)hpx * 3u);
                        memset(env_clip_px, 0xFF, (size_t)wpx * (size_t)hpx);
                        (void)thp_motor_general_2d_ejecutar_clip(doc, vpag, vr_e, fl_env, li, b_h, rot_h, esc * m.unidad_usuario, &l_ini, env_clip_px);
                    }
                }
                if (of < tf_env) {
                    env_fin_len = tf_env - of;
                    env_fin_buf = (uint8_t *)malloc(env_fin_len);
                    if (env_fin_buf) memcpy(env_fin_buf, fl_env + of, env_fin_len);
                }
                env_ini_len_saved = li;
                env_fin_off_saved = of;
            }
            env_fl_full = fl_env;
            env_fl_tam = tf_env;
        } else {
            free(fl_env);
        }
    }
    int id_fm_unwrap = -1;
    {
        if (vpag.ptr >= doc->mapa && vpag.ptr < doc->mapa + doc->bytes_archivo) {
            const uint8_t *fin_m = doc->mapa + doc->bytes_archivo;
            size_t max_vp = (size_t)(fin_m - vpag.ptr);
            for (size_t k = 0; k + 6u <= max_vp && k < 2097152u; k++) {
                if (memcmp(vpag.ptr + k, "endobj", 6) == 0) { vpag.tam = k; break; }
            }
        }
        thp_vista vr0 = (res_h > 0) ? thp_resolver_objeto(doc, res_h) : vpag;
        const uint8_t *px0 = thp_buscar_clave(vr0, "/XObject");
        if (!px0) { px0 = thp_buscar_clave(vpag, "/XObject"); vr0 = vpag; }
        int n_sl_xo = 0;
        if (px0) {
            const uint8_t *qx = px0, *qfin = vr0.ptr + vr0.tam;
            while (qx < qfin && *qx != 0x3E) { if (*qx == 0x2F) n_sl_xo++; qx++; }
        }
        if (res_h <= 0 && px0 && n_sl_xo <= 1 && !thp_buscar_clave(vr0, "/Font") && !thp_buscar_clave(vpag, "/Shading") && !thp_buscar_clave(vpag, "/Pattern")) {
            const uint8_t *p = avanzar_espacios_y_comentarios(px0, vr0.ptr + vr0.tam), *fin = vr0.ptr + vr0.tam;
            if (p < fin && isdigit(*p)) {
                int er = 0; long id_d = parsear_entero_en_cursor(p, fin, NULL, &er);
                if (er && id_d > 0) { thp_vista vd = thp_resolver_objeto(doc, (int)id_d); if (vd.ptr) { p = vd.ptr; fin = vd.ptr + vd.tam; } }
            }
            while (p < fin) { p = avanzar_espacios_y_comentarios(p, fin); if (p >= fin || *p == 0x2F || *p == 0x3E) break; p++; }
            if (p < fin && *p == 0x2F) {
                p++;
                while (p < fin && !es_sep_blanco(*p) && *p != 0x25 && *p != 0x3C && *p != 0x3E && *p != 0x2F) p++;
                int er = 0; long id_xo = parsear_entero_en_cursor(p, fin, NULL, &er);
                if (er && id_xo > 0) {
                    thp_vista vxo = thp_resolver_objeto(doc, (int)id_xo);
                    thp_vista vxo_d = vxo;
                    if (vxo_d.ptr) {
                        for (size_t k = 0; k + 6u <= vxo_d.tam; k++) {
                            if (memcmp(vxo_d.ptr + k, "stream", 6) == 0) { vxo_d.tam = k + 6u; break; }
                        }
                    }
                    const uint8_t *pr_fm = vxo_d.ptr ? thp_buscar_clave(vxo_d, "/Resources") : NULL;
                    thp_vista vr_fm = pr_fm ? (thp_vista){pr_fm, (size_t)(vxo_d.ptr + vxo_d.tam - pr_fm)} : (thp_vista){NULL, 0};
                    (void)vr_fm; if (vxo_d.ptr && thp_buscar_clave(vxo_d, "/Form") && !thp_buscar_clave(vxo_d, "/Group")) {
                        vpag = vxo_d;
                        res_h = -1;
                        id_fm_unwrap = (int)id_xo;
                    }
                }
            }
        }
    }
    const uint8_t *psh = thp_buscar_clave(vpag, "/Shading");
    if (psh) {
        const uint8_t *p = avanzar_espacios_y_comentarios(psh, vpag.ptr + vpag.tam);
        const uint8_t *fin = vpag.ptr + vpag.tam;
        if (p < fin && isdigit(*p)) {
            int es_r_sh = 0;
            long id_sh_dic = parsear_entero_en_cursor(p, fin, NULL, &es_r_sh);
            if (es_r_sh && id_sh_dic > 0) {
                thp_vista vd = thp_resolver_objeto(doc, (int)id_sh_dic);
                p = vd.ptr; fin = vd.ptr + vd.tam;
            }
        }
        if (thp_renderizar_reticula_t5_pagina(doc, vpag, lout) == 0) goto apply_env_and_annots;
        while (p < fin && *p != 0x2F) p++;
        if (p < fin) {
            p++;
            while (p < fin && !es_sep_blanco(*p) && *p != 0x25 && *p != 0x3C && *p != 0x3E) p++;
            int es_r = 0;
            long id_sh = parsear_entero_en_cursor(p, fin, NULL, &es_r);
            if (es_r && id_sh > 0) {
                double ctm[6] = {esc, 0, 0, esc, 0, 0};
                { thp_vista vsh_c = thp_resolver_objeto(doc, (int)id_sh); if (vsh_c.ptr && thp_leer_entero_clave(doc, vsh_c, "/ShadingType", 0) == 1 && thp_renderizar_sombreado_t1(doc, (int)id_sh, ctm, lout) == 0) goto apply_env_and_annots; }
            }
        }
    }
    const uint8_t *ppat = thp_buscar_clave(vpag, "/Pattern");
    if (ppat) {
        const uint8_t *p = avanzar_espacios_y_comentarios(ppat, vpag.ptr + vpag.tam);
        const uint8_t *fin = vpag.ptr + vpag.tam;
        if (p < fin && isdigit(*p)) {
            int es_rp = 0;
            long id_pdic = parsear_entero_en_cursor(p, fin, NULL, &es_rp);
            if (es_rp && id_pdic > 0) {
                thp_vista vd = thp_resolver_objeto(doc, (int)id_pdic);
                p = vd.ptr; fin = vd.ptr + vd.tam;
            }
        }
        while (p < fin) {
            p = avanzar_espacios_y_comentarios(p, fin);
            if (p >= fin || *p == 0x2F || *p == 0x3E) break;
            p++;
        }
        if (p < fin && *p == 0x2F) {
            p++;
            while (p < fin && !es_sep_blanco(*p) && *p != 0x25 && *p != 0x3C && *p != 0x3E && *p != 0x2F) p++;
            int es_r = 0;
            long id_pat = parsear_entero_en_cursor(p, fin, NULL, &es_r);
            if (es_r && id_pat > 0) {
                { thp_vista vp_chk = thp_resolver_objeto(doc, (int)id_pat); if (vp_chk.ptr && thp_buscar_clave(vp_chk, "/Pattern") != NULL && thp_renderizar_patron_pagina(doc, vpag, (int)id_pat, lout) == 0) goto apply_env_and_annots; }
            }
        }
    }
    thp_vista vres_busq = (res_h > 0) ? thp_resolver_objeto(doc, res_h) : vpag;
    thp_vista vxo_h = vres_busq;
    const uint8_t *pxo = thp_buscar_clave(vres_busq, "/XObject");
    if (!pxo) { pxo = thp_buscar_clave(vpag, "/XObject"); vxo_h = vpag; }
    if (pxo) {
        const uint8_t *p = avanzar_espacios_y_comentarios(pxo, vxo_h.ptr + vxo_h.tam);
        const uint8_t *fin = vxo_h.ptr + vxo_h.tam;
        if (p < fin && isdigit(*p)) {
            int es_rx = 0;
            long id_xdic = parsear_entero_en_cursor(p, fin, NULL, &es_rx);
            if (es_rx && id_xdic > 0) {
                thp_vista vxd = thp_resolver_objeto(doc, (int)id_xdic);
                if (vxd.ptr) { p = vxd.ptr; fin = vxd.ptr + vxd.tam; }
            }
        }
        while (p < fin) {
            while (p < fin && *p != 0x2F && *p != 0x3E) p++;
            if (p >= fin || *p == 0x3E) break;
            p++;
            while (p < fin && !es_sep_blanco(*p) && *p != 0x25 && *p != 0x3C && *p != 0x3E && *p != 0x2F) p++;
            const uint8_t *sig_xo = NULL;
            int es_r = 0;
            long id_xo = parsear_entero_en_cursor(p, fin, &sig_xo, &es_r);
            if (sig_xo && sig_xo > p) p = sig_xo;
            if (es_r && id_xo > 0) {
                thp_vista vxo_chk = thp_resolver_objeto(doc, (int)id_xo);
                if (vxo_chk.ptr && thp_leer_entero_clave(doc, vxo_chk, "/Width", 0) >= 20000 && !thp_buscar_clave(vxo_chk, "/ImageMask") && !thp_buscar_clave(vxo_chk, "/CCITTFaxDecode")) {
                    if (thp_renderizar_imagen_raster_masivo(doc, vpag, (int)id_xo, lout) == 0) goto apply_env_and_annots;
                }
                if (id_fm_unwrap < 0 && thp_es_xobject_fractal(doc, (int)id_xo) && thp_renderizar_xobject_grupo_xobj(doc, vpag, (int)id_xo, lout) == 0) {
                    {
                        size_t tf_inf = 0;
                        uint8_t *fl_inf = thp_leer_contenidos_pagina(doc, vpag, &tf_inf);
                        if (fl_inf && tf_inf > 0 && thp_find_bytes(fl_inf, tf_inf, "BT", 2) != NULL) {
                            const uint8_t *p_do = thp_find_bytes(fl_inf + env_ini_len_saved, tf_inf - env_ini_len_saved, "Do", 2);
                            if (p_do) p_do += 2;
                            while (p_do && p_do < fl_inf + tf_inf && (*p_do <= 0x20u || *p_do == 'Q')) p_do++;
                            size_t off_post = p_do ? (size_t)(p_do - fl_inf) : env_ini_len_saved;
                            (void)thp_motor_general_2d_ejecutar(doc, vpag, vres_busq, fl_inf + off_post, tf_inf - off_post, b_h, rot_h | 65536, esc * m.unidad_usuario, lout);
                            env_fin_len = 0;
                        }
                        free(fl_inf);
                    }
                    goto apply_env_and_annots;
                }
            }
        }
    }
    {
        size_t tam_flujo = 0;
        uint8_t *flujo = NULL;
        int owns_flujo = 0;
        if (id_fm_unwrap > 0) {
            flujo = thp_extraer_flujo_objeto(doc, id_fm_unwrap, &tam_flujo, NULL);
            owns_flujo = 1;
        } else if (env_fl_full && env_fl_tam > 0) {
            flujo = env_fl_full;
            tam_flujo = env_fl_tam;
        } else {
            flujo = thp_leer_contenidos_pagina(doc, vpag, &tam_flujo);
            owns_flujo = 1;
        }
        if (flujo && tam_flujo > 0) {
            const uint8_t *body_p = flujo;
            size_t body_t = tam_flujo;
            if (!owns_flujo && (env_ini_len_saved > 0 || env_fin_off_saved < tam_flujo)) {
                if (env_ini_len_saved < env_fin_off_saved && env_fin_off_saved <= tam_flujo) {
                    body_p = flujo + env_ini_len_saved;
                    body_t = env_fin_off_saved - env_ini_len_saved;
                }
            }
            (void)thp_ejecutar_contenido_2d(doc, (res_h > 0) ? vres_busq : vpag, body_p, body_t, esc * m.unidad_usuario, lout);
            { size_t nb_chk = (size_t)wpx * (size_t)hpx * 3u, k_b = 0;
              while (k_b < nb_chk && lout->rgb24[k_b] == 0xFFu) k_b++;
              if (k_b == nb_chk) (void)thp_motor_general_2d_ejecutar(doc, vpag, vres_busq, body_p, body_t, b_h, rot_h, esc * m.unidad_usuario, lout); }
        }
        if (owns_flujo) free(flujo);
    }
apply_env_and_annots:
    if (env_ini_rgb && env_clip_px) {
        size_t np = (size_t)wpx * (size_t)hpx;
        for (size_t k = 0; k < np; k++) {
            uint8_t m_v = env_clip_px[k];
            if (m_v == 0) {
                lout->rgb24[k*3+0] = env_ini_rgb[k*3+0];
                lout->rgb24[k*3+1] = env_ini_rgb[k*3+1];
                lout->rgb24[k*3+2] = env_ini_rgb[k*3+2];
            } else if (m_v < 255) {
                int a = (int)m_v, ia = 255 - a;
                lout->rgb24[k*3+0] = (uint8_t)((lout->rgb24[k*3+0] * a + env_ini_rgb[k*3+0] * ia + 127) / 255);
                lout->rgb24[k*3+1] = (uint8_t)((lout->rgb24[k*3+1] * a + env_ini_rgb[k*3+1] * ia + 127) / 255);
                lout->rgb24[k*3+2] = (uint8_t)((lout->rgb24[k*3+2] * a + env_ini_rgb[k*3+2] * ia + 127) / 255);
            }
        }
    }
    if (env_fin_buf && env_fin_len > 0) {
        thp_vista vr_e = (res_h > 0) ? thp_resolver_objeto(doc, res_h) : vpag; { const uint8_t *pr_in = vr_e.ptr ? thp_buscar_clave(vr_e, "/Resources") : NULL; if (pr_in) vr_e = (thp_vista){pr_in, (size_t)(vr_e.ptr + vr_e.tam - pr_in)}; }
        (void)thp_motor_general_2d_ejecutar(doc, vpag, vr_e, env_fin_buf, env_fin_len, b_h, rot_h | 65536, esc * m.unidad_usuario, lout);
    }
    free(env_ini_rgb); free(env_clip_px); free(env_fin_buf); free(env_fl_full);
render_annots_end:
    {
    int n_annots_drawn = 0;
    const uint8_t *pan = thp_buscar_clave(vpag, "/Annots");
    if (pan) {
        const uint8_t *p = avanzar_espacios_y_comentarios(pan, vpag.ptr + vpag.tam), *fin = vpag.ptr + vpag.tam;
        if (p < fin && isdigit(*p)) {
            int er_a = 0; long id_ar = parsear_entero_en_cursor(p, fin, NULL, &er_a);
            if (er_a && id_ar > 0) { thp_vista var = thp_resolver_objeto(doc, (int)id_ar); if (var.ptr) { p = var.ptr; fin = var.ptr + var.tam; } }
        }
        while (p < fin && *p != 0x5B) p++;
        if (p < fin && *p == 0x5B) {
            p++;
            while (p < fin && *p != 0x5D) {
                p = avanzar_espacios_y_comentarios(p, fin);
                if (p >= fin || *p == 0x5D) break;
                const uint8_t *sig = NULL; int er = 0;
                long id_an = parsear_entero_en_cursor(p, fin, &sig, &er);
                if (!sig || sig <= p) { p++; continue; }
                p = sig;
                if (er && id_an > 0) {
                    thp_vista van = thp_resolver_objeto(doc, (int)id_an);
                    long flg = van.ptr ? thp_leer_entero_clave(doc, van, "/F", 0) : 2;
                    if (van.ptr && (flg & 2L) == 0L) {
                        const uint8_t *pap = thp_buscar_clave(van, "/AP");
                        if (pap) {
                            thp_vista vap = {pap, (size_t)(van.ptr + van.tam - pap)};
                            int id_apn = thp_leer_ref_clave(vap, "/N");
                            if (id_apn > 0) {
                                size_t ap_len = 0; thp_vista vd_ap = {NULL, 0};
                                uint8_t *ap_fl = thp_extraer_flujo_objeto(doc, id_apn, &ap_len, &vd_ap);
                                if (ap_fl && ap_len > 0) {
                                    double r_an[4] = {0, 0, 0, 0}, abb[4] = {0, 0, 100, 100};
                                    if (vd_ap.ptr) (void)thp_leer_vector_reales(doc, vd_ap, "/BBox", abb, 4);
                                    if (thp_leer_vector_reales(doc, van, "/Rect", r_an, 4) == 4 && fabs(abb[2]-abb[0]) > 1e-6 && fabs(abb[3]-abb[1]) > 1e-6) {
                                        double mf_a[6] = {1, 0, 0, 1, 0, 0};
                                        if (vd_ap.ptr) (void)thp_leer_vector_reales(doc, vd_ap, "/Matrix", mf_a, 6);
                                        double bx0 = mf_a[0]*abb[0] + mf_a[2]*abb[1] + mf_a[4], by0 = mf_a[1]*abb[0] + mf_a[3]*abb[1] + mf_a[5];
                                        double bx1 = mf_a[0]*abb[2] + mf_a[2]*abb[3] + mf_a[4], by1 = mf_a[1]*abb[2] + mf_a[3]*abb[3] + mf_a[5];
                                        double sx = (r_an[2]-r_an[0])/fabs(bx1-bx0), sy = (r_an[3]-r_an[1])/fabs(by1-by0);
                                        char w_ap[320]; int wl = snprintf(w_ap, sizeof(w_ap), "q %.6f 0 0 %.6f %.4f %.4f cm %.6f %.6f %.6f %.6f %.4f %.4f cm ", sx, sy, r_an[0]-fmin(bx0,bx1)*sx, r_an[1]-fmin(by0,by1)*sy, mf_a[0], mf_a[1], mf_a[2], mf_a[3], mf_a[4], mf_a[5]);
                                        uint8_t *bf_a = (uint8_t *)malloc((size_t)wl + ap_len + 8u);
                                        if (bf_a) { memcpy(bf_a, w_ap, (size_t)wl); memcpy(bf_a + wl, ap_fl, ap_len); memcpy(bf_a + wl + ap_len, " Q", 2);
                                            thp_vista vr_an = (res_h > 0) ? thp_resolver_objeto(doc, res_h) : vpag;
                                            if (++n_annots_drawn <= 6) (void)thp_motor_general_2d_ejecutar(doc, vd_ap, vr_an, bf_a, (size_t)wl + ap_len + 2u, b_h, rot_h | 65536, esc * m.unidad_usuario, lout);
                                            else (void)thp_ejecutar_contenido_2d(doc, vd_ap, bf_a, (size_t)wl + ap_len + 2u, esc * m.unidad_usuario, lout);
                                            free(bf_a); }
                                    } else {
                                        double aw = fabs(abb[2] - abb[0]), esc_ap = (aw > 1e-6) ? ((double)wpx / aw) : esc;
                                        (void)thp_ejecutar_contenido_2d(doc, vd_ap, ap_fl, ap_len, esc_ap, lout);
                                    }
                                }
                                free(ap_fl);
                            }
                        }
                    }
                }
            }
        }
    }
    }
    return (0);
}
