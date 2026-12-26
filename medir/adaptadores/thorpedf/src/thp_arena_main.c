/* SPDX-License-Identifier: MIT | Copyright (c) 2026 Thorpedf Authors */
#include "thp_sys.h"
#include "Thorpedf.h"
#include "comun.h"

static int escribir_ppm_directo(const char *ruta, const thp_lienzo_rgb *l) {
    int fd = open(ruta, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return 0;
    char cab[64];
    int n = snprintf(cab, sizeof(cab), "P6\n%d %d\n255\n", l->ancho_px, l->alto_px);
    if (n <= 0 || write(fd, cab, (size_t)n) != n) { close(fd); return 0; }
    size_t tot = (size_t)l->ancho_px * (size_t)l->alto_px * 3u, env = 0;
    while (env < tot) {
        ssize_t w = write(fd, l->rgb24 + env, tot - env);
        if (w <= 0) { close(fd); return 0; }
        env += (size_t)w;
    }
    return close(fd) == 0;
}

const char *g_thp_argv0 = NULL;
int main(int argc, char **argv) {
    g_thp_argv0 = (argc > 0) ? argv[0] : NULL;
    if (argc < 5) return 2;
    char *cola = NULL;
    long lado = strtol(argv[2], &cola, 10);
    if (!cola || *cola != 0 || lado <= 0 || lado > THORPEDF_LIM_LADO) return 2;
    evento_motor("Thorpedf", THORPEDF_VER);
    char err[256] = {0};
    double t0 = ahora();
    thp_documento *doc = thp_doc_abrir(argv[1], err, sizeof(err));
    double dt_open = ahora() - t0;
    if (!doc) { evento_error("abrir", 0, err[0] ? err : "fallo abriendo"); return 1; }
    int npags = thp_doc_num_paginas(doc);
    evento_abrir(dt_open, npags);
    uint8_t *buf_rgb = NULL;
    if (posix_memalign((void **)&buf_rgb, 64, (size_t)lado * (size_t)lado * 3u) != 0) buf_rgb = NULL;
    int fallos = 0;
    for (int i = 4; i < argc; i++) {
        char *fp = NULL;
        long p1 = strtol(argv[i], &fp, 10);
        int idx = (fp && *fp == 0 && p1 > 0 && p1 <= INT_MAX) ? (int)p1 : 0;
        if (idx < 1 || idx > npags) { evento_error("pagina", idx, "fuera de rango"); fallos++; continue; }
        double tp = ahora();
        thp_marco_pagina m;
        thp_lienzo_rgb l = {0, 0, buf_rgb};
        if (thp_doc_medir_pagina(doc, idx - 1, &m) != 0 || thp_doc_dibujar_pagina(doc, idx - 1, (int)lado, &l) != 0) {
            evento_error("pagina", idx, "fallo render"); fallos++; continue;
        }
        evento_pagina(idx, ahora() - tp, m.ancho_pt, m.alto_pt, l.ancho_px, l.alto_px);
        char out_p[4096];
        ruta_ppm(out_p, sizeof(out_p), argv[3], idx);
        if (!escribir_ppm_directo(out_p, &l)) fallos++;
    }
    free(buf_rgb);
    thp_doc_cerrar(doc);
    return fallos ? 1 : 0;
}
