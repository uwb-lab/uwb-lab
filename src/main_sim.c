#define _POSIX_C_SOURCE 200809L
#include "uwb_ui.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool write_ppm(const char *path, const UwbSurface *s) {
    FILE *fp = fopen(path, "wb");
    if (!fp) return false;
    fprintf(fp, "P6\n%d %d\n255\n", s->width, s->height);
    for (int y = 0; y < s->height; y++) {
        for (int x = 0; x < s->width; x++) {
            uint32_t px = s->pixels[(size_t)y * (size_t)s->stride_px + (size_t)x];
            uint8_t rgb[3] = {
                (uint8_t)((px >> 16) & 0xFFu),
                (uint8_t)((px >> 8)  & 0xFFu),
                (uint8_t)(px         & 0xFFu)
            };
            fwrite(rgb, 1, 3, fp);
        }
    }
    fclose(fp);
    return true;
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--version") == 0) {
        printf("uwb_sim %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);
        return 0;
    }
    printf("[VER] uwb_sim %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);

    const char *out_ppm = (argc > 1) ? argv[1] : "/tmp/uwb_lite_preview.ppm";

    UwbRoomConfig cfg;
    uwb_cfg_defaults(&cfg);
    (void)uwb_cfg_load_json("config/room_config.json", &cfg, NULL, 0);

    UwbPairBuf pairs;
    memset(&pairs, 0, sizeof(pairs));
    for (int s = 0; s < 12; s++) {
        UwbRawPacket rp;
        memset(&rp, 0, sizeof(rp));
        rp.kind = UWB_PKT_RING;
        rp.seq = (uint64_t)(s + 1);
        rp.rx_ns = 1000000000ULL + (uint64_t)s * 120000000ULL;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
                int p = uwb_pair_index(i, j);
                double d = hypot(hypot(cfg.anchors[i].x - cfg.anchors[j].x,
                                       cfg.anchors[i].y - cfg.anchors[j].y),
                                 cfg.anchors[i].z - cfg.anchors[j].z);
                double bias = 0.01 * (cfg.anchors[i].ant_delay_cm + cfg.anchors[j].ant_delay_cm);
                rp.pair_dist_m[p] = fmax(0.1, d - bias + 0.008 * sin((double)(s + p)));
                rp.valid_mask |= (1u << p);
            }
        }
        uwb_pair_push(&pairs, &rp);
    }
    uwb_compute_ring_anchor_diag(&cfg, &pairs);

    UwbAutoGeomResult ag;
    uwb_solve_autogeo(&cfg, &pairs, &ag);

    UwbUiState ui;
    uwb_ui_init(&ui);
    ui.run_live = true;

    UwbDiagBuf diag;
    memset(&diag, 0, sizeof(diag));
    UwbDronePose pose;
    memset(&pose, 0, sizeof(pose));

    for (int t = 0; t < 24; t++) {
        double phase = (double)t * 0.25;
        double tx = 2.0 + 0.8 * cos(phase);
        double ty = 4.5 + 2.2 * sin(phase);
        double tz = 1.42;

        UwbRawPacket tp;
        memset(&tp, 0, sizeof(tp));
        tp.kind = UWB_PKT_TDOA;
        tp.seq = (uint64_t)(t + 1);
        tp.rx_ns = 5000000000ULL + (uint64_t)t * 100000000ULL;
        tp.tdoa_ref_idx = 0;
        double d0 = hypot(hypot(tx - cfg.anchors[0].x, ty - cfg.anchors[0].y), tz - cfg.anchors[0].z);
        for (int i = 1; i < UWB_NUM_ANCHORS; i++) {
            double di = hypot(hypot(tx - cfg.anchors[i].x, ty - cfg.anchors[i].y), tz - cfg.anchors[i].z);
            double base = hypot(hypot(cfg.anchors[0].x - cfg.anchors[i].x, cfg.anchors[0].y - cfg.anchors[i].y),
                                cfg.anchors[0].z - cfg.anchors[i].z);
            tp.tdoa_diff_m[i] = (di - d0) + base - 0.02 * cfg.anchors[i].ant_delay_cm;
            tp.valid_mask |= (1u << i);
        }
        UwbDronePose next;
        if (uwb_solve_live_pose(&cfg, &tp, &pose, &next)) {
            next.rx_hz = 50.0;
            uwb_update_diag(&cfg, &diag, &next);
            pose = next;
            uwb_ui_push_trail(&ui, &pose);
        }
    }

    UwbWorker fake_w;
    memset(&fake_w, 0, sizeof(fake_w));
    fake_w.a0_up = true; fake_w.a255_up = true; fake_w.udp_up = true; fake_w.http_up = true;
    fake_w.ring_hz = 50.0; fake_w.tag_hz = 50.0;
    snprintf(fake_w.a0_dev, sizeof(fake_w.a0_dev), "/dev/ttyACM0");
    snprintf(fake_w.a255_dev, sizeof(fake_w.a255_dev), "UDP:192.168.1.20");

    UwbTerm term;
    uwb_term_init(&term, 1336, cfg.term_buf_lines);
    term.focused = true;
    const char *demo_lines[4] = {
        "uwb@uno-q:~/uwb$ ls -l /dev/ttyACM*",
        "crw-rw---- 1 root dialout 166, 0 Dec 19 08:00 /dev/ttyACM0",
        "uwb@uno-q:~/uwb$ head -n 3 csv/latest.csv",
        "META,VERSION,v1.0,2026-12-19T08:00:00Z"
    };
    for (int r = 0; r < 4; r++) {
        for (int c = 0; demo_lines[r][c] && c < term.cols; c++) {
            term.screen[r][c].ch = demo_lines[r][c];
            term.screen[r][c].fg = (r % 2 == 0) ? UWB_COL_CYAN : UWB_COL_TEXT;
        }
    }
    term.cur_r = 4; term.cur_c = 17;

    uint32_t *pix = (uint32_t *)calloc((size_t)UWB_HDMI_W * (size_t)UWB_HDMI_H, sizeof(uint32_t));
    if (!pix) return 1;
    UwbSurface surf = { pix, UWB_HDMI_W, UWB_HDMI_H, UWB_HDMI_W, false };
    uwb_ui_render(&surf, &ui, &term, &fake_w, &cfg, &pairs, &pose, &ag, 960, 540);
    size_t plen = strlen(out_ppm);
    bool is_png = (plen >= 4 && strcmp(out_ppm + plen - 4, ".png") == 0);
    bool ok = is_png
        ? uwb_screen_write_png(out_ppm, surf.pixels, surf.width, surf.height)
        : write_ppm(out_ppm, &surf);

    free(pix);
    uwb_term_destroy(&term);
    printf("[SIM] Rendered %dx%d preview -> %s (%s)\n", UWB_HDMI_W, UWB_HDMI_H, out_ppm, ok ? "OK" : "FAIL");
    return ok ? 0 : 1;
}
