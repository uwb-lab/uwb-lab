#define _POSIX_C_SOURCE 200809L
#include "uwb_ui.h"
#include "uwb_font.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int clamp_i(int v, int lo, int hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static double clamp_d(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* ---------------- Fast Integer 2D Primitives ---------------- */

void uwb_px(UwbSurface *s, int x, int y, uint32_t col) {
    if (!s || !s->pixels) return;
    if (x < 0 || y < 0 || x >= s->width || y >= s->height) return;
    s->pixels[(size_t)y * (size_t)s->stride_px + (size_t)x] = col;
}

static void blend_px(UwbSurface *s, int x, int y, uint32_t col, uint8_t a) {
    if (a == 0 || !s || !s->pixels) return;
    if (x < 0 || y < 0 || x >= s->width || y >= s->height) return;
    uint32_t *dst = &s->pixels[(size_t)y * (size_t)s->stride_px + (size_t)x];
    if (a >= 250) { *dst = col; return; }
    uint32_t bg = *dst;
    uint32_t ia = 255u - a;
    uint32_t r = (((col >> 16) & 0xFFu) * a + ((bg >> 16) & 0xFFu) * ia) >> 8;
    uint32_t g = (((col >> 8)  & 0xFFu) * a + ((bg >> 8)  & 0xFFu) * ia) >> 8;
    uint32_t b = ((col         & 0xFFu) * a + (bg         & 0xFFu) * ia) >> 8;
    *dst = (s->is_argb ? 0xFF000000u : 0u) | (r << 16) | (g << 8) | b;
}

void uwb_rect(UwbSurface *s, int x, int y, int w, int h, uint32_t col) {
    if (!s || !s->pixels || w <= 0 || h <= 0) return;
    int x0 = clamp_i(x, 0, s->width);
    int y0 = clamp_i(y, 0, s->height);
    int x1 = clamp_i(x + w, 0, s->width);
    int y1 = clamp_i(y + h, 0, s->height);
    for (int yy = y0; yy < y1; yy++) {
        uint32_t *row = &s->pixels[(size_t)yy * (size_t)s->stride_px + (size_t)x0];
        for (int xx = x0; xx < x1; xx++) row[xx - x0] = col;
    }
}

void uwb_rect_bd(UwbSurface *s, int x, int y, int w, int h, uint32_t bg, uint32_t bd) {
    if (w <= 0 || h <= 0) return;
    uwb_rect(s, x, y, w, h, bg);
    uwb_rect(s, x, y, w, 1, bd);
    uwb_rect(s, x, y + h - 1, w, 1, bd);
    uwb_rect(s, x, y, 1, h, bd);
    uwb_rect(s, x + w - 1, y, 1, h, bd);
}

void uwb_line(UwbSurface *s, int x0, int y0, int x1, int y1, uint32_t col) {
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        uwb_px(s, x0, y0, col);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void uwb_circle(UwbSurface *s, int cx, int cy, int r, uint32_t col, bool filled) {
    if (r <= 0) { uwb_px(s, cx, cy, col); return; }
    if (filled) {
        int r2 = r * r;
        for (int dy = -r; dy <= r; dy++) {
            int dx_max = (int)sqrt((double)(r2 - dy * dy));
            uwb_rect(s, cx - dx_max, cy + dy, 2 * dx_max + 1, 1, col);
        }
    } else {
        int x = r, y = 0, err = 1 - x;
        while (x >= y) {
            uwb_px(s, cx + x, cy + y, col); uwb_px(s, cx + y, cy + x, col);
            uwb_px(s, cx - y, cy + x, col); uwb_px(s, cx - x, cy + y, col);
            uwb_px(s, cx - x, cy - y, col); uwb_px(s, cx - y, cy - x, col);
            uwb_px(s, cx + y, cy - x, col); uwb_px(s, cx + x, cy - y, col);
            y++;
            if (err < 0) { err += 2 * y + 1; }
            else { x--; err += 2 * (y - x + 1); }
        }
    }
}

int uwb_text_w(const char *txt, int scale) {
    return uwb_text_width_px(txt, scale);
}

void uwb_text(UwbSurface *s, int x, int y, const char *txt, uint32_t col, int scale) {
    if (!s || !txt) return;
    const UwbAaFont *f = uwb_aa_font_for_scale(scale);
    int pen_x = x;
    int baseline = y + f->cap_top;
    for (const unsigned char *p = (const unsigned char *)txt; *p; p++) {
        unsigned char c = *p;
        if (c < 32u || c > 126u) c = (unsigned char)'?';
        const UwbAaGlyph *g = &f->glyphs[c - 32u];
        int gx = pen_x + g->left;
        int gy = baseline - g->top;
        const uint8_t *bm = &UWB_AA_BITMAPS[g->offset];
        for (int row = 0; row < (int)g->h; row++) {
            for (int col_i = 0; col_i < (int)g->w; col_i++) {
                uint8_t a = bm[row * (int)g->w + col_i];
                if (a > 8u) blend_px(s, gx + col_i, gy + row, col, a);
            }
        }
        pen_x += (int)g->adv;
    }
}

/* ---------------- Units & Field Helpers ---------------- */

static double to_ui_unit(const UwbRoomConfig *cfg, double meters) {
    return (cfg->units == UWB_UNIT_INCHES) ? (meters * UWB_INCHES_PER_M) : meters;
}

static double from_ui_unit(const UwbRoomConfig *cfg, double ui_val) {
    return (cfg->units == UWB_UNIT_INCHES) ? (ui_val * UWB_M_PER_INCH) : ui_val;
}

static const char *unit_tag(const UwbRoomConfig *cfg) {
    return (cfg->units == UWB_UNIT_INCHES) ? "IN" : "M";
}

static void add_box(UwbUiState *ui, UwbUiFieldType type, UwbUiAction act, const char *key,
                    double min_v, double max_v, int rx, int ry, int rw, int rh) {
    if (ui->box_count >= UWB_UI_MAX_BOXES) return;
    UwbUiBox *b = &ui->boxes[ui->box_count++];
    memset(b, 0, sizeof(*b));
    b->type = type;
    b->action = act;
    snprintf(b->key, sizeof(b->key), "%s", key ? key : "");
    b->min_v = min_v;
    b->max_v = max_v;
    b->rx = rx; b->ry = ry; b->rw = rw; b->rh = rh;
}

static void read_field_str(const UwbUiState *ui, const UwbRoomConfig *cfg, const char *key, char *out, size_t cap) {
    if (!key) { out[0] = '\0'; return; }
    if (ui->editing && ui->focus_idx >= 0 && ui->focus_idx < ui->box_count &&
        strcmp(ui->boxes[ui->focus_idx].key, key) == 0) {
        snprintf(out, cap, "%.60s_", ui->edit_buf);
        return;
    }
    const char *fmt = (cfg->units == UWB_UNIT_INCHES) ? "%.1f" : "%.3f";
    if (strcmp(key, "room_x") == 0)      snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->room_lx));
    else if (strcmp(key, "room_y") == 0) snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->room_ly));
    else if (strcmp(key, "room_z") == 0) snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->room_lz));
    else if (strcmp(key, "drone_z") == 0) snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->default_drone_z));
    else if (strcmp(key, "jit_cm") == 0) snprintf(out, cap, "%.0f", cfg->jitter_thresh_cm);
    else if (strcmp(key, "lab_ip") == 0) snprintf(out, cap, "%s", cfg->lab_ip);
    else if (strcmp(key, "drone_ip") == 0) snprintf(out, cap, "%s", cfg->drone_ip);
    else if (strcmp(key, "save_file") == 0) snprintf(out, cap, "%s", cfg->save_file);
    else if (key[0] == 'a' && key[1] >= '0' && key[1] <= '4') {
        int i = key[1] - '0';
        if (strcmp(key + 2, "_x") == 0) snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->anchors[i].x));
        else if (strcmp(key + 2, "_y") == 0) snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->anchors[i].y));
        else if (strcmp(key + 2, "_z") == 0) snprintf(out, cap, fmt, to_ui_unit(cfg, cfg->anchors[i].z));
        else if (strcmp(key + 2, "_off") == 0) snprintf(out, cap, "%.1f", cfg->anchors[i].ant_delay_cm);
    }
}

void uwb_ui_init(UwbUiState *ui) {
    if (!ui) return;
    memset(ui, 0, sizeof(*ui));
    ui->focus_idx = -1;
    ui->toast_col = UWB_COL_CYAN;
    snprintf(ui->toast, sizeof(ui->toast), "READY (INCHES DEFAULT, LIVE M PREVIEW, FIXED 4-STRUCT UDP)");
}

void uwb_ui_push_trail(UwbUiState *ui, const UwbDronePose *pose) {
    if (!ui || !pose || !pose->valid) return;
    ui->trail[ui->trail_head][0] = pose->x;
    ui->trail[ui->trail_head][1] = pose->y;
    ui->trail[ui->trail_head][2] = pose->z;
    ui->trail_head = (ui->trail_head + 1) % UWB_TRAIL_MAX;
    if (ui->trail_cnt < UWB_TRAIL_MAX) ui->trail_cnt++;
}

void uwb_ui_clear_trail(UwbUiState *ui) {
    if (!ui) return;
    ui->trail_cnt = 0;
    ui->trail_head = 0;
}

void uwb_ui_commit(UwbUiState *ui, UwbRoomConfig *cfg, bool *out_dirty) {
    if (!ui || !cfg || !ui->editing) return;
    if (ui->focus_idx < 0 || ui->focus_idx >= ui->box_count) { ui->editing = false; return; }
    const UwbUiBox *b = &ui->boxes[ui->focus_idx];
    const char *key = b->key;
    bool changed = false;

    if (b->type == UWB_FLD_TEXT) {
        if (strcmp(key, "lab_ip") == 0 && ui->edit_buf[0]) {
            snprintf(cfg->lab_ip, sizeof(cfg->lab_ip), "%s", ui->edit_buf);
            changed = true;
        } else if (strcmp(key, "drone_ip") == 0 && ui->edit_buf[0]) {
            snprintf(cfg->drone_ip, sizeof(cfg->drone_ip), "%s", ui->edit_buf);
            changed = true;
        } else if (strcmp(key, "save_file") == 0 && ui->edit_buf[0]) {
            snprintf(cfg->save_file, sizeof(cfg->save_file), "%s", ui->edit_buf);
            changed = true;
        }
    } else if (b->type == UWB_FLD_NUM) {
        char *ep = NULL;
        double val = strtod(ui->edit_buf, &ep);
        if (ep != ui->edit_buf && isfinite(val)) {
            if (strcmp(key, "room_x") == 0)      { cfg->room_lx = clamp_d(from_ui_unit(cfg, val), 0.5, 50.0); changed = true; }
            else if (strcmp(key, "room_y") == 0) { cfg->room_ly = clamp_d(from_ui_unit(cfg, val), 0.5, 50.0); changed = true; }
            else if (strcmp(key, "room_z") == 0) { cfg->room_lz = clamp_d(from_ui_unit(cfg, val), 0.5, 20.0); changed = true; }
            else if (strcmp(key, "drone_z") == 0) { cfg->default_drone_z = clamp_d(from_ui_unit(cfg, val), 0.0, 20.0); changed = true; }
            else if (strcmp(key, "jit_cm") == 0) { cfg->jitter_thresh_cm = clamp_d(val, 0.0, 300.0); changed = true; }
            else if (key[0] == 'a' && key[1] >= '0' && key[1] <= '4') {
                int i = key[1] - '0';
                if (strcmp(key + 2, "_x") == 0)      { cfg->anchors[i].x = clamp_d(from_ui_unit(cfg, val), -2.0, 50.0); changed = true; }
                else if (strcmp(key + 2, "_y") == 0) { cfg->anchors[i].y = clamp_d(from_ui_unit(cfg, val), -2.0, 50.0); changed = true; }
                else if (strcmp(key + 2, "_z") == 0) { cfg->anchors[i].z = clamp_d(from_ui_unit(cfg, val), 0.0, 20.0); changed = true; }
                else if (strcmp(key + 2, "_off") == 0) { cfg->anchors[i].ant_delay_cm = clamp_d(val, -200.0, 200.0); changed = true; }
            }
        }
    }

    if (changed && out_dirty) *out_dirty = true;
    ui->editing = false;
}

static void draw_field_box(UwbSurface *s, UwbUiState *ui, const UwbRoomConfig *cfg,
                           UwbUiFieldType type, const char *key,
                           int rx, int ry, int rw, int rh) {
    bool foc = (ui->editing && ui->focus_idx >= 0 && ui->focus_idx < ui->box_count &&
                strcmp(ui->boxes[ui->focus_idx].key, key) == 0);
    add_box(ui, type, UWB_ACT_NONE, key, -9999.0, 9999.0, rx, ry, rw, rh);
    char txt[64] = {0};
    read_field_str(ui, cfg, key, txt, sizeof(txt));
    uwb_rect_bd(s, rx, ry, rw, rh, 0x09101Eu, foc ? UWB_COL_CYAN : UWB_COL_BORDER);
    uwb_text(s, rx + 5, ry + (rh - 13) / 2, txt, foc ? UWB_COL_CYAN : UWB_COL_TEXT, 1);
}

static void draw_chk_box(UwbSurface *s, UwbUiState *ui, const char *key, const char *lbl, bool checked,
                         int rx, int ry, int rw, int rh, uint32_t col_on) {
    add_box(ui, UWB_FLD_TOGGLE, UWB_ACT_NONE, key, 0, 1, rx, ry, rw, rh);
    uwb_rect_bd(s, rx, ry, rw, rh, checked ? col_on : 0x09101Eu, checked ? UWB_COL_CYAN : UWB_COL_BORDER);
    int tw = uwb_text_w(lbl, 1);
    uwb_text(s, rx + (rw - tw) / 2, ry + (rh - 13) / 2, lbl, checked ? UWB_COL_TEXT : UWB_COL_MUTED, 1);
}

static void draw_btn(UwbSurface *s, UwbUiState *ui, UwbUiAction act, const char *lbl,
                     int rx, int ry, int rw, int rh, uint32_t bg, uint32_t bd, uint32_t fg) {
    add_box(ui, UWB_FLD_BTN, act, lbl, 0, 0, rx, ry, rw, rh);
    uwb_rect_bd(s, rx, ry, rw, rh, bg, bd);
    int tw = uwb_text_w(lbl, 1);
    uwb_text(s, rx + (rw - tw) / 2, ry + (rh - 13) / 2, lbl, fg, 1);
}

/* ---------------- 3 Orthographic Views (XY Top, XZ Front, YZ Side) ---------------- */

static void draw_dashed_h(UwbSurface *s, int x0, int x1, int y, uint32_t col) {
    for (int x = x0; x <= x1; x += 8) {
        int end = (x + 4 < x1) ? (x + 4) : x1;
        uwb_rect(s, x, y, end - x + 1, 1, col);
    }
}

static void render_ortho_view(
    UwbSurface *s,
    int px, int py, int pw, int ph,
    int axis_mode, /* 0 = XY Top, 1 = XZ Front, 2 = YZ Side */
    const UwbUiState *ui,
    const UwbWorker *worker,
    const UwbRoomConfig *cfg,
    const UwbDronePose *pose
) {
    uwb_rect_bd(s, px, py, pw, ph, UWB_COL_PANEL, UWB_COL_BORDER);
    uwb_rect(s, px + 1, py + 1, pw - 2, 26, UWB_COL_CARD);
    uwb_rect(s, px + 1, py + 27, pw - 2, 1, UWB_COL_BORDER);

    const char *title = (axis_mode == 0) ? "XY TOP VIEW (PLAN)"
                        : ((axis_mode == 1) ? "XZ FRONT VIEW (ELEVATION X-Z)" : "YZ SIDE VIEW (ELEVATION Y-Z)");
    uwb_text(s, px + 10, py + 6, title, UWB_COL_CYAN, 2);

    double max_u = (axis_mode == 0) ? cfg->room_lx : ((axis_mode == 1) ? cfg->room_lx : cfg->room_ly);
    double max_v = (axis_mode == 0) ? cfg->room_ly : cfg->room_lz;
    max_u = fmax(1.0, max_u);
    max_v = fmax(1.0, max_v);

    int margin_l = 48, margin_r = 22, margin_t = 38, margin_b = 26;
    int avail_w = pw - margin_l - margin_r;
    int avail_h = ph - margin_t - margin_b;
    double scale = fmin((double)avail_w / max_u, (double)avail_h / max_v);
    int rw = (int)(max_u * scale);
    int rh = (int)(max_v * scale);
    int ox = px + margin_l + (avail_w - rw) / 2;
    int oy = py + margin_t + (avail_h - rh) / 2;

    char sub[64];
    if (cfg->units == UWB_UNIT_INCHES) {
        snprintf(sub, sizeof(sub), "%.0f\" x %.0f\" (%.2fm x %.2fm)",
                 max_u * UWB_INCHES_PER_M, max_v * UWB_INCHES_PER_M, max_u, max_v);
    } else {
        snprintf(sub, sizeof(sub), "%.2fm x %.2fm", max_u, max_v);
    }
    int sw = uwb_text_w(sub, 1);
    uwb_text(s, px + pw - sw - 12, py + 8, sub, UWB_COL_MUTED, 1);

    /* Plot interior & 1m grid lines */
    uwb_rect_bd(s, ox, oy, rw, rh, 0x091120u, UWB_COL_BORDER);
    for (int m = 1; (double)m < max_u; m++) {
        int gx = ox + (int)((double)m * scale);
        uwb_rect(s, gx, oy + 1, 1, rh - 2, UWB_COL_GRID);
    }
    for (int m = 1; (double)m < max_v; m++) {
        int gy = oy + rh - (int)((double)m * scale);
        uwb_rect(s, ox + 1, gy, rw - 2, 1, UWB_COL_GRID);
    }

    /* Axis corner labels */
    const char *lbl_h = (axis_mode == 2) ? "Y" : "X";
    const char *lbl_v = (axis_mode == 0) ? "Y" : "Z";
    uwb_text(s, ox - 34, oy + rh - 10, "0", UWB_COL_MUTED, 1);
    uwb_text(s, ox + rw - 10, oy + rh + 6, lbl_h, UWB_COL_CYAN, 1);
    uwb_text(s, ox - 20, oy + 4, lbl_v, UWB_COL_CYAN, 1);

    /* Z lock plane dashed line on XZ / YZ views */
    if (axis_mode != 0 && cfg->lock_drone_z) {
        int zy = oy + rh - (int)(clamp_d(cfg->default_drone_z, 0.0, max_v) * scale);
        draw_dashed_h(s, ox + 2, ox + rw - 2, zy, UWB_COL_EMERALD);
    }

    /* Helper lambda via macro to project 3D -> 2D */
    #define PROJ_U(px3, py3, pz3) ((axis_mode == 2) ? (py3) : (px3))
    #define PROJ_V(px3, py3, pz3) ((axis_mode == 0) ? (py3) : (pz3))

    /* Draw Drone rays to active anchors & Drone trail */
    if (ui->trail_cnt > 1) {
        int oldest = (ui->trail_head - ui->trail_cnt + UWB_TRAIL_MAX) % UWB_TRAIL_MAX;
        for (int k = 1; k < ui->trail_cnt; k++) {
            int i0 = (oldest + k - 1) % UWB_TRAIL_MAX;
            int i1 = (oldest + k) % UWB_TRAIL_MAX;
            int sx0 = ox + (int)(PROJ_U(ui->trail[i0][0], ui->trail[i0][1], ui->trail[i0][2]) * scale);
            int sy0 = oy + rh - (int)(PROJ_V(ui->trail[i0][0], ui->trail[i0][1], ui->trail[i0][2]) * scale);
            int sx1 = ox + (int)(PROJ_U(ui->trail[i1][0], ui->trail[i1][1], ui->trail[i1][2]) * scale);
            int sy1 = oy + rh - (int)(PROJ_V(ui->trail[i1][0], ui->trail[i1][1], ui->trail[i1][2]) * scale);
            uwb_line(s, sx0, sy0, sx1, sy1, (k > ui->trail_cnt - 25) ? UWB_COL_EMERALD : 0x0B5242u);
        }
    }

    /* Draw 5 anchors */
    bool net_live = worker && (worker->a0_pkts > 2 || worker->a255_pkts > 2);
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        const UwbAnchor *a = &cfg->anchors[i];
        int ax = ox + (int)(PROJ_U(a->x, a->y, a->z) * scale);
        int ay = oy + rh - (int)(PROJ_V(a->x, a->y, a->z) * scale);
        bool dis = (cfg->disabled_anchor_mask & (1u << i)) != 0;
        bool no_tx = !dis && net_live && a->ring_samples == 0 && a->sample_count == 0;
        uint32_t ac = dis ? UWB_COL_MUTED :
                      (no_tx ? UWB_COL_ROSE :
                       (a->health == UWB_HEALTH_JIT ? UWB_COL_ROSE :
                        (a->health == UWB_HEALTH_NLOS ? UWB_COL_AMBER : UWB_COL_CYAN)));

        if (pose && pose->valid && !dis && !no_tx && (pose->residual_mask & (1u << i))) {
            int dx = ox + (int)(PROJ_U(pose->x, pose->y, pose->z) * scale);
            int dy = oy + rh - (int)(PROJ_V(pose->x, pose->y, pose->z) * scale);
            uwb_line(s, ax, ay, dx, dy, (fabs(a->latest_res_cm) > 15.0) ? UWB_COL_AMBER : 0x164E63u);
        }

        uwb_circle(s, ax, ay, (axis_mode == 0) ? 7 : 5, ac, true);
        uwb_circle(s, ax, ay, (axis_mode == 0) ? 9 : 7, no_tx ? UWB_COL_ROSE : UWB_COL_TEXT, false);
        if (no_tx) {
            uwb_circle(s, ax, ay, (axis_mode == 0) ? 13 : 10, UWB_COL_ROSE, false);
        }
        char lbl[24];
        if (dis) snprintf(lbl, sizeof(lbl), "%s OFF", a->name);
        else if (no_tx) snprintf(lbl, sizeof(lbl), "%s!", a->name);
        else if (axis_mode == 0 && a->pin_xy) snprintf(lbl, sizeof(lbl), "%s*", a->name);
        else snprintf(lbl, sizeof(lbl), "%s", a->name);
        int lx = (ax + 12 + 34 < px + pw) ? (ax + 11) : (ax - 32);
        int ly = (ay - 7 > oy) ? (ay - 7) : (ay + 6);
        uwb_text(s, lx, ly, lbl, no_tx ? UWB_COL_ROSE : (dis ? UWB_COL_MUTED : UWB_COL_TEXT), 1);
    }

    /* Draw live Drone marker + velocity vector */
    if (pose && pose->valid) {
        int dx = ox + (int)(PROJ_U(pose->x, pose->y, pose->z) * scale);
        int dy = oy + rh - (int)(PROJ_V(pose->x, pose->y, pose->z) * scale);
        double vx_p = (axis_mode == 2) ? pose->kf_vel[1] : pose->kf_vel[0];
        double vy_p = (axis_mode == 0) ? pose->kf_vel[1] : pose->kf_vel[2];
        int vx2 = dx + (int)(vx_p * 0.45 * scale);
        int vy2 = dy - (int)(vy_p * 0.45 * scale);
        uwb_line(s, dx, dy, vx2, vy2, UWB_COL_AMBER);
        uwb_circle(s, dx, dy, 8, UWB_COL_EMERALD, true);
        uwb_circle(s, dx, dy, 12, UWB_COL_TEXT, false);
        uwb_text(s, dx + 14, dy - 7, "A255", UWB_COL_EMERALD, 1);
    }
    #undef PROJ_U
    #undef PROJ_V
}

/* ---------------- Full Screen 1-Page CAD UI Render ---------------- */

static void draw_cursor(UwbSurface *s, int mx, int my) {
    static const uint8_t arrow[12][8] = {
        {1,0,0,0,0,0,0,0},
        {1,1,0,0,0,0,0,0},
        {1,2,1,0,0,0,0,0},
        {1,2,2,1,0,0,0,0},
        {1,2,2,2,1,0,0,0},
        {1,2,2,2,2,1,0,0},
        {1,2,2,2,2,2,1,0},
        {1,2,2,2,1,1,1,0},
        {1,2,1,2,1,0,0,0},
        {1,1,0,1,2,1,0,0},
        {1,0,0,0,1,2,1,0},
        {0,0,0,0,0,1,1,0}
    };
    for (int r = 0; r < 12; r++) {
        for (int c = 0; c < 8; c++) {
            if (arrow[r][c] == 1) uwb_px(s, mx + c, my + r, 0x050A14u);
            else if (arrow[r][c] == 2) uwb_px(s, mx + c, my + r, 0xFFFFFFu);
        }
    }
}

void uwb_ui_render(
    UwbSurface *surf,
    UwbUiState *ui,
    UwbTerm *term,
    const UwbWorker *worker,
    const UwbRoomConfig *cfg,
    const UwbPairBuf *pairs,
    const UwbDronePose *pose,
    const UwbAutoGeomResult *ag,
    int mouse_x,
    int mouse_y
) {
    if (!surf || !ui || !cfg) return;
    ui->box_count = 0;
    ui->pair_cnt = 0;

    uwb_rect(surf, 0, 0, surf->width, surf->height, UWB_COL_BG);

    /* 1. Top Header Bar (y=0..38) */
    uwb_rect(surf, 0, 0, surf->width, 38, UWB_COL_PANEL);
    uwb_rect(surf, 0, 37, surf->width, 1, UWB_COL_BORDER);

    char hdr_t[64];
    snprintf(hdr_t, sizeof(hdr_t), "UWB LITE TRACKER %s", UWB_SW_VERSION);
    uwb_text(surf, 14, 10, hdr_t, UWB_COL_TEXT, 3);

    bool a0_up = worker && worker->a0_up;
    bool a255_up = worker && worker->a255_up;
    bool udp_up = worker && worker->udp_up;
    bool http_up = worker && worker->http_up;

    char st_a0[48], st_a255[56], st_http[48];
    snprintf(st_a0, sizeof(st_a0), "A0: %s", a0_up ? worker->a0_dev : "WAIT");
    snprintf(st_a255, sizeof(st_a255), "DRONE: %s", a255_up ? worker->a255_dev : (udp_up ? "UDP WAIT" : "OFF"));
    snprintf(st_http, sizeof(st_http), "CSV HTTP :%d %s", cfg->http_csv_port, http_up ? "ON" : "OFF");

    uwb_rect_bd(surf, 310, 6, 175, 26, a0_up ? UWB_COL_EMERALD_DK : UWB_COL_CARD, a0_up ? UWB_COL_EMERALD : UWB_COL_BORDER);
    uwb_text(surf, 318, 13, st_a0, a0_up ? UWB_COL_EMERALD : UWB_COL_MUTED, 1);

    uwb_rect_bd(surf, 495, 6, 250, 26, a255_up ? UWB_COL_EMERALD_DK : UWB_COL_CARD, a255_up ? UWB_COL_CYAN : UWB_COL_BORDER);
    uwb_text(surf, 503, 13, st_a255, a255_up ? UWB_COL_CYAN : UWB_COL_MUTED, 1);

    uwb_rect_bd(surf, 755, 6, 165, 26, UWB_COL_CARD, http_up ? UWB_COL_EMERALD : UWB_COL_BORDER);
    uwb_text(surf, 765, 13, st_http, http_up ? UWB_COL_EMERALD : UWB_COL_MUTED, 1);

    char st_hz[64];
    snprintf(st_hz, sizeof(st_hz), "TAG %.1f Hz | RING %.1f Hz",
             worker ? worker->tag_hz : 0.0, worker ? worker->ring_hz : 0.0);
    uwb_text(surf, 940, 12, st_hz, UWB_COL_MUTED, 1);

    uwb_rect_bd(surf, 1650, 6, 160, 26, ui->run_live ? UWB_COL_EMERALD_DK : UWB_COL_CARD,
                ui->run_live ? UWB_COL_EMERALD : UWB_COL_CYAN);
    uwb_text(surf, 1666, 12, ui->run_live ? "MODE: LIVE RUN" : "MODE: SETUP",
             ui->run_live ? UWB_COL_EMERALD : UWB_COL_CYAN, 1);

    draw_btn(surf, ui, UWB_ACT_EXIT, "EXIT", 1824, 6, 82, 26, 0x3A121Eu, UWB_COL_ROSE, UWB_COL_TEXT);

    /* 2. Left Sidebar Form (x=12, y=44, w=550, h=1024) */
    int sx = 12, sw = 550;
    uwb_rect_bd(surf, sx, 44, sw, 1024, UWB_COL_PANEL, UWB_COL_BORDER);

    int y = 52;
    draw_btn(surf, ui, UWB_ACT_CONN_A0, "1: CONN A0", sx + 10, y, 146, 30, UWB_COL_CARD, UWB_COL_CYAN, UWB_COL_TEXT);
    draw_btn(surf, ui, UWB_ACT_CONN_A255, "2: CONN A255", sx + 164, y, 156, 30, UWB_COL_CARD, UWB_COL_CYAN, UWB_COL_TEXT);
    draw_btn(surf, ui, UWB_ACT_TOGGLE_RUN, ui->run_live ? "3: STOP RUN" : "3: START RUN",
             sx + 328, y, 212, 30,
             ui->run_live ? 0x451420u : UWB_COL_EMERALD_DK,
             ui->run_live ? UWB_COL_ROSE : UWB_COL_EMERALD, UWB_COL_TEXT);
    y += 38;

    /* Room & Units & IP Card */
    uwb_rect_bd(surf, sx + 10, y, sw - 20, 134, UWB_COL_CARD, UWB_COL_BORDER);
    uwb_text(surf, sx + 20, y + 8, "ROOM DIMENSIONS & NETWORK", UWB_COL_CYAN, 1);
    draw_chk_box(surf, ui, "units_in",
                 (cfg->units == UWB_UNIT_INCHES) ? "[X] UNITS: IN (1=M,2=IN)" : "[ ] UNITS: M  (1=M,2=IN)",
                 cfg->units == UWB_UNIT_INCHES, sx + 340, y + 4, 190, 22, 0x0B3B52u);

    int ry1 = y + 32;
    const char *ut = unit_tag(cfg);
    char lb[16];
    snprintf(lb, sizeof(lb), "X(%s):", ut); uwb_text(surf, sx + 20, ry1 + 5, lb, UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_NUM, "room_x", sx + 64, ry1, 72, 22);
    snprintf(lb, sizeof(lb), "Y(%s):", ut); uwb_text(surf, sx + 186, ry1 + 5, lb, UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_NUM, "room_y", sx + 230, ry1, 72, 22);
    snprintf(lb, sizeof(lb), "Z(%s):", ut); uwb_text(surf, sx + 354, ry1 + 5, lb, UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_NUM, "room_z", sx + 398, ry1, 72, 22);
    if (cfg->units == UWB_UNIT_INCHES) {
        char mb[24];
        snprintf(mb, sizeof(mb), "%.2fm", cfg->room_lx); uwb_text(surf, sx + 140, ry1 + 5, mb, UWB_COL_MUTED, 1);
        snprintf(mb, sizeof(mb), "%.2fm", cfg->room_ly); uwb_text(surf, sx + 306, ry1 + 5, mb, UWB_COL_MUTED, 1);
        snprintf(mb, sizeof(mb), "%.2fm", cfg->room_lz); uwb_text(surf, sx + 474, ry1 + 5, mb, UWB_COL_MUTED, 1);
    }

    int ry2 = y + 62;
    draw_chk_box(surf, ui, "xwall", cfg->cross_wall ? "[X] XWALL" : "[ ] XWALL", cfg->cross_wall, sx + 20, ry2, 102, 22, 0x0B3B52u);
    draw_chk_box(surf, ui, "auto_jit", cfg->auto_jitter_excl ? "[X] AUTO-JIT" : "[ ] AUTO-JIT", cfg->auto_jitter_excl, sx + 130, ry2, 118, 22, 0x0B3B52u);
    uwb_text(surf, sx + 258, ry2 + 5, "JIT(CM):", UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_NUM, "jit_cm", sx + 324, ry2, 56, 22);
    draw_chk_box(surf, ui, "lock_dz", cfg->lock_drone_z ? "[X] FIX Z" : "[ ] 3D Z", cfg->lock_drone_z, sx + 392, ry2, 138, 22, UWB_COL_EMERALD_DK);

    int ry3 = y + 92;
    uwb_text(surf, sx + 20, ry3 + 5, "LAB IP:", UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_TEXT, "lab_ip", sx + 78, ry3, 168, 24);
    uwb_text(surf, sx + 260, ry3 + 5, "DRONE IP:", UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_TEXT, "drone_ip", sx + 334, ry3, 168, 24);
    y += 142;

    /* 3. 5 Anchors + 6th Fixed Drone Table */
    uwb_rect_bd(surf, sx + 10, y, sw - 20, 260, UWB_COL_CARD, UWB_COL_BORDER);
    uwb_text(surf, sx + 18, y + 6, "ID", UWB_COL_MUTED, 1);
    char hdr_xyz[48];
    snprintf(hdr_xyz, sizeof(hdr_xyz), "X(%s)     Y(%s)     Z(%s)", ut, ut, ut);
    uwb_text(surf, sx + 50, y + 6, hdr_xyz, UWB_COL_MUTED, 1);
    uwb_text(surf, sx + 272, y + 6, "OFF", UWB_COL_MUTED, 1);
    uwb_text(surf, sx + 320, y + 6, "PIN", UWB_COL_MUTED, 1);
    uwb_text(surf, sx + 358, y + 6, "ZLK", UWB_COL_MUTED, 1);
    uwb_text(surf, sx + 398, y + 6, "USE", UWB_COL_MUTED, 1);
    uwb_text(surf, sx + 434, y + 6, "LIVE / STAT", UWB_COL_MUTED, 1);

    bool stream_active = worker && (worker->a0_pkts > 2 || worker->a255_pkts > 2);
    char offline_buf[32] = {0};
    int ay = y + 24;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        const UwbAnchor *a = &cfg->anchors[i];
        bool dis = (cfg->disabled_anchor_mask & (1u << i)) != 0;
        bool no_tx = !dis && stream_active && a->ring_samples == 0 && a->sample_count == 0;
        if (no_tx) {
            char tok[8];
            snprintf(tok, sizeof(tok), "%s%s", offline_buf[0] ? "," : "", a->name);
            if (strlen(offline_buf) + strlen(tok) < sizeof(offline_buf)) strcat(offline_buf, tok);
        }

        uwb_rect(surf, sx + 14, ay, sw - 28, 1, UWB_COL_BORDER);
        char k1[16], k2[16], k3[16], k4[16], kp[16], kz[16], ke[16];
        snprintf(k1, sizeof(k1), "a%d_x", i);
        snprintf(k2, sizeof(k2), "a%d_y", i);
        snprintf(k3, sizeof(k3), "a%d_z", i);
        snprintf(k4, sizeof(k4), "a%d_off", i);
        snprintf(kp, sizeof(kp), "a%d_pin", i);
        snprintf(kz, sizeof(kz), "a%d_zlk", i);
        snprintf(ke, sizeof(ke), "a%d_en", i);

        uwb_text(surf, sx + 18, ay + 7, a->name,
                 dis ? UWB_COL_MUTED : (no_tx ? UWB_COL_ROSE : UWB_COL_CYAN), 2);
        draw_field_box(surf, ui, cfg, UWB_FLD_NUM, k1, sx + 46, ay + 4, 70, 21);
        draw_field_box(surf, ui, cfg, UWB_FLD_NUM, k2, sx + 120, ay + 4, 70, 21);
        draw_field_box(surf, ui, cfg, UWB_FLD_NUM, k3, sx + 194, ay + 4, 70, 21);
        draw_field_box(surf, ui, cfg, UWB_FLD_NUM, k4, sx + 268, ay + 4, 44, 21);
        draw_chk_box(surf, ui, kp, a->pin_xy ? "PIN" : "---", a->pin_xy, sx + 316, ay + 4, 34, 21, 0x0B3B52u);
        draw_chk_box(surf, ui, kz, a->lock_z ? "ZLK" : "---", a->lock_z, sx + 354, ay + 4, 34, 21, 0x0B3B52u);
        draw_chk_box(surf, ui, ke, dis ? "OFF" : "ON", !dis, sx + 392, ay + 4, 34, 21, UWB_COL_EMERALD_DK);

        char sbuf[28];
        uint32_t scol = UWB_COL_MUTED;
        if (dis) {
            snprintf(sbuf, sizeof(sbuf), "OFF");
            scol = UWB_COL_MUTED;
        } else if (a->sample_count > 0) {
            snprintf(sbuf, sizeof(sbuf), "%+.0fcm", a->latest_res_cm);
            scol = (a->health == UWB_HEALTH_OK) ? UWB_COL_EMERALD :
                   (a->health == UWB_HEALTH_NLOS ? UWB_COL_AMBER : UWB_COL_ROSE);
        } else if (a->ring_samples > 0) {
            snprintf(sbuf, sizeof(sbuf), "R%d ±%.0f", a->ring_samples, a->ring_sigma_cm);
            scol = (a->ring_jit_cm > cfg->jitter_thresh_cm && cfg->auto_jitter_excl) ? UWB_COL_AMBER : UWB_COL_CYAN;
        } else if (no_tx) {
            snprintf(sbuf, sizeof(sbuf), "NO TX!");
            scol = UWB_COL_ROSE;
        } else {
            snprintf(sbuf, sizeof(sbuf), "WAIT");
            scol = UWB_COL_MUTED;
        }
        uwb_text(surf, sx + 432, ay + 7, sbuf, scol, 1);

        if (cfg->units == UWB_UNIT_INCHES) {
            char mx_s[16], my_s[16], mz_s[16];
            snprintf(mx_s, sizeof(mx_s), "%.2fm", a->x);
            snprintf(my_s, sizeof(my_s), "%.2fm", a->y);
            snprintf(mz_s, sizeof(mz_s), "%.2fm", a->z);
            uwb_text(surf, sx + 48,  ay + 26, mx_s, UWB_COL_MUTED, 1);
            uwb_text(surf, sx + 122, ay + 26, my_s, UWB_COL_MUTED, 1);
            uwb_text(surf, sx + 196, ay + 26, mz_s, UWB_COL_MUTED, 1);
            ay += 40;
        } else {
            ay += 36;
        }
    }

    /* 6th Fixed Drone Row */
    uwb_rect(surf, sx + 14, ay, sw - 28, 1, UWB_COL_EMERALD);
    uwb_rect(surf, sx + 12, ay + 1, sw - 24, 33, 0x0A1F24u);
    uwb_text(surf, sx + 18, ay + 9, "TAG", UWB_COL_EMERALD, 1);
    if (pose && pose->valid) {
        char dxyz[64];
        if (cfg->units == UWB_UNIT_INCHES) {
            snprintf(dxyz, sizeof(dxyz), "%.1f\"     %.1f\"     %.1f\"   (%.2f,%.2f,%.2fm)",
                     pose->x * UWB_INCHES_PER_M, pose->y * UWB_INCHES_PER_M, pose->z * UWB_INCHES_PER_M,
                     pose->x, pose->y, pose->z);
        } else {
            snprintf(dxyz, sizeof(dxyz), "%.3fm    %.3fm    %.3fm", pose->x, pose->y, pose->z);
        }
        uwb_text(surf, sx + 52, ay + 9, dxyz, UWB_COL_EMERALD, 1);
    } else {
        uwb_text(surf, sx + 52, ay + 9, "WAIT DRONE STREAM (A255 / UDP)", UWB_COL_MUTED, 1);
    }
    uwb_text(surf, sx + 382, ay + 4, "Z:", UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_NUM, "drone_z", sx + 402, ay + 5, 72, 22);
    uwb_text(surf, sx + 480, ay + 9, "A255", UWB_COL_EMERALD, 1);

    y += 268;

    /* 4. Save / Restore File Row + Action Buttons */
    uwb_rect_bd(surf, sx + 10, y, sw - 20, 68, UWB_COL_CARD, UWB_COL_BORDER);
    uwb_text(surf, sx + 20, y + 10, "CSV FILE:", UWB_COL_MUTED, 1);
    draw_field_box(surf, ui, cfg, UWB_FLD_TEXT, "save_file", sx + 92, y + 5, 220, 24);
    uwb_text(surf, sx + 320, y + 10, "(csv/ auto=1s)", UWB_COL_MUTED, 1);

    draw_btn(surf, ui, UWB_ACT_AUTOGEO, "AUTOGEO (A0)", sx + 20, y + 36, 164, 24, UWB_COL_EMERALD_DK, UWB_COL_EMERALD, UWB_COL_TEXT);
    draw_btn(surf, ui, UWB_ACT_SAVE_CSV, "SAVE CSV", sx + 194, y + 36, 164, 24, 0x0E2F44u, UWB_COL_CYAN, UWB_COL_TEXT);
    draw_btn(surf, ui, UWB_ACT_LOAD_CSV, "LOAD CSV", sx + 368, y + 36, 162, 24, 0x0E2F44u, UWB_COL_CYAN, UWB_COL_TEXT);
    y += 76;

    /* 5. Live Telemetry, Offline Anchor Alert & AutoGeom Card */
    uwb_rect_bd(surf, sx + 10, y, sw - 20, 74, UWB_COL_CARD, offline_buf[0] ? UWB_COL_ROSE : UWB_COL_BORDER);
    char t1[96], t2[96], t3[96];
    if (pose && pose->valid) {
        snprintf(t1, sizeof(t1), "POSE: X=%.2fm Y=%.2fm Z=%.2fm  (%.1f\",%.1f\",%.1f\")",
                 pose->x, pose->y, pose->z,
                 pose->x * UWB_INCHES_PER_M, pose->y * UWB_INCHES_PER_M, pose->z * UWB_INCHES_PER_M);
        snprintf(t2, sizeof(t2), "VEL: %.2fm/s  MOT:%.2f  RMS:%.1fcm  %s (%d ANC)",
                 hypot(pose->kf_vel[0], pose->kf_vel[1]), pose->kf_motion, pose->rms_cm,
                 pose->mode == UWB_MODE_3D ? "3D-IEKF" : "2.5D-IEKF", pose->used_anchors);
    } else {
        snprintf(t1, sizeof(t1), "POSE: WAITING FOR TDOA / RTAG / SEQ5 STREAM");
        snprintf(t2, sizeof(t2), "%s", worker ? worker->status : "");
    }
    uint32_t t3_col = UWB_COL_CYAN;
    if (offline_buf[0]) {
        snprintf(t3, sizeof(t3), "ALERT: OFFLINE ANCHORS %s (NO RING/TDOA - CHECK POWER!)", offline_buf);
        t3_col = UWB_COL_ROSE;
    } else {
        UwbErrDist ed;
        uwb_compute_err_dist(cfg, pairs, worker ? &worker->diag : NULL, pose, &ed);
        if (ag && ag->status_msg[0]) {
            snprintf(t3, sizeof(t3), "AG: %.88s", ag->status_msg);
        } else if (ed.total > 0) {
            snprintf(t3, sizeof(t3), "ERR[%s n=%d]: p50=%+.1f p95=%.1f sig=%.1f [%.0f..%+.0fcm]",
                     ed.from_tdoa ? "TDOA" : "RING", ed.total, ed.p50_cm,
                     ed.p95_abs_cm, ed.sigma_cm, ed.min_cm, ed.max_cm);
        } else {
            snprintf(t3, sizeof(t3), "AG: PRESS AUTOGEO WHEN RING READY");
        }
    }
    uwb_text(surf, sx + 18, y + 8, t1, UWB_COL_EMERALD, 1);
    uwb_text(surf, sx + 18, y + 28, t2, UWB_COL_TEXT, 1);
    uwb_text(surf, sx + 18, y + 48, t3, t3_col, 1);
    y += 82;

    /* 6. 10 Live Inter-Anchor Pair Links */
    int pair_h = 1024 - (y - 44) - 42;
    uwb_rect_bd(surf, sx + 10, y, sw - 20, pair_h, UWB_COL_CARD, UWB_COL_BORDER);
    uwb_text(surf, sx + 18, y + 6, "PAIR   MODEL      RING       DIFF     JIT      STATE (CLICK IGN)", UWB_COL_MUTED, 1);
    int py0 = y + 24;
    int rstep = (pair_h - 28) / UWB_NUM_PAIRS;
    if (rstep < 20) rstep = 20;

    int row_i = 0;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            int p = uwb_pair_index(i, j);
            if (p < 0 || row_i >= UWB_NUM_PAIRS) continue;
            int ry = py0 + row_i * rstep;
            if (row_i > 0) uwb_rect(surf, sx + 16, ry - 1, sw - 32, 1, 0x1E2E48u);

            ui->pair_rx[ui->pair_cnt] = sx + 14;
            ui->pair_ry[ui->pair_cnt] = ry;
            ui->pair_rw[ui->pair_cnt] = sw - 28;
            ui->pair_rh[ui->pair_cnt] = rstep;
            ui->pair_pidx[ui->pair_cnt] = p;
            ui->pair_cnt++;

            double mod_m = hypot(hypot(cfg->anchors[i].x - cfg->anchors[j].x,
                                       cfg->anchors[i].y - cfg->anchors[j].y),
                                 cfg->anchors[i].z - cfg->anchors[j].z);
            double raw_m = 0.0, dmin = 0.0, dmax = 0.0;
            bool has = pairs && uwb_pair_stats(pairs, i, j, &raw_m, &dmin, &dmax);
            double corr_m = has ? fmax(0.05, raw_m + 0.01 * (cfg->anchors[i].ant_delay_cm + cfg->anchors[j].ant_delay_cm)) : 0.0;
            int cnt = pairs ? pairs->counts[p] : 0;
            double span_cm = (has && cnt >= 2) ? (dmax - dmin) * 100.0 : 0.0;
            double diff_cm = has ? (corr_m - mod_m) * 100.0 : 0.0;

            bool ign = (cfg->ignored_pair_mask & (1u << p)) != 0;
            bool xw = cfg->cross_wall && (i == 0 || i == 2 || i == 4) && (j == 0 || j == 2 || j == 4);
            bool jit_b = has && cfg->auto_jitter_excl && cfg->jitter_thresh_cm > 0.0 && cnt >= 5 && span_cm > cfg->jitter_thresh_cm;

            char c0[12], c1[20], c2[20], c3[16], c4[16];
            snprintf(c0, sizeof(c0), "A%d-A%d", i, j);
            snprintf(c1, sizeof(c1), cfg->units == UWB_UNIT_INCHES ? "%.1f\"" : "%.2fm", to_ui_unit(cfg, mod_m));
            if (has) snprintf(c2, sizeof(c2), cfg->units == UWB_UNIT_INCHES ? "%.1f\"" : "%.2fm", to_ui_unit(cfg, corr_m));
            else snprintf(c2, sizeof(c2), "--");
            if (has) snprintf(c3, sizeof(c3), "%+.0fcm", diff_cm); else snprintf(c3, sizeof(c3), "--");
            if (has && cnt >= 2) snprintf(c4, sizeof(c4), "%.0fcm", span_cm); else snprintf(c4, sizeof(c4), "--");

            const char *st = ign ? "IGN" : (xw ? "XWALL" : (jit_b ? "JIT" : (!has ? "WAIT" : (fabs(diff_cm) < 8.0 ? "OK" : "WARN"))));
            uint32_t ecol = (ign || xw) ? UWB_COL_MUTED :
                            (jit_b ? UWB_COL_ROSE :
                             (!has ? UWB_COL_MUTED : (fabs(diff_cm) < 8.0 ? UWB_COL_EMERALD : UWB_COL_AMBER)));

            int ty = ry + (rstep - 13) / 2;
            uwb_text(surf, sx + 18,  ty, c0, UWB_COL_TEXT, 1);
            uwb_text(surf, sx + 74,  ty, c1, UWB_COL_MUTED, 1);
            uwb_text(surf, sx + 160, ty, c2, has ? UWB_COL_CYAN : UWB_COL_MUTED, 1);
            uwb_text(surf, sx + 248, ty, c3, ecol, 1);
            uwb_text(surf, sx + 322, ty, c4, jit_b ? UWB_COL_ROSE : UWB_COL_MUTED, 1);
            uwb_text(surf, sx + 394, ty, st, ecol, 1);
            row_i++;
        }
    }

    /* 7. Bottom Toast Bar inside sidebar */
    int ty_toast = 1028;
    uwb_rect_bd(surf, sx + 10, ty_toast, sw - 20, 32, 0x09101Eu, ui->toast_col);
    uwb_text(surf, sx + 18, ty_toast + 9, ui->toast, ui->toast_col, 1);

    /* 8. Right-Side 3 Orthographic Views (XY Top, XZ Front, YZ Side) */
    render_ortho_view(surf, 572, 44,  756, 828, 0, ui, worker, cfg, pose);
    render_ortho_view(surf, 1340, 44, 568, 408, 1, ui, worker, cfg, pose);
    render_ortho_view(surf, 1340, 464, 568, 408, 2, ui, worker, cfg, pose);

    /* 9. Right-Bottom 8-Line PTY Terminal */
    if (term) {
        uwb_term_render(surf, 572, 880, 1336, 188, term);
    }

    if (mouse_x >= 0 && mouse_y >= 0) {
        draw_cursor(surf, mouse_x, mouse_y);
    }
}

/* ---------------- Mouse & Key Dispatch ---------------- */

UwbUiAction uwb_ui_on_click(UwbUiState *ui, int mx, int my, UwbRoomConfig *cfg, bool *out_dirty) {
    if (!ui || !cfg) return UWB_ACT_NONE;
    if (ui->editing) uwb_ui_commit(ui, cfg, out_dirty);

    for (int i = 0; i < ui->box_count; i++) {
        const UwbUiBox *b = &ui->boxes[i];
        if (mx < b->rx || mx >= b->rx + b->rw || my < b->ry || my >= b->ry + b->rh) continue;

        if (b->type == UWB_FLD_BTN) {
            return b->action;
        }
        if (b->type == UWB_FLD_TOGGLE) {
            const char *k = b->key;
            if (strcmp(k, "units_in") == 0) {
                cfg->units = (cfg->units == UWB_UNIT_INCHES) ? UWB_UNIT_METERS : UWB_UNIT_INCHES;
            } else if (strcmp(k, "xwall") == 0) {
                cfg->cross_wall = !cfg->cross_wall;
            } else if (strcmp(k, "auto_jit") == 0) {
                cfg->auto_jitter_excl = !cfg->auto_jitter_excl;
            } else if (strcmp(k, "lock_dz") == 0) {
                cfg->lock_drone_z = !cfg->lock_drone_z;
            } else if (k[0] == 'a' && k[1] >= '0' && k[1] <= '4') {
                int a = k[1] - '0';
                if (strcmp(k + 2, "_pin") == 0) cfg->anchors[a].pin_xy = !cfg->anchors[a].pin_xy;
                else if (strcmp(k + 2, "_zlk") == 0) cfg->anchors[a].lock_z = !cfg->anchors[a].lock_z;
                else if (strcmp(k + 2, "_en") == 0) cfg->disabled_anchor_mask ^= (1u << a);
            }
            if (out_dirty) *out_dirty = true;
            return UWB_ACT_NONE;
        }
        if (b->type == UWB_FLD_NUM || b->type == UWB_FLD_TEXT) {
            ui->focus_idx = i;
            ui->editing = true;
            ui->replace_on_type = true;
            read_field_str(ui, cfg, b->key, ui->edit_buf, sizeof(ui->edit_buf));
            /* Strip trailing '_' if any */
            size_t l = strlen(ui->edit_buf);
            if (l > 0 && ui->edit_buf[l - 1] == '_') ui->edit_buf[l - 1] = '\0';
            return UWB_ACT_NONE;
        }
    }

    for (int i = 0; i < ui->pair_cnt; i++) {
        if (mx >= ui->pair_rx[i] && mx < ui->pair_rx[i] + ui->pair_rw[i] &&
            my >= ui->pair_ry[i] && my < ui->pair_ry[i] + ui->pair_rh[i]) {
            int p = ui->pair_pidx[i];
            cfg->ignored_pair_mask ^= (1u << p);
            if (out_dirty) *out_dirty = true;
            return UWB_ACT_NONE;
        }
    }
    return UWB_ACT_NONE;
}

bool uwb_ui_on_key(UwbUiState *ui, char ch, bool bs, bool ent, bool tab, bool esc, UwbRoomConfig *cfg, bool *out_dirty) {
    if (!ui || !cfg || !ui->editing) return false;
    if (esc) {
        ui->editing = false;
        return true;
    }
    if (ent || tab) {
        uwb_ui_commit(ui, cfg, out_dirty);
        if (tab) {
            for (int step = 1; step <= ui->box_count; step++) {
                int nx = (ui->focus_idx + step) % ui->box_count;
                if (ui->boxes[nx].type == UWB_FLD_NUM || ui->boxes[nx].type == UWB_FLD_TEXT) {
                    ui->focus_idx = nx;
                    ui->editing = true;
                    ui->replace_on_type = true;
                    read_field_str(ui, cfg, ui->boxes[nx].key, ui->edit_buf, sizeof(ui->edit_buf));
                    size_t l = strlen(ui->edit_buf);
                    if (l > 0 && ui->edit_buf[l - 1] == '_') ui->edit_buf[l - 1] = '\0';
                    break;
                }
            }
        }
        return true;
    }
    if (bs) {
        ui->replace_on_type = false;
        size_t l = strlen(ui->edit_buf);
        if (l > 0) ui->edit_buf[l - 1] = '\0';
        return true;
    }
    if (ch >= 32 && ch < 127) {
        bool is_text = (ui->focus_idx >= 0 && ui->focus_idx < ui->box_count &&
                        ui->boxes[ui->focus_idx].type == UWB_FLD_TEXT);
        if (!is_text && !(isdigit((unsigned char)ch) || ch == '.' || ch == '-')) return true;
        if (ui->replace_on_type) {
            ui->edit_buf[0] = '\0';
            ui->replace_on_type = false;
        }
        size_t l = strlen(ui->edit_buf);
        if (l + 1 < sizeof(ui->edit_buf)) {
            ui->edit_buf[l] = ch;
            ui->edit_buf[l + 1] = '\0';
        }
        return true;
    }
    return false;
}
