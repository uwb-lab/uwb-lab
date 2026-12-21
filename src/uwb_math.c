#define _POSIX_C_SOURCE 200809L
#include "uwb_math.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static double clamp_d(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static double dist3d(double ax, double ay, double az, double bx, double by, double bz) {
    double dx = ax - bx, dy = ay - by, dz = az - bz;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

static double median_arr(const double *vals, int n) {
    if (n <= 0) return 0.0;
    double tmp[UWB_DIAG_WIN];
    if (n > UWB_DIAG_WIN) n = UWB_DIAG_WIN;
    memcpy(tmp, vals, (size_t)n * sizeof(double));
    for (int i = 1; i < n; i++) {
        double k = tmp[i];
        int j = i - 1;
        while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = k;
    }
    return (n & 1) ? tmp[n / 2] : 0.5 * (tmp[n / 2 - 1] + tmp[n / 2]);
}

static double median_small(double *vals, int n) {
    if (n <= 0) return 0.0;
    for (int i = 1; i < n; i++) {
        double k = vals[i];
        int j = i - 1;
        while (j >= 0 && vals[j] > k) { vals[j + 1] = vals[j]; j--; }
        vals[j + 1] = k;
    }
    return (n & 1) ? vals[n / 2] : 0.5 * (vals[n / 2 - 1] + vals[n / 2]);
}

static bool solve_linear_nxn(int n, double A[16][16], double b[16], double x[16]) {
    if (n <= 0 || n > 16) return false;
    double M[16][17];
    for (int r = 0; r < n; r++) {
        for (int c = 0; c < n; c++) M[r][c] = A[r][c];
        M[r][n] = b[r];
    }
    for (int col = 0; col < n; col++) {
        int piv = col;
        double best = fabs(M[col][col]);
        for (int r = col + 1; r < n; r++) {
            double v = fabs(M[r][col]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < 1e-12) return false;
        if (piv != col) {
            for (int c = col; c <= n; c++) {
                double t = M[col][c]; M[col][c] = M[piv][c]; M[piv][c] = t;
            }
        }
        double inv = 1.0 / M[col][col];
        for (int c = col; c <= n; c++) M[col][c] *= inv;
        for (int r = 0; r < n; r++) {
            if (r == col) continue;
            double f = M[r][col];
            if (fabs(f) < 1e-15) continue;
            for (int c = col; c <= n; c++) M[r][c] -= f * M[col][c];
        }
    }
    for (int i = 0; i < n; i++) x[i] = M[i][n];
    return true;
}

static bool invert_nxn(int n, const double A[16][16], double Ainv[16][16]) {
    if (n <= 0 || n > 16) return false;
    double M[16][32];
    for (int r = 0; r < n; r++) {
        for (int c = 0; c < n; c++) {
            M[r][c] = A[r][c];
            M[r][n + c] = (r == c) ? 1.0 : 0.0;
        }
    }
    for (int col = 0; col < n; col++) {
        int piv = col;
        double best = fabs(M[col][col]);
        for (int r = col + 1; r < n; r++) {
            double v = fabs(M[r][col]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < 1e-12) return false;
        if (piv != col) {
            for (int c = col; c < 2 * n; c++) {
                double t = M[col][c]; M[col][c] = M[piv][c]; M[piv][c] = t;
            }
        }
        double inv = 1.0 / M[col][col];
        for (int c = col; c < 2 * n; c++) M[col][c] *= inv;
        for (int r = 0; r < n; r++) {
            if (r == col) continue;
            double f = M[r][col];
            if (fabs(f) < 1e-15) continue;
            for (int c = col; c < 2 * n; c++) M[r][c] -= f * M[col][c];
        }
    }
    for (int r = 0; r < n; r++) {
        for (int c = 0; c < n; c++) Ainv[r][c] = M[r][n + c];
    }
    return true;
}

/* ---------------- DWM1001 ASCII Stream Parser ---------------- */

static void trim_copy(const char *src, char *dst, size_t cap) {
    if (!src || cap == 0) return;
    while (*src && isspace((unsigned char)*src)) src++;
    size_t len = strlen(src);
    while (len > 0 && isspace((unsigned char)src[len - 1])) len--;
    if (len >= cap) len = cap - 1;
    memcpy(dst, src, len);
    dst[len] = '\0';
}

static bool is_digits_only(const char *s) {
    if (!s || !s[0]) return false;
    for (const char *p = s; *p; p++) {
        if (!isdigit((unsigned char)*p)) return false;
    }
    return true;
}

static bool has_valid_decimal(const char *rhs, bool allow_sign, int min_frac) {
    if (!rhs || !rhs[0]) return false;
    const char *p = rhs;
    if (allow_sign && (*p == '+' || *p == '-')) p++;
    if (!isdigit((unsigned char)*p)) return false;
    const char *dot = strchr(p, '.');
    if (!dot || dot == p) return false;
    for (const char *q = p; q < dot; q++) {
        if (!isdigit((unsigned char)*q)) return false;
    }
    int frac = 0;
    for (const char *q = dot + 1; *q; q++) {
        if (!isdigit((unsigned char)*q)) return false;
        frac++;
    }
    return frac >= min_frac && frac <= 6;
}

bool uwb_parse_line(const char *line, uint64_t rx_ns, uint64_t seq, UwbRawPacket *out) {
    if (!line || !out) return false;
    memset(out, 0, sizeof(*out));
    out->tdoa_ref_idx = -1;
    trim_copy(line, out->raw_line, sizeof(out->raw_line));
    if (out->raw_line[0] == '\0') return false;
    out->seq = seq;
    out->rx_ns = rx_ns;

    char work[UWB_LOG_LINE_LEN];
    snprintf(work, sizeof(work), "%s", out->raw_line);
    char *save = NULL;
    char *tok = strtok_r(work, ",", &save);
    if (!tok) return false;

    if (strcmp(tok, "RING") == 0)      out->kind = UWB_PKT_RING;
    else if (strcmp(tok, "TDOA") == 0) out->kind = UWB_PKT_TDOA;
    else if (strcmp(tok, "RTAG") == 0) out->kind = UWB_PKT_RTAG;
    else if (strcmp(tok, "SEQ5") == 0) out->kind = UWB_PKT_SEQ5;
    else return false;

    char *round_tok = strtok_r(NULL, ",", &save);
    if (!is_digits_only(round_tok)) return false;
    out->round_id = (uint32_t)strtoul(round_tok, NULL, 10);

    int parsed = 0;
    while ((tok = strtok_r(NULL, ",", &save)) != NULL) {
        char *colon = strchr(tok, ':');
        if (!colon) continue;
        *colon = '\0';
        const char *lhs = tok;
        const char *rhs = colon + 1;
        if (strcmp(rhs, "---") == 0 || rhs[0] == '\0') continue;

        bool allow_sign = (out->kind == UWB_PKT_TDOA);
        int min_frac = (out->kind == UWB_PKT_RING || out->kind == UWB_PKT_TDOA) ? 3 : 2;
        if (!has_valid_decimal(rhs, allow_sign, min_frac)) continue;

        char *end = NULL;
        double val = strtod(rhs, &end);
        if (end == rhs || *end != '\0' || !isfinite(val)) continue;

        if (out->kind == UWB_PKT_RING) {
            char *dash = strchr((char *)lhs, '-');
            if (!dash) continue;
            *dash = '\0';
            if (!is_digits_only(lhs) || !is_digits_only(dash + 1) ||
                lhs[1] != '\0' || dash[2] != '\0') continue;
            int a = lhs[0] - '0', b = dash[1] - '0';
            if (a < 0 || b < 0 || a >= UWB_NUM_ANCHORS || b >= UWB_NUM_ANCHORS || a == b) continue;
            if (val <= 0.05 || val > 200.0) continue;
            int p = uwb_pair_index(a, b);
            if (p >= 0 && p < UWB_NUM_PAIRS) {
                out->pair_dist_m[p] = val;
                out->valid_mask |= (uint32_t)(1u << p);
                parsed++;
            }
        } else if (out->kind == UWB_PKT_TDOA) {
            char *dash = strchr((char *)lhs, '-');
            if (!dash) continue;
            *dash = '\0';
            if (!is_digits_only(lhs) || !is_digits_only(dash + 1) ||
                lhs[1] != '\0' || dash[2] != '\0') continue;
            int ref_i = lhs[0] - '0', tgt_i = dash[1] - '0';
            if (ref_i < 0 || tgt_i < 0 || ref_i >= UWB_NUM_ANCHORS || tgt_i >= UWB_NUM_ANCHORS || ref_i == tgt_i) continue;
            if (fabs(val) > 100.0) continue;
            if (out->tdoa_ref_idx < 0) out->tdoa_ref_idx = ref_i;
            if (ref_i != out->tdoa_ref_idx) continue;
            out->tdoa_diff_m[tgt_i] = val;
            out->valid_mask |= (uint32_t)(1u << tgt_i);
            parsed++;
        } else {
            if (!is_digits_only(lhs)) continue;
            int idx = (int)strtol(lhs, NULL, 10);
            if (out->kind == UWB_PKT_SEQ5 && idx > 0) idx -= 1;
            if (idx < 0 || idx >= UWB_NUM_ANCHORS) continue;
            if (val <= 0.05 || val > 200.0) continue;
            out->range_m[idx] = val;
            out->valid_mask |= (uint32_t)(1u << idx);
            parsed++;
        }
    }
    return parsed > 0;
}

/* ---------------- Rolling Inter-Anchor RING Buffer ---------------- */

void uwb_pair_push(UwbPairBuf *buf, const UwbRawPacket *pkt) {
    if (!buf || !pkt || pkt->kind != UWB_PKT_RING) return;
    for (int p = 0; p < UWB_NUM_PAIRS; p++) {
        if (!(pkt->valid_mask & (1u << p))) continue;
        double z = pkt->pair_dist_m[p];
        int h = buf->heads[p];
        buf->samples[p][h] = z;
        buf->heads[p] = (h + 1) % UWB_DIAG_WIN;
        if (buf->counts[p] < UWB_DIAG_WIN) buf->counts[p]++;

        if (!buf->kf_init[p] || buf->counts[p] <= 1) {
            buf->kf_x[p] = z;
            buf->kf_p[p] = 0.04;
            buf->kf_r[p] = 0.0064;
            buf->kf_init[p] = true;
        } else {
            if (buf->counts[p] >= 8) {
                double med_win = median_arr(buf->samples[p], buf->counts[p]);
                if (fabs(med_win - buf->kf_x[p]) > 0.20) {
                    buf->kf_x[p] = med_win;
                    buf->kf_p[p] = 0.02;
                }
            }
            double p_pred = buf->kf_p[p] + 1e-7;
            double nu = z - buf->kf_x[p];
            double r_nom = clamp_d(buf->kf_r[p], 0.0004, 0.25);
            double s_std = sqrt(p_pred + r_nom);
            double m_dist = fabs(nu) / fmax(0.03, s_std);
            double r_eff = (m_dist <= 2.5) ? r_nom : (r_nom * (m_dist / 2.5) * (m_dist / 2.5));
            double k_gain = p_pred / (p_pred + r_eff);
            buf->kf_x[p] += k_gain * nu;
            buf->kf_p[p] = fmax(1e-6, (1.0 - k_gain) * p_pred);
            buf->kf_r[p] = clamp_d(0.95 * buf->kf_r[p] + 0.05 * fmin(nu * nu, 0.25), 0.0004, 0.25);
        }
    }
}

bool uwb_pair_stats(const UwbPairBuf *buf, int i, int j, double *out_med_m, double *out_min_m, double *out_max_m) {
    if (!buf) return false;
    int p = uwb_pair_index(i, j);
    if (p < 0 || p >= UWB_NUM_PAIRS) return false;
    int n = buf->counts[p];
    if (n <= 0) return false;
    if (n > UWB_DIAG_WIN) n = UWB_DIAG_WIN;
    if (out_med_m) {
        *out_med_m = buf->kf_init[p] ? buf->kf_x[p] : median_arr(buf->samples[p], n);
    }
    if (out_min_m || out_max_m) {
        double vmin = buf->samples[p][0], vmax = buf->samples[p][0];
        for (int k = 1; k < n; k++) {
            double v = buf->samples[p][k];
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
        }
        if (out_min_m) *out_min_m = vmin;
        if (out_max_m) *out_max_m = vmax;
    }
    return true;
}

bool uwb_pair_sigma(const UwbPairBuf *buf, int i, int j, double *out_sigma_m) {
    if (!buf || !out_sigma_m) return false;
    int p = uwb_pair_index(i, j);
    if (p < 0 || p >= UWB_NUM_PAIRS || buf->counts[p] <= 0) return false;
    *out_sigma_m = (buf->kf_init[p] && buf->counts[p] >= 3)
                       ? sqrt(clamp_d(buf->kf_r[p], 0.0004, 0.25))
                       : 0.05;
    return true;
}

/* ---------------- AutoGeom 5-Anchor Solver ---------------- */

static bool is_north_wall(int idx) {
    return (idx == 0 || idx == 2 || idx == 4);
}

static double eval_geom_cost(
    const double coords[UWB_NUM_ANCHORS][3],
    const bool has_pair[UWB_NUM_PAIRS],
    const double meas[UWB_NUM_PAIRS],
    const double pair_w[UWB_NUM_PAIRS]
) {
    const double huber_d = 0.15;
    double cost = 0.0;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            int p = uwb_pair_index(i, j);
            if (p < 0 || !has_pair[p]) continue;
            double d = dist3d(coords[i][0], coords[i][1], coords[i][2],
                              coords[j][0], coords[j][1], coords[j][2]);
            double r = d - meas[p];
            double ar = fabs(r);
            double loss = (ar <= huber_d) ? (0.5 * r * r) : (huber_d * (ar - 0.5 * huber_d));
            cost += pair_w[p] * loss;
        }
    }
    return cost;
}

static int circle_intersect_seeds(
    const UwbAnchor *a, double r3d_a,
    const UwbAnchor *b, double r3d_b,
    double z_u, double out_xy[2][2]
) {
    double dza = a->z - z_u, dzb = b->z - z_u;
    double ra = sqrt(fmax(0.01, r3d_a * r3d_a - dza * dza));
    double rb = sqrt(fmax(0.01, r3d_b * r3d_b - dzb * dzb));
    double dx = b->x - a->x, dy = b->y - a->y;
    double d = hypot(dx, dy);
    if (d < 0.05 || d > ra + rb + 1.5) return 0;
    double d_eff = clamp_d(d, fabs(ra - rb) + 0.02, ra + rb - 0.02);
    double ex = dx / d, ey = dy / d;
    double xoff = (ra * ra - rb * rb + d_eff * d_eff) / (2.0 * d_eff);
    double h = sqrt(fmax(0.0, ra * ra - xoff * xoff));
    double mx = a->x + xoff * ex, my = a->y + xoff * ey;
    out_xy[0][0] = mx - h * ey; out_xy[0][1] = my + h * ex;
    out_xy[1][0] = mx + h * ey; out_xy[1][1] = my - h * ex;
    return 2;
}

static bool solve_geom_subset(
    const UwbRoomConfig *cfg,
    const bool base_has_pair[UWB_NUM_PAIRS],
    const double meas[UWB_NUM_PAIRS],
    const double pair_w[UWB_NUM_PAIRS],
    int skip_anchor,
    int skip_pair,
    double out_coords[UWB_NUM_ANCHORS][3],
    double *out_rms_cm,
    double *out_max_err_cm,
    int *out_used_pairs,
    int *out_n_vars,
    double out_pair_res_cm[UWB_NUM_PAIRS]
) {
    int pinned_count = 0, n_vars = 0;
    int var_x[UWB_NUM_ANCHORS], var_y[UWB_NUM_ANCHORS], var_z[UWB_NUM_ANCHORS];
    double base_coords[UWB_NUM_ANCHORS][3];

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        base_coords[i][0] = cfg->anchors[i].x;
        base_coords[i][1] = cfg->anchors[i].y;
        base_coords[i][2] = cfg->anchors[i].z;
        if (i == skip_anchor || (cfg->disabled_anchor_mask & (1u << i))) {
            var_x[i] = var_y[i] = var_z[i] = -1;
            continue;
        }
        if (cfg->anchors[i].pin_xy) {
            pinned_count++;
            var_x[i] = -1; var_y[i] = -1;
        } else {
            var_x[i] = n_vars++;
            var_y[i] = n_vars++;
        }
        var_z[i] = cfg->anchors[i].lock_z ? -1 : n_vars++;
    }
    if (out_n_vars) *out_n_vars = n_vars;

    bool has_pair[UWB_NUM_PAIRS];
    memset(has_pair, 0, sizeof(has_pair));
    int used = 0;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        if (i == skip_anchor || (cfg->disabled_anchor_mask & (1u << i))) continue;
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            if (j == skip_anchor || (cfg->disabled_anchor_mask & (1u << j))) continue;
            int p = uwb_pair_index(i, j);
            if (p < 0 || p == skip_pair || !base_has_pair[p]) continue;
            has_pair[p] = true;
            used++;
        }
    }
    if (out_used_pairs) *out_used_pairs = used;
    if (pinned_count < 2 || used == 0 || (n_vars > 0 && used < n_vars)) return false;

    double best_coords[UWB_NUM_ANCHORS][3];
    memcpy(best_coords, base_coords, sizeof(best_coords));
    double lx = fmax(1.0, cfg->room_lx);
    double ly = fmax(1.0, cfg->room_ly);
    double lz = fmax(1.0, cfg->room_lz);
    double sx_p = 0.0, sy_p = 0.0;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        if (i != skip_anchor && !(cfg->disabled_anchor_mask & (1u << i)) && cfg->anchors[i].pin_xy) {
            sx_p += cfg->anchors[i].x; sy_p += cfg->anchors[i].y;
        }
    }
    double pin_cx = sx_p / (double)pinned_count;
    double pin_cy = sy_p / (double)pinned_count;
    double best_score = 1e18;

    if (n_vars > 0 && n_vars <= 15) {
        double seed_coords[8][UWB_NUM_ANCHORS][3];
        int n_seeds = 4;
        const double sf[4][2] = { {-1.0, -1.0}, {0.50, 0.50}, {0.75, 0.25}, {0.25, 0.75} };
        for (int s = 0; s < 4; s++) {
            memcpy(seed_coords[s], base_coords, sizeof(seed_coords[s]));
            if (s > 0) {
                for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
                    if (var_x[i] >= 0) seed_coords[s][i][0] = lx * sf[s][0];
                    if (var_y[i] >= 0) seed_coords[s][i][1] = ly * sf[s][1];
                    if (var_z[i] >= 0) seed_coords[s][i][2] = clamp_d(seed_coords[s][i][2] > 0.05 ? seed_coords[s][i][2] : lz * 0.5, 0.2, lz);
                }
            }
        }
        int first_free = -1;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (var_x[i] >= 0 || var_y[i] >= 0) { first_free = i; break; }
        }
        if (first_free >= 0) {
            int p_refs[2] = { -1, -1 };
            double best_sep = -1.0;
            for (int a = 0; a < UWB_NUM_ANCHORS; a++) {
                if (a == skip_anchor || !cfg->anchors[a].pin_xy) continue;
                int pa = uwb_pair_index(a, first_free);
                if (pa < 0 || !has_pair[pa]) continue;
                for (int b = a + 1; b < UWB_NUM_ANCHORS; b++) {
                    if (b == skip_anchor || !cfg->anchors[b].pin_xy) continue;
                    int pb = uwb_pair_index(b, first_free);
                    if (pb < 0 || !has_pair[pb]) continue;
                    double sep = hypot(cfg->anchors[a].x - cfg->anchors[b].x,
                                       cfg->anchors[a].y - cfg->anchors[b].y);
                    if (sep > best_sep) { best_sep = sep; p_refs[0] = a; p_refs[1] = b; }
                }
            }
            if (p_refs[0] >= 0 && p_refs[1] >= 0) {
                double cands[2][2];
                int pa = uwb_pair_index(p_refs[0], first_free);
                int pb = uwb_pair_index(p_refs[1], first_free);
                int nc = circle_intersect_seeds(&cfg->anchors[p_refs[0]], meas[pa],
                                                &cfg->anchors[p_refs[1]], meas[pb],
                                                base_coords[first_free][2], cands);
                for (int c = 0; c < nc && n_seeds < 8; c++) {
                    memcpy(seed_coords[n_seeds], base_coords, sizeof(seed_coords[n_seeds]));
                    if (var_x[first_free] >= 0) seed_coords[n_seeds][first_free][0] = clamp_d(cands[c][0], -1.5, lx + 1.5);
                    if (var_y[first_free] >= 0) seed_coords[n_seeds][first_free][1] = clamp_d(cands[c][1], -1.5, ly + 1.5);
                    n_seeds++;
                }
            }
        }

        const double huber_d = 0.15;
        for (int s = 0; s < n_seeds; s++) {
            double coords[UWB_NUM_ANCHORS][3];
            memcpy(coords, seed_coords[s], sizeof(coords));
            double cur_cost = eval_geom_cost(coords, has_pair, meas, pair_w);
            double lambda = 1e-2;
            for (int iter = 0; iter < 80; iter++) {
                double H[16][16], g[16];
                memset(H, 0, sizeof(H));
                memset(g, 0, sizeof(g));
                for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
                    for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
                        int p = uwb_pair_index(i, j);
                        if (p < 0 || !has_pair[p]) continue;
                        double dx = coords[i][0] - coords[j][0];
                        double dy = coords[i][1] - coords[j][1];
                        double dz = coords[i][2] - coords[j][2];
                        double d = fmax(1e-6, sqrt(dx * dx + dy * dy + dz * dz));
                        double r = d - meas[p];
                        double ar = fabs(r);
                        double w = pair_w[p] * ((ar <= huber_d) ? 1.0 : (huber_d / ar));
                        double jrow[16];
                        memset(jrow, 0, sizeof(jrow));
                        if (var_x[i] >= 0) jrow[var_x[i]] = dx / d;
                        if (var_y[i] >= 0) jrow[var_y[i]] = dy / d;
                        if (var_z[i] >= 0) jrow[var_z[i]] = dz / d;
                        if (var_x[j] >= 0) jrow[var_x[j]] = -dx / d;
                        if (var_y[j] >= 0) jrow[var_y[j]] = -dy / d;
                        if (var_z[j] >= 0) jrow[var_z[j]] = -dz / d;
                        for (int a = 0; a < n_vars; a++) {
                            if (jrow[a] == 0.0) continue;
                            g[a] += w * jrow[a] * r;
                            for (int b = 0; b < n_vars; b++) {
                                if (jrow[b] != 0.0) H[a][b] += w * jrow[a] * jrow[b];
                            }
                        }
                    }
                }
                for (int a = 0; a < n_vars; a++) { H[a][a] += lambda; g[a] = -g[a]; }
                double step[16];
                if (!solve_linear_nxn(n_vars, H, g, step)) { lambda *= 10.0; continue; }
                double cand[UWB_NUM_ANCHORS][3];
                memcpy(cand, coords, sizeof(cand));
                for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
                    if (var_x[i] >= 0) cand[i][0] = clamp_d(cand[i][0] + step[var_x[i]], -1.5, lx + 1.5);
                    if (var_y[i] >= 0) cand[i][1] = clamp_d(cand[i][1] + step[var_y[i]], -1.5, ly + 1.5);
                    if (var_z[i] >= 0) cand[i][2] = clamp_d(cand[i][2] + step[var_z[i]], 0.0, lz + 0.5);
                }
                double next_cost = eval_geom_cost(cand, has_pair, meas, pair_w);
                if (next_cost <= cur_cost) {
                    double sn = 0.0;
                    for (int a = 0; a < n_vars; a++) sn += step[a] * step[a];
                    memcpy(coords, cand, sizeof(coords));
                    cur_cost = next_cost;
                    lambda = fmax(1e-5, lambda * 0.4);
                    if (sqrt(sn) < 1e-5) break;
                } else {
                    lambda = fmin(1e4, lambda * 5.0);
                }
            }
            double oob = 0.0, cdist = 0.0;
            for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
                if (var_x[i] >= 0 || var_y[i] >= 0) {
                    double ox = fmax(0.0, -0.15 - coords[i][0]) + fmax(0.0, coords[i][0] - (lx + 0.15));
                    double oy = fmax(0.0, -0.15 - coords[i][1]) + fmax(0.0, coords[i][1] - (ly + 0.15));
                    oob += ox * ox + oy * oy;
                    cdist += (coords[i][0] - pin_cx) * (coords[i][0] - pin_cx) +
                             (coords[i][1] - pin_cy) * (coords[i][1] - pin_cy);
                }
            }
            double score = cur_cost + 1e-2 * oob + 1e-5 * cdist;
            if (score < best_score) {
                best_score = score;
                memcpy(best_coords, coords, sizeof(best_coords));
            }
        }
    }

    double sq = 0.0, max_err = 0.0;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            int p = uwb_pair_index(i, j);
            if (p >= 0 && has_pair[p]) {
                double d = dist3d(best_coords[i][0], best_coords[i][1], best_coords[i][2],
                                  best_coords[j][0], best_coords[j][1], best_coords[j][2]);
                double err_cm = (meas[p] - d) * 100.0;
                if (out_pair_res_cm) out_pair_res_cm[p] = err_cm;
                sq += err_cm * err_cm;
                if (fabs(err_cm) > max_err) max_err = fabs(err_cm);
            }
        }
    }
    if (out_coords) memcpy(out_coords, best_coords, sizeof(best_coords));
    if (out_rms_cm) *out_rms_cm = (used > 0) ? sqrt(sq / (double)used) : 0.0;
    if (out_max_err_cm) *out_max_err_cm = max_err;
    return true;
}

bool uwb_solve_autogeo(const UwbRoomConfig *cfg, const UwbPairBuf *pairs, UwbAutoGeomResult *out) {
    if (!cfg || !pairs || !out) return false;
    memset(out, 0, sizeof(*out));

    int pinned_count = 0, n_vars = 0;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        out->est_xy[i][0] = cfg->anchors[i].x;
        out->est_xy[i][1] = cfg->anchors[i].y;
        out->est_z[i]     = cfg->anchors[i].z;
        if (cfg->disabled_anchor_mask & (1u << i)) continue;
        if (cfg->anchors[i].pin_xy) pinned_count++;
        else n_vars += 2;
        if (!cfg->anchors[i].lock_z) n_vars++;
    }
    if (pinned_count < 2) {
        snprintf(out->status_msg, sizeof(out->status_msg), "PIN >=2 XY REFS (NOW %d)", pinned_count);
        return false;
    }

    double meas[UWB_NUM_PAIRS], pair_w[UWB_NUM_PAIRS], span_cm[UWB_NUM_PAIRS];
    bool has_pair[UWB_NUM_PAIRS];
    memset(has_pair, 0, sizeof(has_pair));
    memset(span_cm, 0, sizeof(span_cm));
    int anc_links[UWB_NUM_ANCHORS];
    memset(anc_links, 0, sizeof(anc_links));
    int used = 0;

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        if (cfg->disabled_anchor_mask & (1u << i)) continue;
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            if (cfg->disabled_anchor_mask & (1u << j)) continue;
            int p = uwb_pair_index(i, j);
            if (p < 0) continue;
            pair_w[p] = 1.0;
            if (cfg->ignored_pair_mask & (1u << p)) continue;
            if (cfg->cross_wall && is_north_wall(i) && is_north_wall(j)) continue;
            double d = 0.0, dmin = 0.0, dmax = 0.0;
            if (uwb_pair_stats(pairs, i, j, &d, &dmin, &dmax)) {
                double sc = (dmax - dmin) * 100.0;
                span_cm[p] = sc;
                if (cfg->auto_jitter_excl && cfg->jitter_thresh_cm > 0.0 &&
                    pairs->counts[p] >= 5 && sc > cfg->jitter_thresh_cm) {
                    continue;
                }
                double sig_m = 0.05;
                (void)uwb_pair_sigma(pairs, i, j, &sig_m);
                pair_w[p] = clamp_d(0.0025 / fmax(0.0004, sig_m * sig_m), 0.10, 4.0);
                double bias_m = 0.01 * (cfg->anchors[i].ant_delay_cm + cfg->anchors[j].ant_delay_cm);
                meas[p] = fmax(0.05, d + bias_m);
                has_pair[p] = true;
                anc_links[i]++;
                anc_links[j]++;
                used++;
            }
        }
    }
    out->used_pairs = used;
    if (used == 0) {
        snprintf(out->status_msg, sizeof(out->status_msg), "NO RING PAIRS (CONN A0 / LOAD CSV)");
        return false;
    }

    char missing_buf[24] = {0};
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        if ((cfg->disabled_anchor_mask & (1u << i)) || anc_links[i] > 0) continue;
        char tok[8];
        snprintf(tok, sizeof(tok), "%sA%d", missing_buf[0] ? "," : "", i);
        if (strlen(missing_buf) + strlen(tok) < sizeof(missing_buf)) strcat(missing_buf, tok);
    }

    if (n_vars > 0 && used < n_vars) {
        if (missing_buf[0]) {
            snprintf(out->status_msg, sizeof(out->status_msg), "NO RING FOR %s (%d/%d PAIRS)", missing_buf, used, n_vars);
        } else {
            snprintf(out->status_msg, sizeof(out->status_msg), "NEED >=%d PAIRS (HAVE %d)", n_vars, used);
        }
        return false;
    }

    /* Triangle inequality NLOS downweighting */
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            int p_ij = uwb_pair_index(i, j);
            if (!has_pair[p_ij]) continue;
            for (int k = 0; k < UWB_NUM_ANCHORS; k++) {
                if (k == i || k == j) continue;
                int p_ik = uwb_pair_index(i, k), p_jk = uwb_pair_index(j, k);
                if (!has_pair[p_ik] || !has_pair[p_jk]) continue;
                if (meas[p_ij] > meas[p_ik] + meas[p_jk] + 0.35) {
                    pair_w[p_ij] = fmin(pair_w[p_ij], 0.05);
                }
            }
        }
    }

    double best_coords[UWB_NUM_ANCHORS][3];
    if (!solve_geom_subset(cfg, has_pair, meas, pair_w, -1, -1, best_coords,
                           &out->rms_cm, &out->max_pair_err_cm, &used, &n_vars,
                           out->pair_residuals_cm)) {
        snprintf(out->status_msg, sizeof(out->status_msg), "AUTOGEO FAILED");
        return false;
    }
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        out->est_xy[i][0] = best_coords[i][0];
        out->est_xy[i][1] = best_coords[i][1];
        out->est_z[i]     = best_coords[i][2];
    }

    int worst_anc = -1; double worst_anc_rms = 1e9;
    int worst_pair = -1, wp_a = 0, wp_b = 0; double worst_pair_rms = 1e9;
    if (out->rms_cm >= 4.0) {
        for (int k = 0; k < UWB_NUM_ANCHORS; k++) {
            double sc[UWB_NUM_ANCHORS][3], srms = 0.0;
            if (solve_geom_subset(cfg, has_pair, meas, pair_w, k, -1, sc, &srms, NULL, NULL, NULL, NULL)) {
                if (srms < worst_anc_rms) { worst_anc_rms = srms; worst_anc = k; }
            }
        }
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
                int p = uwb_pair_index(i, j);
                if (p < 0 || !has_pair[p]) continue;
                double sc[UWB_NUM_ANCHORS][3], srms = 0.0;
                if (solve_geom_subset(cfg, has_pair, meas, pair_w, -1, p, sc, &srms, NULL, NULL, NULL, NULL)) {
                    if (srms < worst_pair_rms) { worst_pair_rms = srms; worst_pair = p; wp_a = i; wp_b = j; }
                }
            }
        }
    }

    char dtag[36] = {0};
    if (worst_anc >= 0 && worst_anc_rms < 0.65 * out->rms_cm && worst_anc_rms + 0.8 < worst_pair_rms) {
        snprintf(dtag, sizeof(dtag), " | CHK %s->%.1f", cfg->anchors[worst_anc].name, worst_anc_rms);
    } else if (worst_pair >= 0 && worst_pair_rms < 0.65 * out->rms_cm) {
        snprintf(dtag, sizeof(dtag), " | LNK %d-%d->%.1f", wp_a, wp_b, worst_pair_rms);
    } else if (missing_buf[0]) {
        snprintf(dtag, sizeof(dtag), " | NO TX %s", missing_buf);
    }

    out->converged = (used > 0 && out->rms_cm < 35.0);
    snprintf(out->status_msg, sizeof(out->status_msg),
             "%s %d/10 RMS %.1fCM%s",
             (n_vars == 0) ? "VERIFY" : (out->converged ? "AUTOGEO" : "HIGH RMS"),
             used, out->rms_cm, dtag);
    return out->converged;
}

/* ---------------- Acceleration-Aware Adaptive 6-DoF IEKF ---------------- */

typedef struct {
    int    anc_idx;
    double ax, ay, az;
    double rho_m;
    double inv_var_w;
} PseudoObs;

static double eval_4p_cost(
    const PseudoObs *obs, int n_obs,
    double x, double y, double z, double b,
    double rx, double ry, double rz,
    bool lock_z, double fixed_z, bool use_soft_z, double soft_z_w,
    bool has_z_prior, double z_prior, double z_prior_w
) {
    const double cauchy_s = 0.22;
    const double w_bar = 2.5;
    double cost = 0.0;
    for (int k = 0; k < n_obs; k++) {
        double d = fmax(1e-6, dist3d(x, y, z, obs[k].ax, obs[k].ay, obs[k].az));
        double r = d - (obs[k].rho_m + b);
        double s = r / cauchy_s;
        cost += 0.5 * obs[k].inv_var_w * cauchy_s * cauchy_s * log(1.0 + s * s);
    }
    if (!lock_z && use_soft_z)  { double dz = z - fixed_z; cost += 0.5 * soft_z_w * dz * dz; }
    if (!lock_z && has_z_prior) { double dz = z - z_prior; cost += 0.5 * z_prior_w * dz * dz; }
    if (x < -0.35)      cost += 0.5 * w_bar * (-0.35 - x) * (-0.35 - x);
    if (x > rx + 0.35)  cost += 0.5 * w_bar * (x - (rx + 0.35)) * (x - (rx + 0.35));
    if (y < -0.35)      cost += 0.5 * w_bar * (-0.35 - y) * (-0.35 - y);
    if (y > ry + 0.35)  cost += 0.5 * w_bar * (y - (ry + 0.35)) * (y - (ry + 0.35));
    if (z < -0.15)      cost += 0.5 * w_bar * (-0.15 - z) * (-0.15 - z);
    if (z > rz + 0.50)  cost += 0.5 * w_bar * (z - (rz + 0.50)) * (z - (rz + 0.50));
    return cost;
}

static bool solve_tdoa_4p_seed(
    const PseudoObs *obs, int n_obs,
    double rx, double ry, double rz,
    bool lock_z, double fixed_z,
    bool has_z_prior, double z_prior,
    double sx, double sy, double sz,
    double *out_x, double *out_y, double *out_z, double *out_b, double *out_cost
) {
    if (n_obs < 3) return false;
    double zmin = 1e9, zmax = -1e9;
    for (int k = 0; k < n_obs; k++) {
        if (obs[k].az < zmin) zmin = obs[k].az;
        if (obs[k].az > zmax) zmax = obs[k].az;
    }
    double z_spread = zmax - zmin;
    bool use_soft_z = !lock_z && (n_obs < 4 || z_spread < 0.55);
    double soft_z_w = (n_obs <= 3) ? 4.0 : (z_spread < 0.35 ? 0.65 : 0.14);
    double z_prior_w = has_z_prior ? 0.18 : 0.0;

    double x = clamp_d(sx, -1.0, rx + 1.0);
    double y = clamp_d(sy, -1.0, ry + 1.0);
    double z = lock_z ? fixed_z : clamp_d(sz, 0.0, rz + 0.5);
    double b = fmax(0.1, dist3d(x, y, z, obs[0].ax, obs[0].ay, obs[0].az) - obs[0].rho_m);
    double cur_cost = eval_4p_cost(obs, n_obs, x, y, z, b, rx, ry, rz, lock_z, fixed_z,
                                   use_soft_z, soft_z_w, has_z_prior, z_prior, z_prior_w);
    const double cauchy_s = 0.22;
    const double w_bar = 2.5;
    double lambda = 1e-2;

    for (int iter = 0; iter < 40; iter++) {
        double H[16][16], g[16];
        memset(H, 0, sizeof(H));
        memset(g, 0, sizeof(g));
        for (int k = 0; k < n_obs; k++) {
            double dx = x - obs[k].ax, dy = y - obs[k].ay, dz = z - obs[k].az;
            double d = fmax(1e-6, sqrt(dx * dx + dy * dy + dz * dz));
            double r = d - (obs[k].rho_m + b);
            double s = r / cauchy_s;
            double w = obs[k].inv_var_w / (1.0 + s * s);
            double jv[4] = { dx / d, dy / d, lock_z ? 0.0 : (dz / d), -1.0 };
            for (int a = 0; a < 4; a++) {
                g[a] += w * jv[a] * r;
                for (int c = 0; c < 4; c++) H[a][c] += w * jv[a] * jv[c];
            }
        }
        if (!lock_z && use_soft_z)  { H[2][2] += soft_z_w;  g[2] += soft_z_w * (z - fixed_z); }
        if (!lock_z && has_z_prior) { H[2][2] += z_prior_w; g[2] += z_prior_w * (z - z_prior); }
        if (x < -0.35)      { H[0][0] += w_bar; g[0] += w_bar * (x + 0.35); }
        if (x > rx + 0.35)  { H[0][0] += w_bar; g[0] += w_bar * (x - (rx + 0.35)); }
        if (y < -0.35)      { H[1][1] += w_bar; g[1] += w_bar * (y + 0.35); }
        if (y > ry + 0.35)  { H[1][1] += w_bar; g[1] += w_bar * (y - (ry + 0.35)); }
        if (!lock_z) {
            if (z < -0.15)     { H[2][2] += w_bar; g[2] += w_bar * (z + 0.15); }
            if (z > rz + 0.50) { H[2][2] += w_bar; g[2] += w_bar * (z - (rz + 0.50)); }
        }
        for (int a = 0; a < 4; a++) {
            H[a][a] += (a == 2 && lock_z) ? 1.0 : lambda;
            g[a] = (a == 2 && lock_z) ? 0.0 : -g[a];
        }
        double step[16];
        if (!solve_linear_nxn(4, H, g, step)) { lambda *= 10.0; continue; }
        double nx = clamp_d(x + step[0], -1.0, rx + 1.0);
        double ny = clamp_d(y + step[1], -1.0, ry + 1.0);
        double nz = lock_z ? fixed_z : clamp_d(z + step[2], 0.0, rz + 0.5);
        double nb = b + step[3];
        double nc = eval_4p_cost(obs, n_obs, nx, ny, nz, nb, rx, ry, rz, lock_z, fixed_z,
                                 use_soft_z, soft_z_w, has_z_prior, z_prior, z_prior_w);
        if (nc < cur_cost) {
            double dn = dist3d(nx, ny, nz, x, y, z) + fabs(nb - b);
            x = nx; y = ny; z = nz; b = nb; cur_cost = nc;
            lambda = fmax(1e-5, lambda * 0.4);
            if (dn < 1e-4) break;
        } else {
            lambda = fmin(1e3, lambda * 4.0);
        }
    }
    *out_x = x; *out_y = y; *out_z = z; *out_b = b; *out_cost = cur_cost;
    return true;
}

static bool solve_tdoa_4p_multi(
    const UwbRoomConfig *cfg,
    const PseudoObs *obs, int n_obs,
    const UwbDronePose *prev_pose, bool live_stream,
    double *out_x, double *out_y, double *out_z, double *out_b
) {
    double rx = fmax(1.0, cfg->room_lx), ry = fmax(1.0, cfg->room_ly), rz = fmax(1.0, cfg->room_lz);
    bool lock_z = cfg->lock_drone_z;
    double fixed_z = clamp_d(cfg->default_drone_z, 0.0, rz + 0.5);
    bool has_z_prior = live_stream && prev_pose && prev_pose->valid && !lock_z;
    double z_prior = has_z_prior ? prev_pose->z : fixed_z;

    double seeds[4][3] = {
        { rx * 0.50, ry * 0.50, fixed_z },
        { rx * 0.25, ry * 0.25, fixed_z },
        { rx * 0.75, ry * 0.75, fixed_z },
        { rx * 0.50, ry * 0.50, fixed_z }
    };
    int ns = 3;
    if (prev_pose && prev_pose->valid) {
        seeds[3][0] = prev_pose->x; seeds[3][1] = prev_pose->y; seeds[3][2] = prev_pose->z;
        ns = 4;
    }
    double best_c = 1e18;
    bool ok = false;
    for (int s = 0; s < ns; s++) {
        double cx = 0, cy = 0, cz = 0, cb = 0, cc = 0;
        if (solve_tdoa_4p_seed(obs, n_obs, rx, ry, rz, lock_z, fixed_z, has_z_prior, z_prior,
                               seeds[s][0], seeds[s][1], seeds[s][2], &cx, &cy, &cz, &cb, &cc)) {
            if (cc < best_c) { best_c = cc; *out_x = cx; *out_y = cy; *out_z = cz; *out_b = cb; ok = true; }
        }
    }
    return ok;
}

static bool solve_range_3p_seed(
    const PseudoObs *obs, int n_obs,
    double rx, double ry, double rz,
    bool lock_z, double fixed_z,
    double sx, double sy, double sz,
    double *out_x, double *out_y, double *out_z, double *out_cost
) {
    if (n_obs < 3) return false;
    double x = clamp_d(sx, -1.0, rx + 1.0);
    double y = clamp_d(sy, -1.0, ry + 1.0);
    double z = lock_z ? fixed_z : clamp_d(sz, 0.0, rz + 0.5);
    const double cauchy_s = 0.22;
    double lambda = 1e-2;
    for (int iter = 0; iter < 35; iter++) {
        double H[16][16], g[16];
        memset(H, 0, sizeof(H));
        memset(g, 0, sizeof(g));
        for (int k = 0; k < n_obs; k++) {
            double dx = x - obs[k].ax, dy = y - obs[k].ay, dz = z - obs[k].az;
            double d = fmax(1e-6, sqrt(dx * dx + dy * dy + dz * dz));
            double r = d - obs[k].rho_m;
            double s = r / cauchy_s;
            double w = obs[k].inv_var_w / (1.0 + s * s);
            double jv[3] = { dx / d, dy / d, lock_z ? 0.0 : (dz / d) };
            for (int a = 0; a < 3; a++) {
                g[a] += w * jv[a] * r;
                for (int c = 0; c < 3; c++) H[a][c] += w * jv[a] * jv[c];
            }
        }
        for (int a = 0; a < 3; a++) {
            H[a][a] += (a == 2 && lock_z) ? 1.0 : lambda;
            g[a] = (a == 2 && lock_z) ? 0.0 : -g[a];
        }
        double step[16];
        if (!solve_linear_nxn(3, H, g, step)) { lambda *= 10.0; continue; }
        x = clamp_d(x + step[0], -1.0, rx + 1.0);
        y = clamp_d(y + step[1], -1.0, ry + 1.0);
        z = lock_z ? fixed_z : clamp_d(z + step[2], 0.0, rz + 0.5);
        lambda = fmax(1e-5, lambda * 0.5);
        if (dist3d(step[0], step[1], lock_z ? 0.0 : step[2], 0, 0, 0) < 1e-4) break;
    }
    double cost = 0.0;
    for (int k = 0; k < n_obs; k++) {
        double r = dist3d(x, y, z, obs[k].ax, obs[k].ay, obs[k].az) - obs[k].rho_m;
        double s = r / cauchy_s;
        cost += 0.5 * obs[k].inv_var_w * cauchy_s * cauchy_s * log(1.0 + s * s);
    }
    *out_x = x; *out_y = y; *out_z = z; *out_cost = cost;
    return true;
}

static bool solve_range_3p_multi(
    const UwbRoomConfig *cfg,
    const PseudoObs *obs, int n_obs,
    const UwbDronePose *prev_pose,
    double *out_x, double *out_y, double *out_z
) {
    double rx = fmax(1.0, cfg->room_lx), ry = fmax(1.0, cfg->room_ly), rz = fmax(1.0, cfg->room_lz);
    bool lock_z = cfg->lock_drone_z;
    double fixed_z = clamp_d(cfg->default_drone_z, 0.0, rz + 0.5);
    double seeds[4][3] = {
        { rx * 0.50, ry * 0.50, fixed_z },
        { rx * 0.25, ry * 0.25, fixed_z },
        { rx * 0.75, ry * 0.75, fixed_z },
        { rx * 0.50, ry * 0.50, fixed_z }
    };
    int ns = 3;
    if (prev_pose && prev_pose->valid) {
        seeds[3][0] = prev_pose->x; seeds[3][1] = prev_pose->y; seeds[3][2] = prev_pose->z;
        ns = 4;
    }
    double best_c = 1e18;
    bool ok = false;
    for (int s = 0; s < ns; s++) {
        double cx = 0, cy = 0, cz = 0, cc = 0;
        if (solve_range_3p_seed(obs, n_obs, rx, ry, rz, lock_z, fixed_z,
                                seeds[s][0], seeds[s][1], seeds[s][2], &cx, &cy, &cz, &cc)) {
            if (cc < best_c) { best_c = cc; *out_x = cx; *out_y = cy; *out_z = cz; ok = true; }
        }
    }
    return ok;
}

bool uwb_solve_live_pose(
    const UwbRoomConfig *cfg,
    const UwbRawPacket *pkt,
    const UwbDronePose *prev_pose,
    UwbDronePose *out
) {
    if (!cfg || !pkt || !out) return false;
    memset(out, 0, sizeof(*out));
    out->seq = pkt->seq;
    out->solve_ns = pkt->rx_ns;

    double rx = fmax(1.0, cfg->room_lx);
    double ry = fmax(1.0, cfg->room_ly);
    double rz = fmax(1.0, cfg->room_lz);
    bool lock_z = cfg->lock_drone_z;
    double fixed_z = clamp_d(cfg->default_drone_z, 0.0, rz + 0.5);

    double dt_s = 0.0;
    bool live_stream = (prev_pose && prev_pose->valid && prev_pose->kf_init &&
                        prev_pose->solve_ns > 0 && pkt->rx_ns > prev_pose->solve_ns);
    if (live_stream) {
        dt_s = (double)(pkt->rx_ns - prev_pose->solve_ns) * 1e-9;
        if (dt_s <= 0.001 || dt_s > 1.5) live_stream = false;
    }

    if (pkt->kind == UWB_PKT_TDOA) {
        int ref_i = (pkt->tdoa_ref_idx >= 0 && pkt->tdoa_ref_idx < UWB_NUM_ANCHORS)
                        ? pkt->tdoa_ref_idx : cfg->ref_anchor_idx;
        if (ref_i < 0 || ref_i >= UWB_NUM_ANCHORS) ref_i = 0;
        const UwbAnchor *aref = &cfg->anchors[ref_i];

        int diff_idx[UWB_NUM_ANCHORS];
        double diff_rho[UWB_NUM_ANCHORS], diff_rvar[UWB_NUM_ANCHORS];
        int n_diff = 0;
        uint32_t used_mask = 0;
        if (!(cfg->disabled_anchor_mask & (1u << ref_i))) used_mask |= (1u << ref_i);

        int non_ref_usable = 0;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (i == ref_i || !(pkt->valid_mask & (1u << i))) continue;
            if (cfg->disabled_anchor_mask & (1u << i)) continue;
            if (cfg->auto_jitter_excl && cfg->anchors[i].health == UWB_HEALTH_JIT) continue;
            non_ref_usable++;
        }
        bool allow_jit_drop = (non_ref_usable >= 3);

        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (i == ref_i || !(pkt->valid_mask & (1u << i))) continue;
            if (cfg->disabled_anchor_mask & (1u << i)) continue;
            if (allow_jit_drop && cfg->auto_jitter_excl && cfg->anchors[i].health == UWB_HEALTH_JIT) continue;

            double base_m = dist3d(aref->x, aref->y, aref->z,
                                   cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z);
            double rho_m = (pkt->tdoa_diff_m[i] + 0.02 * cfg->anchors[i].ant_delay_cm) - base_m;
            double rvar = (prev_pose && prev_pose->kf_init && prev_pose->kf_r_var[i] > 1e-6)
                              ? clamp_d(prev_pose->kf_r_var[i], 0.0009, 0.25) : 0.0064;
            if (cfg->anchors[i].sample_count >= 5) {
                double sd = clamp_d(cfg->anchors[i].robust_sigma_cm * 0.01, 0.03, 0.45);
                rvar = fmax(rvar, sd * sd);
            }
            if (cfg->anchors[i].health >= UWB_HEALTH_NLOS) rvar = fmax(rvar, 0.0625);

            diff_idx[n_diff]  = i;
            diff_rho[n_diff]  = rho_m;
            diff_rvar[n_diff] = rvar;
            n_diff++;
            used_mask |= (1u << i);
        }
        if (n_diff < 2 || (!(used_mask & (1u << ref_i)) && n_diff < 3)) return false;

        double fx = 0, fy = 0, fz = fixed_z, fvx = 0, fvy = 0, fvz = 0;
        double P_post[6][6];
        memset(P_post, 0, sizeof(P_post));
        double used_rvar[UWB_NUM_ANCHORS];
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            used_rvar[i] = (prev_pose && prev_pose->kf_init && prev_pose->kf_r_var[i] > 1e-6)
                               ? clamp_d(prev_pose->kf_r_var[i], 0.0009, 0.25) : 0.0064;
        }
        double new_innov_lp[3] = {0, 0, 0};
        double new_motion = 0.0;
        int new_jump_streak = 0;

        if (!live_stream) {
            PseudoObs obs[UWB_NUM_ANCHORS];
            int n_obs = 0;
            if (used_mask & (1u << ref_i)) {
                obs[n_obs++] = (PseudoObs){ ref_i, aref->x, aref->y, aref->z, 0.0, 1.0 };
            }
            for (int k = 0; k < n_diff; k++) {
                int i = diff_idx[k];
                obs[n_obs++] = (PseudoObs){
                    i, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z,
                    diff_rho[k], clamp_d(0.0025 / diff_rvar[k], 0.04, 2.0)
                };
            }
            double bb = 0.0;
            if (!solve_tdoa_4p_multi(cfg, obs, n_obs, prev_pose, false, &fx, &fy, &fz, &bb)) return false;
            P_post[0][0] = 0.04; P_post[1][1] = 0.04; P_post[2][2] = lock_z ? 1e-8 : 0.0225;
            P_post[3][3] = 0.16; P_post[4][4] = 0.16; P_post[5][5] = lock_z ? 1e-8 : 0.09;
        } else {
            double x_prev[6] = {
                prev_pose->x, prev_pose->y, lock_z ? fixed_z : prev_pose->z,
                prev_pose->kf_vel[0], prev_pose->kf_vel[1], lock_z ? 0.0 : prev_pose->kf_vel[2]
            };
            double P_prev[6][6];
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) P_prev[r][c] = prev_pose->kf_P[r * 6 + c];
            if (!lock_z && P_prev[2][2] < 1e-5) { P_prev[2][2] = 0.16; P_prev[5][5] = 0.16; }

            /* 1) Peek at innovation changes relative to constant-position prediction for acceleration detection */
            double dx_pos[3] = { x_prev[0], x_prev[1], x_prev[2] };
            double dr_0 = fmax(1e-6, dist3d(dx_pos[0], dx_pos[1], dx_pos[2], aref->x, aref->y, aref->z));
            double nu0[UWB_NUM_ANCHORS], nu0_s[UWB_NUM_ANCHORS];
            double delta[UWB_NUM_ANCHORS], delta_s[UWB_NUM_ANCHORS];
            int nd = 0;
            for (int k = 0; k < n_diff; k++) {
                int i = diff_idx[k];
                double di_0 = fmax(1e-6, dist3d(dx_pos[0], dx_pos[1], dx_pos[2],
                                                cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z));
                nu0[k] = diff_rho[k] - (di_0 - dr_0);
                nu0_s[k] = nu0[k];
                if (prev_pose->residual_mask & (1u << i)) {
                    double prev_nu = -0.01 * prev_pose->residuals_cm[i];
                    delta[k] = nu0[k] - prev_nu;
                    delta_s[nd++] = delta[k];
                } else {
                    delta[k] = 0.0;
                }
            }
            double med_nu0 = median_small(nu0_s, n_diff);

            /* Quick 4x4 directional innovation step d_step[0..2] (Huber weighted, ignoring isolated NLOS spike) */
            double d_step[3] = {0, 0, 0};
            {
                double Hq[16][16], gq[16], solq[16];
                memset(Hq, 0, sizeof(Hq));
                memset(gq, 0, sizeof(gq));
                double ux0 = (dx_pos[0] - aref->x) / dr_0;
                double uy0 = (dx_pos[1] - aref->y) / dr_0;
                double uz0 = (dx_pos[2] - aref->z) / dr_0;
                for (int k = 0; k < n_diff; k++) {
                    int i = diff_idx[k];
                    double dxi = dx_pos[0] - cfg->anchors[i].x;
                    double dyi = dx_pos[1] - cfg->anchors[i].y;
                    double dzi = dx_pos[2] - cfg->anchors[i].z;
                    double di = fmax(1e-6, sqrt(dxi * dxi + dyi * dyi + dzi * dzi));
                    double yk = (nd >= n_diff && (prev_pose->residual_mask & (1u << i)))
                                    ? delta[k] : (nu0[k] - med_nu0);
                    double hw = (fabs(yk) <= 0.18) ? 1.0 : (0.18 / fabs(yk));
                    double jv[4] = {
                        dxi / di - ux0,
                        dyi / di - uy0,
                        lock_z ? 0.0 : (dzi / di - uz0),
                        -1.0
                    };
                    for (int a = 0; a < 4; a++) {
                        gq[a] += hw * jv[a] * yk;
                        for (int c = 0; c < 4; c++) Hq[a][c] += hw * jv[a] * jv[c];
                    }
                }
                Hq[0][0] += 0.25; Hq[1][1] += 0.25;
                Hq[2][2] += lock_z ? 1.0 : 0.45;
                Hq[3][3] += 0.20;
                if (solve_linear_nxn(4, Hq, gq, solq)) {
                    d_step[0] = clamp_d(solq[0], -1.5, 1.5);
                    d_step[1] = clamp_d(solq[1], -1.5, 1.5);
                    d_step[2] = lock_z ? 0.0 : clamp_d(solq[2], -0.8, 0.8);
                }
            }

            /* Directional EMA cancels random uncorrelated noise (static hover) & amplifies real thrust */
            for (int c = 0; c < 3; c++) {
                new_innov_lp[c] = 0.55 * prev_pose->kf_innov_lp[c] + 0.45 * d_step[c];
            }
            double speed_xy = hypot(x_prev[3], x_prev[4]);
            double lp_mag = hypot(new_innov_lp[0], new_innov_lp[1]);

            double second_delta = 0.0;
            if (nd >= 2) {
                double med_d = median_small(delta_s, nd);
                double da[UWB_NUM_ANCHORS];
                int dc = 0;
                for (int k = 0; k < n_diff; k++) {
                    int i = diff_idx[k];
                    if (prev_pose->residual_mask & (1u << i)) da[dc++] = fabs(delta[k] - med_d);
                }
                median_small(da, dc);
                second_delta = da[dc - 2];
            } else {
                double ca[UWB_NUM_ANCHORS];
                for (int k = 0; k < n_diff; k++) ca[k] = fabs(nu0[k] - med_nu0);
                if (n_diff >= 2) { median_small(ca, n_diff); second_delta = ca[n_diff - 2]; }
                else second_delta = ca[0];
            }

            double m_lp  = clamp_d((lp_mag - 0.025) / 0.10, 0.0, 1.0);
            double m_del = clamp_d((second_delta - 0.07) / 0.25, 0.0, 1.0);
            double m_vel = clamp_d((speed_xy - 0.18) / 1.00, 0.0, 1.0);
            double target_motion = fmax(m_lp, fmax(0.85 * m_del, 0.80 * m_vel));
            double alpha_m = (target_motion > prev_pose->kf_motion) ? 0.60 : 0.20;
            new_motion = clamp_d((1.0 - alpha_m) * prev_pose->kf_motion + alpha_m * target_motion, 0.0, 1.0);

            /* Adaptive tau_v & Q(dt): calm in hover, instantly responsive under acceleration */
            double tau_v = 0.45 + 2.05 * new_motion;
            double damp = exp(-dt_s / tau_v);
            double x_pred[6] = {
                clamp_d(x_prev[0] + x_prev[3] * dt_s, -1.0, rx + 1.0),
                clamp_d(x_prev[1] + x_prev[4] * dt_s, -1.0, ry + 1.0),
                lock_z ? fixed_z : clamp_d(x_prev[2] + x_prev[5] * dt_s, 0.0, rz + 0.5),
                x_prev[3] * damp,
                x_prev[4] * damp,
                lock_z ? 0.0 : (x_prev[5] * damp)
            };

            double F[6][6];
            memset(F, 0, sizeof(F));
            F[0][0] = 1.0; F[0][3] = dt_s;
            F[1][1] = 1.0; F[1][4] = dt_s;
            F[2][2] = lock_z ? 0.0 : 1.0; F[2][5] = lock_z ? 0.0 : dt_s;
            F[3][3] = damp; F[4][4] = damp; F[5][5] = lock_z ? 0.0 : damp;

            double FP[6][6], P_pred[6][6];
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) {
                    double s = 0.0;
                    for (int m = 0; m < 6; m++) s += F[r][m] * P_prev[m][c];
                    FP[r][c] = s;
                }
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) {
                    double s = 0.0;
                    for (int m = 0; m < 6; m++) s += FP[r][m] * F[c][m];
                    P_pred[r][c] = s;
                }

            double dt2 = dt_s * dt_s, dt3 = dt2 * dt_s;
            double q_xy = 0.25 + 15.75 * new_motion * new_motion;
            double q_z  = lock_z ? 0.0 : (0.12 + 1.88 * new_motion * new_motion);
            P_pred[0][0] += q_xy * dt3 / 3.0; P_pred[0][3] += q_xy * dt2 / 2.0;
            P_pred[3][0] += q_xy * dt2 / 2.0; P_pred[3][3] += q_xy * dt_s;
            P_pred[1][1] += q_xy * dt3 / 3.0; P_pred[1][4] += q_xy * dt2 / 2.0;
            P_pred[4][1] += q_xy * dt2 / 2.0; P_pred[4][4] += q_xy * dt_s;
            if (!lock_z) {
                P_pred[2][2] += q_z * dt3 / 3.0; P_pred[2][5] += q_z * dt2 / 2.0;
                P_pred[5][2] += q_z * dt2 / 2.0; P_pred[5][5] += q_z * dt_s;
            } else {
                for (int k = 0; k < 6; k++) { P_pred[2][k] = P_pred[k][2] = 0.0; P_pred[5][k] = P_pred[k][5] = 0.0; }
                P_pred[2][2] = 1e-8; P_pred[5][5] = 1e-8;
            }

            /* Recompute second_res against predicted pose */
            double dr_p = fmax(1e-6, dist3d(x_pred[0], x_pred[1], x_pred[2], aref->x, aref->y, aref->z));
            double nu_arr[UWB_NUM_ANCHORS], nu_s[UWB_NUM_ANCHORS];
            for (int k = 0; k < n_diff; k++) {
                int i = diff_idx[k];
                double di_p = fmax(1e-6, dist3d(x_pred[0], x_pred[1], x_pred[2],
                                                cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z));
                nu_arr[k] = diff_rho[k] - (di_p - dr_p);
                nu_s[k] = nu_arr[k];
            }
            double med_nu = median_small(nu_s, n_diff);
            double c_abs[UWB_NUM_ANCHORS];
            for (int k = 0; k < n_diff; k++) c_abs[k] = fabs(nu_arr[k] - med_nu);
            double second_res = c_abs[0];
            if (n_diff >= 2) { median_small(c_abs, n_diff); second_res = c_abs[n_diff - 2]; }

            if (second_delta > 0.55) new_jump_streak = prev_pose->kf_jump_streak + 1;
            else new_jump_streak = 0;

            if (second_delta > 0.85 || (second_delta > 0.55 && new_jump_streak >= 2)) {
                PseudoObs jobs[UWB_NUM_ANCHORS];
                int n_jobs = 0;
                if (used_mask & (1u << ref_i)) {
                    jobs[n_jobs++] = (PseudoObs){ ref_i, aref->x, aref->y, aref->z, 0.0, 1.0 };
                }
                for (int k = 0; k < n_diff; k++) {
                    int i = diff_idx[k];
                    jobs[n_jobs++] = (PseudoObs){
                        i, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z,
                        diff_rho[k], clamp_d(0.0025 / diff_rvar[k], 0.04, 2.0)
                    };
                }
                double jx = 0, jy = 0, jz = fixed_z, jb = 0;
                if (solve_tdoa_4p_multi(cfg, jobs, n_jobs, prev_pose, false, &jx, &jy, &jz, &jb)) {
                    x_pred[0] = jx; x_pred[1] = jy; x_pred[2] = lock_z ? fixed_z : jz;
                    x_pred[3] = 0.0; x_pred[4] = 0.0; x_pred[5] = 0.0;
                    memset(P_pred, 0, sizeof(P_pred));
                    P_pred[0][0] = 0.16; P_pred[1][1] = 0.16; P_pred[2][2] = lock_z ? 1e-8 : 0.09;
                    P_pred[3][3] = 0.64; P_pred[4][4] = 0.64; P_pred[5][5] = lock_z ? 1e-8 : 0.25;
                    new_motion = 1.0;
                    dr_p = fmax(1e-6, dist3d(x_pred[0], x_pred[1], x_pred[2], aref->x, aref->y, aref->z));
                    for (int k = 0; k < n_diff; k++) {
                        int i = diff_idx[k];
                        double di_p = fmax(1e-6, dist3d(x_pred[0], x_pred[1], x_pred[2],
                                                        cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z));
                        nu_arr[k] = diff_rho[k] - (di_p - dr_p);
                        nu_s[k] = nu_arr[k];
                    }
                    med_nu = median_small(nu_s, n_diff);
                    for (int k = 0; k < n_diff; k++) c_abs[k] = fabs(nu_arr[k] - med_nu);
                    second_res = (n_diff >= 2) ? (median_small(c_abs, n_diff), c_abs[n_diff - 2]) : c_abs[0];
                }
            }

            double P_pad[16][16], Lambda_p[16][16];
            memset(P_pad, 0, sizeof(P_pad));
            for (int r = 0; r < 6; r++) {
                for (int c = 0; c < 6; c++) P_pad[r][c] = P_pred[r][c];
                P_pad[r][r] = fmax(P_pad[r][r], 1e-8);
            }
            if (!invert_nxn(6, P_pad, Lambda_p)) {
                memset(Lambda_p, 0, sizeof(Lambda_p));
                for (int r = 0; r < 6; r++) Lambda_p[r][r] = 1.0 / fmax(1e-4, P_pad[r][r]);
            }

            double X[6];
            memcpy(X, x_pred, sizeof(X));
            double b = clamp_d(med_nu, -0.35, 0.35);
            const double w_b = 1.0 / (0.22 * 0.22);
            double H_final[16][16];
            memset(H_final, 0, sizeof(H_final));

            for (int iter = 0; iter < 7; iter++) {
                double H[16][16], g[16];
                memset(H, 0, sizeof(H));
                memset(g, 0, sizeof(g));
                for (int r = 0; r < 6; r++) {
                    double dr = X[r] - x_pred[r];
                    for (int c = 0; c < 6; c++) {
                        H[r][c] += Lambda_p[r][c];
                        g[c] += Lambda_p[r][c] * dr;
                    }
                }
                H[6][6] += w_b;
                g[6] += w_b * b;

                double dx0 = X[0] - aref->x, dy0 = X[1] - aref->y, dz0 = X[2] - aref->z;
                double d0 = fmax(1e-6, sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0));
                for (int k = 0; k < n_diff; k++) {
                    int i = diff_idx[k];
                    double dxi = X[0] - cfg->anchors[i].x;
                    double dyi = X[1] - cfg->anchors[i].y;
                    double dzi = X[2] - cfg->anchors[i].z;
                    double di = fmax(1e-6, sqrt(dxi * dxi + dyi * dyi + dzi * dzi));
                    double res = (di - d0) - (diff_rho[k] + b);
                    double sig = sqrt(diff_rvar[k]);
                    double gate = fmax(2.2 * sig, 1.5 * second_res);
                    double s = fabs(res) / gate;
                    /* Smooth Cauchy IRLS — zero sudden hard cutoff cliff! */
                    double rob_w = 1.0 / (1.0 + s * s);
                    double w = rob_w / diff_rvar[k];
                    double jv[7] = {
                        dxi / di - dx0 / d0,
                        dyi / di - dy0 / d0,
                        lock_z ? 0.0 : (dzi / di - dz0 / d0),
                        0.0, 0.0, 0.0, -1.0
                    };
                    for (int r = 0; r < 7; r++) {
                        if (jv[r] == 0.0) continue;
                        g[r] += w * jv[r] * res;
                        for (int c = 0; c < 7; c++) if (jv[c] != 0.0) H[r][c] += w * jv[r] * jv[c];
                    }
                }
                if (lock_z) {
                    for (int k = 0; k < 7; k++) { H[2][k] = H[k][2] = 0.0; H[5][k] = H[k][5] = 0.0; }
                    H[2][2] = 1.0; H[5][5] = 1.0; g[2] = 0.0; g[5] = 0.0;
                }
                memcpy(H_final, H, sizeof(H_final));
                for (int r = 0; r < 7; r++) H[r][r] += 1e-4;
                double rhs[16], step[16];
                for (int r = 0; r < 7; r++) rhs[r] = -g[r];
                if (!solve_linear_nxn(7, H, rhs, step)) break;
                double sn = sqrt(step[0] * step[0] + step[1] * step[1] + step[2] * step[2]);
                double sc = (sn > 1.2) ? (1.2 / sn) : 1.0;
                X[0] = clamp_d(X[0] + sc * step[0], -1.0, rx + 1.0);
                X[1] = clamp_d(X[1] + sc * step[1], -1.0, ry + 1.0);
                X[2] = lock_z ? fixed_z : clamp_d(X[2] + sc * step[2], 0.0, rz + 0.5);
                X[3] = clamp_d(X[3] + step[3], -15.0, 15.0);
                X[4] = clamp_d(X[4] + step[4], -15.0, 15.0);
                X[5] = lock_z ? 0.0 : clamp_d(X[5] + step[5], -6.0, 6.0);
                b = clamp_d(b + step[6], -0.60, 0.60);
                if (sn < 2e-4) break;
            }
            fx = X[0]; fy = X[1]; fz = X[2];
            fvx = X[3]; fvy = X[4]; fvz = X[5];

            double Hinv[16][16];
            if (invert_nxn(7, H_final, Hinv)) {
                for (int r = 0; r < 6; r++)
                    for (int c = 0; c < 6; c++) P_post[r][c] = Hinv[r][c];
            } else {
                memcpy(P_post, P_pred, sizeof(P_post));
            }
            if (lock_z) {
                for (int k = 0; k < 6; k++) { P_post[2][k] = P_post[k][2] = 0.0; P_post[5][k] = P_post[k][5] = 0.0; }
                P_post[2][2] = 1e-8; P_post[5][5] = 1e-8;
            }
        }

        out->x = fx; out->y = fy; out->z = fz;
        out->kf_init = true;
        out->kf_vel[0] = fvx; out->kf_vel[1] = fvy; out->kf_vel[2] = fvz;
        for (int r = 0; r < 6; r++)
            for (int c = 0; c < 6; c++) out->kf_P[r * 6 + c] = P_post[r][c];
        out->kf_innov_lp[0] = new_innov_lp[0];
        out->kf_innov_lp[1] = new_innov_lp[1];
        out->kf_innov_lp[2] = new_innov_lp[2];
        out->kf_motion = new_motion;
        out->kf_jump_streak = new_jump_streak;

        double dr_raw = dist3d(out->x, out->y, out->z, aref->x, aref->y, aref->z);
        double sq = 0.0;
        int cnt = 0;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            out->kf_r_var[i] = used_rvar[i];
            if (i == ref_i || !(pkt->valid_mask & (1u << i))) continue;
            double dt = dist3d(out->x, out->y, out->z, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z);
            double base_m = dist3d(aref->x, aref->y, aref->z, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z);
            double net_diff_m = (pkt->tdoa_diff_m[i] + 0.02 * cfg->anchors[i].ant_delay_cm) - base_m;
            double res_m = (dt - dr_raw) - net_diff_m;
            out->residuals_cm[i] = res_m * 100.0;
            out->residual_mask |= (1u << i);
            out->kf_r_var[i] = clamp_d(0.92 * used_rvar[i] + 0.08 * fmin(res_m * res_m, 0.36), 0.0009, 0.25);
            if (used_mask & (1u << i)) { sq += res_m * res_m; cnt++; }
        }
        int used_total = 0;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) if (used_mask & (1u << i)) used_total++;
        out->valid = true;
        out->used_anchors = used_total;
        out->rms_cm = (cnt > 0) ? sqrt(sq / (double)cnt) * 100.0 : 0.0;
        out->mode = (!lock_z && out->used_anchors >= 4) ? UWB_MODE_3D : UWB_MODE_25D;
        return true;
    }

    if (pkt->kind == UWB_PKT_RTAG || pkt->kind == UWB_PKT_SEQ5) {
        int rng_idx[UWB_NUM_ANCHORS];
        double rng_m[UWB_NUM_ANCHORS], rng_var[UWB_NUM_ANCHORS];
        int n_rng = 0;
        uint32_t used_mask = 0;
        int usable = 0;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (!(pkt->valid_mask & (1u << i))) continue;
            if (cfg->disabled_anchor_mask & (1u << i)) continue;
            if (cfg->auto_jitter_excl && cfg->anchors[i].health == UWB_HEALTH_JIT) continue;
            usable++;
        }
        bool allow_jit_drop = (usable >= 4);

        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (!(pkt->valid_mask & (1u << i))) continue;
            if (cfg->disabled_anchor_mask & (1u << i)) continue;
            if (allow_jit_drop && cfg->auto_jitter_excl && cfg->anchors[i].health == UWB_HEALTH_JIT) continue;
            double meas = fmax(0.05, pkt->range_m[i] + 0.01 * cfg->anchors[i].ant_delay_cm);
            double rvar = (prev_pose && prev_pose->kf_init && prev_pose->kf_r_var[i] > 1e-6)
                              ? clamp_d(prev_pose->kf_r_var[i], 0.0009, 0.25) : 0.0064;
            if (cfg->anchors[i].sample_count >= 5) {
                double sd = clamp_d(cfg->anchors[i].robust_sigma_cm * 0.01, 0.03, 0.45);
                rvar = fmax(rvar, sd * sd);
            }
            if (cfg->anchors[i].health >= UWB_HEALTH_NLOS) rvar = fmax(rvar, 0.0625);
            rng_idx[n_rng] = i;
            rng_m[n_rng]   = meas;
            rng_var[n_rng] = rvar;
            n_rng++;
            used_mask |= (1u << i);
        }
        if (n_rng < 3) return false;

        double fx = 0, fy = 0, fz = fixed_z, fvx = 0, fvy = 0, fvz = 0;
        double P_post[6][6];
        memset(P_post, 0, sizeof(P_post));
        double used_rvar[UWB_NUM_ANCHORS];
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            used_rvar[i] = (prev_pose && prev_pose->kf_init && prev_pose->kf_r_var[i] > 1e-6)
                               ? clamp_d(prev_pose->kf_r_var[i], 0.0009, 0.25) : 0.0064;
        }
        double new_innov_lp[3] = {0, 0, 0};
        double new_motion = 0.0;
        int new_jump_streak = 0;

        if (!live_stream) {
            PseudoObs obs[UWB_NUM_ANCHORS];
            for (int k = 0; k < n_rng; k++) {
                int i = rng_idx[k];
                obs[k] = (PseudoObs){
                    i, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z,
                    rng_m[k], clamp_d(0.0025 / rng_var[k], 0.04, 2.0)
                };
            }
            if (!solve_range_3p_multi(cfg, obs, n_rng, prev_pose, &fx, &fy, &fz)) return false;
            P_post[0][0] = 0.04; P_post[1][1] = 0.04; P_post[2][2] = lock_z ? 1e-8 : 0.0225;
            P_post[3][3] = 0.16; P_post[4][4] = 0.16; P_post[5][5] = lock_z ? 1e-8 : 0.09;
        } else {
            double x_prev[6] = {
                prev_pose->x, prev_pose->y, lock_z ? fixed_z : prev_pose->z,
                prev_pose->kf_vel[0], prev_pose->kf_vel[1], lock_z ? 0.0 : prev_pose->kf_vel[2]
            };
            double P_prev[6][6];
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) P_prev[r][c] = prev_pose->kf_P[r * 6 + c];
            if (!lock_z && P_prev[2][2] < 1e-5) { P_prev[2][2] = 0.16; P_prev[5][5] = 0.16; }

            /* Peek inter-frame range residual change (same convention as residuals_cm: rng_m - d) */
            double nu0[UWB_NUM_ANCHORS], delta[UWB_NUM_ANCHORS], delta_s[UWB_NUM_ANCHORS];
            int nd = 0;
            for (int k = 0; k < n_rng; k++) {
                int i = rng_idx[k];
                double di_0 = fmax(1e-6, dist3d(x_prev[0], x_prev[1], x_prev[2],
                                                cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z));
                nu0[k] = rng_m[k] - di_0;
                if (prev_pose->residual_mask & (1u << i)) {
                    double prev_nu = 0.01 * prev_pose->residuals_cm[i];
                    delta[k] = nu0[k] - prev_nu;
                    delta_s[nd++] = delta[k];
                } else {
                    delta[k] = nu0[k];
                }
            }

            /* Quick 3x3 Gauss-Newton innovation step for RTAG/SEQ5 */
            double d_step[3] = {0, 0, 0};
            {
                double Hq[16][16], gq[16], solq[16];
                memset(Hq, 0, sizeof(Hq));
                memset(gq, 0, sizeof(gq));
                for (int k = 0; k < n_rng; k++) {
                    int i = rng_idx[k];
                    double dxi = x_prev[0] - cfg->anchors[i].x;
                    double dyi = x_prev[1] - cfg->anchors[i].y;
                    double dzi = x_prev[2] - cfg->anchors[i].z;
                    double di = fmax(1e-6, sqrt(dxi * dxi + dyi * dyi + dzi * dzi));
                    double yk = -delta[k]; /* since rng_m - d increased => d should increase */
                    double hw = (fabs(yk) <= 0.18) ? 1.0 : (0.18 / fabs(yk));
                    double jv[3] = { dxi / di, dyi / di, lock_z ? 0.0 : (dzi / di) };
                    for (int a = 0; a < 3; a++) {
                        gq[a] += hw * jv[a] * yk;
                        for (int c = 0; c < 3; c++) Hq[a][c] += hw * jv[a] * jv[c];
                    }
                }
                Hq[0][0] += 0.25; Hq[1][1] += 0.25;
                Hq[2][2] += lock_z ? 1.0 : 0.45;
                if (solve_linear_nxn(3, Hq, gq, solq)) {
                    d_step[0] = clamp_d(-solq[0], -1.5, 1.5);
                    d_step[1] = clamp_d(-solq[1], -1.5, 1.5);
                    d_step[2] = lock_z ? 0.0 : clamp_d(-solq[2], -0.8, 0.8);
                }
            }

            for (int c = 0; c < 3; c++) {
                new_innov_lp[c] = 0.55 * prev_pose->kf_innov_lp[c] + 0.45 * d_step[c];
            }
            double speed_xy = hypot(x_prev[3], x_prev[4]);
            double lp_mag = hypot(new_innov_lp[0], new_innov_lp[1]);

            double second_delta = 0.0;
            {
                double da[UWB_NUM_ANCHORS];
                for (int k = 0; k < n_rng; k++) da[k] = fabs(delta[k]);
                if (n_rng >= 2) { median_small(da, n_rng); second_delta = da[n_rng - 2]; }
                else second_delta = da[0];
            }
            (void)delta_s;

            double m_lp  = clamp_d((lp_mag - 0.025) / 0.10, 0.0, 1.0);
            double m_del = clamp_d((second_delta - 0.07) / 0.25, 0.0, 1.0);
            double m_vel = clamp_d((speed_xy - 0.18) / 1.00, 0.0, 1.0);
            double target_motion = fmax(m_lp, fmax(0.85 * m_del, 0.80 * m_vel));
            double alpha_m = (target_motion > prev_pose->kf_motion) ? 0.60 : 0.20;
            new_motion = clamp_d((1.0 - alpha_m) * prev_pose->kf_motion + alpha_m * target_motion, 0.0, 1.0);

            double tau_v = 0.45 + 2.05 * new_motion;
            double damp = exp(-dt_s / tau_v);
            double x_pred[6] = {
                clamp_d(x_prev[0] + x_prev[3] * dt_s, -1.0, rx + 1.0),
                clamp_d(x_prev[1] + x_prev[4] * dt_s, -1.0, ry + 1.0),
                lock_z ? fixed_z : clamp_d(x_prev[2] + x_prev[5] * dt_s, 0.0, rz + 0.5),
                x_prev[3] * damp,
                x_prev[4] * damp,
                lock_z ? 0.0 : (x_prev[5] * damp)
            };

            double F[6][6];
            memset(F, 0, sizeof(F));
            F[0][0] = 1.0; F[0][3] = dt_s;
            F[1][1] = 1.0; F[1][4] = dt_s;
            F[2][2] = lock_z ? 0.0 : 1.0; F[2][5] = lock_z ? 0.0 : dt_s;
            F[3][3] = damp; F[4][4] = damp; F[5][5] = lock_z ? 0.0 : damp;

            double FP[6][6], P_pred[6][6];
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) {
                    double s = 0.0;
                    for (int m = 0; m < 6; m++) s += F[r][m] * P_prev[m][c];
                    FP[r][c] = s;
                }
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) {
                    double s = 0.0;
                    for (int m = 0; m < 6; m++) s += FP[r][m] * F[c][m];
                    P_pred[r][c] = s;
                }

            double dt2 = dt_s * dt_s, dt3 = dt2 * dt_s;
            double q_xy = 0.25 + 15.75 * new_motion * new_motion;
            double q_z  = lock_z ? 0.0 : (0.12 + 1.88 * new_motion * new_motion);
            P_pred[0][0] += q_xy * dt3 / 3.0; P_pred[0][3] += q_xy * dt2 / 2.0;
            P_pred[3][0] += q_xy * dt2 / 2.0; P_pred[3][3] += q_xy * dt_s;
            P_pred[1][1] += q_xy * dt3 / 3.0; P_pred[1][4] += q_xy * dt2 / 2.0;
            P_pred[4][1] += q_xy * dt2 / 2.0; P_pred[4][4] += q_xy * dt_s;
            if (!lock_z) {
                P_pred[2][2] += q_z * dt3 / 3.0; P_pred[2][5] += q_z * dt2 / 2.0;
                P_pred[5][2] += q_z * dt2 / 2.0; P_pred[5][5] += q_z * dt_s;
            } else {
                for (int k = 0; k < 6; k++) { P_pred[2][k] = P_pred[k][2] = 0.0; P_pred[5][k] = P_pred[k][5] = 0.0; }
                P_pred[2][2] = 1e-8; P_pred[5][5] = 1e-8;
            }

            if (second_delta > 0.55) new_jump_streak = prev_pose->kf_jump_streak + 1;
            else new_jump_streak = 0;

            if (second_delta > 0.85 || (second_delta > 0.55 && new_jump_streak >= 2)) {
                PseudoObs obs[UWB_NUM_ANCHORS];
                for (int k = 0; k < n_rng; k++) {
                    int i = rng_idx[k];
                    obs[k] = (PseudoObs){
                        i, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z,
                        rng_m[k], clamp_d(0.0025 / rng_var[k], 0.04, 2.0)
                    };
                }
                double jx = 0, jy = 0, jz = fixed_z;
                if (solve_range_3p_multi(cfg, obs, n_rng, prev_pose, &jx, &jy, &jz)) {
                    x_pred[0] = jx; x_pred[1] = jy; x_pred[2] = lock_z ? fixed_z : jz;
                    x_pred[3] = 0.0; x_pred[4] = 0.0; x_pred[5] = 0.0;
                    memset(P_pred, 0, sizeof(P_pred));
                    P_pred[0][0] = 0.16; P_pred[1][1] = 0.16; P_pred[2][2] = lock_z ? 1e-8 : 0.09;
                    P_pred[3][3] = 0.64; P_pred[4][4] = 0.64; P_pred[5][5] = lock_z ? 1e-8 : 0.25;
                    new_motion = 1.0;
                }
            }

            double c_abs[UWB_NUM_ANCHORS];
            for (int k = 0; k < n_rng; k++) {
                int i = rng_idx[k];
                double di_p = fmax(1e-6, dist3d(x_pred[0], x_pred[1], x_pred[2],
                                                cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z));
                c_abs[k] = fabs(rng_m[k] - di_p);
            }
            double second_res = (n_rng >= 2) ? (median_small(c_abs, n_rng), c_abs[n_rng - 2]) : c_abs[0];

            double P_pad[16][16], Lambda_p[16][16];
            memset(P_pad, 0, sizeof(P_pad));
            for (int r = 0; r < 6; r++) {
                for (int c = 0; c < 6; c++) P_pad[r][c] = P_pred[r][c];
                P_pad[r][r] = fmax(P_pad[r][r], 1e-8);
            }
            if (!invert_nxn(6, P_pad, Lambda_p)) {
                memset(Lambda_p, 0, sizeof(Lambda_p));
                for (int r = 0; r < 6; r++) Lambda_p[r][r] = 1.0 / fmax(1e-4, P_pad[r][r]);
            }

            double X[6];
            memcpy(X, x_pred, sizeof(X));
            double H_final[16][16];
            memset(H_final, 0, sizeof(H_final));

            for (int iter = 0; iter < 7; iter++) {
                double H[16][16], g[16];
                memset(H, 0, sizeof(H));
                memset(g, 0, sizeof(g));
                for (int r = 0; r < 6; r++) {
                    double dr = X[r] - x_pred[r];
                    for (int c = 0; c < 6; c++) {
                        H[r][c] += Lambda_p[r][c];
                        g[c] += Lambda_p[r][c] * dr;
                    }
                }
                for (int k = 0; k < n_rng; k++) {
                    int i = rng_idx[k];
                    double dxi = X[0] - cfg->anchors[i].x;
                    double dyi = X[1] - cfg->anchors[i].y;
                    double dzi = X[2] - cfg->anchors[i].z;
                    double di = fmax(1e-6, sqrt(dxi * dxi + dyi * dyi + dzi * dzi));
                    double res = di - rng_m[k];
                    double sig = sqrt(rng_var[k]);
                    double gate = fmax(2.2 * sig, 1.5 * second_res);
                    double s = fabs(res) / gate;
                    double rob_w = 1.0 / (1.0 + s * s);
                    double w = rob_w / rng_var[k];
                    double jv[6] = { dxi / di, dyi / di, lock_z ? 0.0 : (dzi / di), 0, 0, 0 };
                    for (int r = 0; r < 6; r++) {
                        if (jv[r] == 0.0) continue;
                        g[r] += w * jv[r] * res;
                        for (int c = 0; c < 6; c++) if (jv[c] != 0.0) H[r][c] += w * jv[r] * jv[c];
                    }
                }
                if (lock_z) {
                    for (int k = 0; k < 6; k++) { H[2][k] = H[k][2] = 0.0; H[5][k] = H[k][5] = 0.0; }
                    H[2][2] = 1.0; H[5][5] = 1.0; g[2] = 0.0; g[5] = 0.0;
                }
                memcpy(H_final, H, sizeof(H_final));
                for (int r = 0; r < 6; r++) H[r][r] += 1e-4;
                double rhs[16], step[16];
                for (int r = 0; r < 6; r++) rhs[r] = -g[r];
                if (!solve_linear_nxn(6, H, rhs, step)) break;
                double sn = sqrt(step[0] * step[0] + step[1] * step[1] + step[2] * step[2]);
                double sc = (sn > 1.2) ? (1.2 / sn) : 1.0;
                X[0] = clamp_d(X[0] + sc * step[0], -1.0, rx + 1.0);
                X[1] = clamp_d(X[1] + sc * step[1], -1.0, ry + 1.0);
                X[2] = lock_z ? fixed_z : clamp_d(X[2] + sc * step[2], 0.0, rz + 0.5);
                X[3] = clamp_d(X[3] + step[3], -15.0, 15.0);
                X[4] = clamp_d(X[4] + step[4], -15.0, 15.0);
                X[5] = lock_z ? 0.0 : clamp_d(X[5] + step[5], -6.0, 6.0);
                if (sn < 2e-4) break;
            }
            fx = X[0]; fy = X[1]; fz = X[2];
            fvx = X[3]; fvy = X[4]; fvz = X[5];

            double Hinv[16][16];
            if (invert_nxn(6, H_final, Hinv)) {
                for (int r = 0; r < 6; r++)
                    for (int c = 0; c < 6; c++) P_post[r][c] = Hinv[r][c];
            } else {
                memcpy(P_post, P_pred, sizeof(P_post));
            }
            if (lock_z) {
                for (int k = 0; k < 6; k++) { P_post[2][k] = P_post[k][2] = 0.0; P_post[5][k] = P_post[k][5] = 0.0; }
                P_post[2][2] = 1e-8; P_post[5][5] = 1e-8;
            }
        }

        out->x = fx; out->y = fy; out->z = fz;
        out->kf_init = true;
        out->kf_vel[0] = fvx; out->kf_vel[1] = fvy; out->kf_vel[2] = fvz;
        for (int r = 0; r < 6; r++)
            for (int c = 0; c < 6; c++) out->kf_P[r * 6 + c] = P_post[r][c];
        out->kf_innov_lp[0] = new_innov_lp[0];
        out->kf_innov_lp[1] = new_innov_lp[1];
        out->kf_innov_lp[2] = new_innov_lp[2];
        out->kf_motion = new_motion;
        out->kf_jump_streak = new_jump_streak;

        double sq = 0.0;
        int cnt = 0;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            out->kf_r_var[i] = used_rvar[i];
            if (!(pkt->valid_mask & (1u << i))) continue;
            double d = dist3d(out->x, out->y, out->z, cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z);
            double meas = fmax(0.05, pkt->range_m[i] + 0.01 * cfg->anchors[i].ant_delay_cm);
            double res_m = meas - d;
            out->residuals_cm[i] = res_m * 100.0;
            out->residual_mask |= (1u << i);
            out->kf_r_var[i] = clamp_d(0.92 * used_rvar[i] + 0.08 * fmin(res_m * res_m, 0.36), 0.0009, 0.25);
            if (used_mask & (1u << i)) { sq += res_m * res_m; cnt++; }
        }
        out->valid = true;
        out->used_anchors = n_rng;
        out->rms_cm = (cnt > 0) ? sqrt(sq / (double)cnt) * 100.0 : 0.0;
        out->mode = (!lock_z && n_rng >= 4) ? UWB_MODE_3D : UWB_MODE_25D;
        return true;
    }

    return false;
}

void uwb_update_diag(UwbRoomConfig *cfg, UwbDiagBuf *diag, const UwbDronePose *pose) {
    if (!cfg || !diag || !pose || !pose->valid) return;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        if (cfg->disabled_anchor_mask & (1u << i)) {
            cfg->anchors[i].health = UWB_HEALTH_IDLE;
            continue;
        }
        if (!(pose->residual_mask & (1u << i))) continue;

        double rm = pose->residuals_cm[i] * 0.01;
        int h = diag->heads[i];
        diag->res_m[i][h] = rm;
        diag->heads[i] = (h + 1) % UWB_DIAG_WIN;
        if (diag->counts[i] < UWB_DIAG_WIN) diag->counts[i]++;

        int n = diag->counts[i];
        double med = median_arr(diag->res_m[i], n);
        double devs[UWB_DIAG_WIN];
        double vmin = diag->res_m[i][0], vmax = diag->res_m[i][0];
        for (int k = 0; k < n; k++) {
            double v = diag->res_m[i][k];
            devs[k] = fabs(v - med);
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
        }
        double mad = median_arr(devs, n);
        double sigma = fmax(0.03, 1.4826 * mad);

        cfg->anchors[i].sample_count = n;
        cfg->anchors[i].signed_median_cm = med * 100.0;
        cfg->anchors[i].robust_sigma_cm = sigma * 100.0;
        cfg->anchors[i].latest_res_cm = rm * 100.0;
        cfg->anchors[i].res_min_cm = vmin * 100.0;
        cfg->anchors[i].res_max_cm = vmax * 100.0;
        cfg->anchors[i].res_span_cm = (vmax - vmin) * 100.0;

        bool was_jit = (cfg->anchors[i].health == UWB_HEALTH_JIT);
        if (cfg->auto_jitter_excl && cfg->jitter_thresh_cm > 0.0 && n >= 8 &&
            (cfg->anchors[i].res_span_cm > cfg->jitter_thresh_cm ||
             (was_jit && cfg->anchors[i].res_span_cm > cfg->jitter_thresh_cm * 0.75))) {
            cfg->anchors[i].health = UWB_HEALTH_JIT;
        } else if ((n >= 8 && fabs(med) > 0.28) || fabs(rm - med) > fmax(0.25, 3.5 * sigma)) {
            cfg->anchors[i].health = UWB_HEALTH_NLOS;
        } else {
            cfg->anchors[i].health = UWB_HEALTH_OK;
        }
    }
}

void uwb_compute_ring_anchor_diag(UwbRoomConfig *cfg, const UwbPairBuf *pairs) {
    if (!cfg || !pairs) return;
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        UwbAnchor *a = &cfg->anchors[i];
        a->ring_min_cm = 0.0;
        a->ring_max_cm = 0.0;
        a->ring_jit_cm = 0.0;
        a->ring_sigma_cm = 0.0;
        a->ring_samples = 0;
        if (cfg->disabled_anchor_mask & (1u << i)) continue;

        double vmin = 1e9, vmax = -1e9, max_jit = 0.0, sig_sq = 0.0;
        int cnt = 0;
        for (int j = 0; j < UWB_NUM_ANCHORS; j++) {
            if (j == i || (cfg->disabled_anchor_mask & (1u << j))) continue;
            int p = uwb_pair_index(i, j);
            if (p < 0 || (cfg->ignored_pair_mask & (1u << p))) continue;
            if (cfg->cross_wall && is_north_wall(i) && is_north_wall(j)) continue;

            double raw_m = 0.0, dmin = 0.0, dmax = 0.0;
            if (!uwb_pair_stats(pairs, i, j, &raw_m, &dmin, &dmax)) continue;
            double mod_m = dist3d(cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z,
                                  cfg->anchors[j].x, cfg->anchors[j].y, cfg->anchors[j].z);
            double bias_m = 0.01 * (cfg->anchors[i].ant_delay_cm + cfg->anchors[j].ant_delay_cm);
            double corr_m = fmax(0.05, raw_m + bias_m);
            double err_cm = (corr_m - mod_m) * 100.0;
            double span_cm = (pairs->counts[p] >= 2) ? (dmax - dmin) * 100.0 : 0.0;
            double sig_m = 0.05;
            (void)uwb_pair_sigma(pairs, i, j, &sig_m);
            double sig_cm = sig_m * 100.0;

            if (err_cm < vmin) vmin = err_cm;
            if (err_cm > vmax) vmax = err_cm;
            if (span_cm > max_jit) max_jit = span_cm;
            sig_sq += sig_cm * sig_cm;
            cnt++;
        }
        if (cnt > 0) {
            a->ring_samples = cnt;
            a->ring_min_cm = vmin;
            a->ring_max_cm = vmax;
            a->ring_jit_cm = max_jit;
            a->ring_sigma_cm = sqrt(sig_sq / (double)cnt);
        }
    }
}

static int cmp_double_asc(const void *pa, const void *pb) {
    double a = *(const double *)pa;
    double b = *(const double *)pb;
    return (a < b) ? -1 : ((a > b) ? 1 : 0);
}

void uwb_compute_err_dist(
    const UwbRoomConfig *cfg,
    const UwbPairBuf *pairs,
    const UwbDiagBuf *diag,
    const UwbDronePose *pose,
    UwbErrDist *out
) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!cfg) return;

    double vals[UWB_NUM_ANCHORS * UWB_DIAG_WIN];
    double abs_vals[UWB_NUM_ANCHORS * UWB_DIAG_WIN];
    int n = 0;

    if (diag && pose && pose->valid) {
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (cfg->disabled_anchor_mask & (1u << i)) continue;
            int cnt = diag->counts[i];
            if (cnt > UWB_DIAG_WIN) cnt = UWB_DIAG_WIN;
            for (int k = 0; k < cnt && n < (int)(sizeof(vals) / sizeof(vals[0])); k++) {
                vals[n++] = diag->res_m[i][k] * 100.0;
            }
        }
        if (n > 0) out->from_tdoa = true;
    }

    if (n == 0 && pairs) {
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (cfg->disabled_anchor_mask & (1u << i)) continue;
            for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
                if (cfg->disabled_anchor_mask & (1u << j)) continue;
                int p = uwb_pair_index(i, j);
                if (p < 0 || (cfg->ignored_pair_mask & (1u << p))) continue;
                if (cfg->cross_wall && is_north_wall(i) && is_north_wall(j)) continue;
                int cnt = pairs->counts[p];
                if (cnt <= 0) continue;
                if (cnt > UWB_DIAG_WIN) cnt = UWB_DIAG_WIN;
                double mod_m = dist3d(cfg->anchors[i].x, cfg->anchors[i].y, cfg->anchors[i].z,
                                      cfg->anchors[j].x, cfg->anchors[j].y, cfg->anchors[j].z);
                double bias_m = 0.01 * (cfg->anchors[i].ant_delay_cm + cfg->anchors[j].ant_delay_cm);
                for (int k = 0; k < cnt && n < (int)(sizeof(vals) / sizeof(vals[0])); k++) {
                    double corr_m = fmax(0.05, pairs->samples[p][k] + bias_m);
                    vals[n++] = (corr_m - mod_m) * 100.0;
                }
            }
        }
    }

    if (n == 0) return;
    out->total = n;
    double vmin = vals[0], vmax = vals[0], sq = 0.0;
    for (int k = 0; k < n; k++) {
        double v = vals[k];
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
        sq += v * v;
        abs_vals[k] = fabs(v);
        int b = 3;
        if (v < -20.0) b = 0;
        else if (v < -10.0) b = 1;
        else if (v < -3.0) b = 2;
        else if (v <= 3.0) b = 3;
        else if (v <= 10.0) b = 4;
        else if (v <= 20.0) b = 5;
        else b = 6;
        out->bins[b]++;
    }
    qsort(vals, (size_t)n, sizeof(double), cmp_double_asc);
    qsort(abs_vals, (size_t)n, sizeof(double), cmp_double_asc);

    out->min_cm = vmin;
    out->max_cm = vmax;
    out->p50_cm = (n & 1) ? vals[n / 2] : 0.5 * (vals[n / 2 - 1] + vals[n / 2]);
    int idx95 = (int)floor(0.95 * (double)(n - 1));
    if (idx95 < 0) idx95 = 0;
    if (idx95 >= n) idx95 = n - 1;
    out->p95_abs_cm = abs_vals[idx95];
    out->sigma_cm = sqrt(sq / (double)n);
}
