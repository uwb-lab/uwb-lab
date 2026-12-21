#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "uwb_io.h"

#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

uint64_t uwb_now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void utc_iso(char *buf, size_t cap) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm;
    gmtime_r(&ts.tv_sec, &tm);
    strftime(buf, cap, "%Y-%m-%dT%H:%M:%SZ", &tm);
}

static double clamp_d(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void sanitize_save_name(const char *in, char *out, size_t cap) {
    if (!in || !in[0]) {
        snprintf(out, cap, "uwb_restore.csv");
        return;
    }
    const char *base = strrchr(in, '/');
    base = base ? (base + 1) : in;
    size_t k = 0;
    for (const char *p = base; *p && k + 1 < cap; p++) {
        char ch = *p;
        if (isalnum((unsigned char)ch) || ch == '_' || ch == '-' || ch == '.') {
            if (ch == '.' && p[1] == '.') continue;
            out[k++] = ch;
        }
    }
    out[k] = '\0';
    if (k == 0) snprintf(out, cap, "uwb_restore.csv");
}

/* ---------------- Config Defaults & Minimal JSON ---------------- */

void uwb_cfg_defaults(UwbRoomConfig *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->units = UWB_UNIT_INCHES; /* default 2 = inches */
    cfg->room_lx = 160.0 * UWB_M_PER_INCH; /* 4.064 m */
    cfg->room_ly = 370.0 * UWB_M_PER_INCH; /* 9.398 m */
    cfg->room_lz = 110.0 * UWB_M_PER_INCH; /* 2.794 m */
    cfg->default_drone_z = 1.168;
    cfg->lock_drone_z = true;
    cfg->ref_anchor_idx = 0;

    static const double ax[5]  = { 2.466, 1.219, 1.233, 2.464, 3.736 };
    static const double ay[5]  = { 0.559, 8.903, 3.107, 8.877, 1.880 };
    static const double az[5]  = { 1.346, 1.626, 0.559, 2.139, 1.280 };
    static const double off[5] = { 10.0,  0.0,   6.0,   0.0,   10.6  };
    static const bool   pin[5] = { true,  true,  false, true,  true  };
    static const bool   lz[5]  = { true,  true,  true,  true,  true  };

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        snprintf(cfg->anchors[i].name, sizeof(cfg->anchors[i].name), "A%d", i);
        cfg->anchors[i].x = ax[i];
        cfg->anchors[i].y = ay[i];
        cfg->anchors[i].z = az[i];
        cfg->anchors[i].pin_xy = pin[i];
        cfg->anchors[i].lock_z = lz[i];
        cfg->anchors[i].ant_delay_cm = off[i];
    }

    snprintf(cfg->lab_ip, sizeof(cfg->lab_ip), "192.168.1.10");
    snprintf(cfg->drone_ip, sizeof(cfg->drone_ip), "192.168.1.20");
    cfg->udp_port = 5601;
    cfg->http_csv_port = 8080;

    snprintf(cfg->serial_a0, sizeof(cfg->serial_a0), "/dev/ttyACM0");
    snprintf(cfg->serial_a255, sizeof(cfg->serial_a255), "/dev/ttyACM1");
    cfg->baud_rate = 115200;

    cfg->cross_wall = false;
    cfg->auto_jitter_excl = true;
    cfg->jitter_thresh_cm = 40.0;
    cfg->ignored_pair_mask = 0;
    cfg->disabled_anchor_mask = 0;

    snprintf(cfg->save_file, sizeof(cfg->save_file), "uwb_restore.csv");
    cfg->term_buf_lines = 100;
    cfg->csv_dump_sec = 1;
}

static const char *skip_ws(const char *p) {
    while (p && *p && isspace((unsigned char)*p)) p++;
    return p;
}

static const char *find_key_in(const char *start, const char *end, const char *key) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    size_t plen = strlen(pat);
    for (const char *p = start; p && p < end; p++) {
        if (*p != '"') continue;
        if ((size_t)(end - p) < plen) break;
        if (memcmp(p, pat, plen) == 0) {
            const char *q = skip_ws(p + plen);
            if (*q == ':') return skip_ws(q + 1);
        }
    }
    return NULL;
}

static bool json_get_double(const char *s, const char *e, const char *key, double *out) {
    const char *v = find_key_in(s, e, key);
    if (!v) return false;
    char *ep = NULL;
    double d = strtod(v, &ep);
    if (ep == v || !isfinite(d)) return false;
    *out = d;
    return true;
}

static bool json_get_int(const char *s, const char *e, const char *key, int *out) {
    double d = 0.0;
    if (!json_get_double(s, e, key, &d)) return false;
    *out = (int)llround(d);
    return true;
}

static bool json_get_bool(const char *s, const char *e, const char *key, bool *out) {
    const char *v = find_key_in(s, e, key);
    if (!v) return false;
    if (strncmp(v, "true", 4) == 0)  { *out = true; return true; }
    if (strncmp(v, "false", 5) == 0) { *out = false; return true; }
    if (*v == '1') { *out = true; return true; }
    if (*v == '0') { *out = false; return true; }
    return false;
}

static bool json_get_str(const char *s, const char *e, const char *key, char *out, size_t cap) {
    const char *v = find_key_in(s, e, key);
    if (!v || *v != '"') return false;
    v++;
    size_t k = 0;
    while (v < e && *v && *v != '"') {
        if (*v == '\\' && (v + 1) < e) v++;
        if (k + 1 < cap) out[k++] = *v;
        v++;
    }
    out[k] = '\0';
    return true;
}

bool uwb_cfg_load_json(const char *path, UwbRoomConfig *cfg, char *err, size_t err_cap) {
    if (!path || !cfg) return false;
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        if (err) snprintf(err, err_cap, "Cannot open %s: %s", path, strerror(errno));
        return false;
    }
    fseek(fp, 0, SEEK_END);
    long fsz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsz <= 0 || fsz > 1024 * 1024) {
        fclose(fp);
        if (err) snprintf(err, err_cap, "Invalid JSON size");
        return false;
    }
    char *txt = (char *)malloc((size_t)fsz + 1u);
    if (!txt) { fclose(fp); return false; }
    size_t nread = fread(txt, 1, (size_t)fsz, fp);
    fclose(fp);
    txt[nread] = '\0';

    const char *s = txt, *e = txt + nread;
    const char *anchors_v = find_key_in(s, e, "anchors");
    const char *top_end = anchors_v ? anchors_v : e;

    int iv = 0;
    if (json_get_int(s, top_end, "units", &iv)) {
        cfg->units = (iv == UWB_UNIT_METERS) ? UWB_UNIT_METERS : UWB_UNIT_INCHES;
    }
    double dv = 0.0;
    if (json_get_double(s, top_end, "room_lx_m", &dv) || json_get_double(s, top_end, "room_lx", &dv) || json_get_double(s, top_end, "lx", &dv)) cfg->room_lx = dv;
    if (json_get_double(s, top_end, "room_ly_m", &dv) || json_get_double(s, top_end, "room_ly", &dv) || json_get_double(s, top_end, "ly", &dv)) cfg->room_ly = dv;
    if (json_get_double(s, top_end, "room_lz_m", &dv) || json_get_double(s, top_end, "room_lz", &dv) || json_get_double(s, top_end, "lz", &dv)) cfg->room_lz = dv;
    if (json_get_double(s, top_end, "default_drone_z_m", &dv) || json_get_double(s, top_end, "default_drone_z", &dv)) cfg->default_drone_z = dv;
    json_get_bool(s, top_end, "lock_drone_z", &cfg->lock_drone_z);
    if (json_get_int(s, top_end, "ref_anchor_idx", &iv) && iv >= 0 && iv < UWB_NUM_ANCHORS) cfg->ref_anchor_idx = iv;

    json_get_str(s, top_end, "lab_ip", cfg->lab_ip, sizeof(cfg->lab_ip));
    json_get_str(s, top_end, "drone_ip", cfg->drone_ip, sizeof(cfg->drone_ip));
    if (json_get_int(s, top_end, "udp_port", &iv) && iv > 0 && iv < 65536) cfg->udp_port = iv;
    if (json_get_int(s, top_end, "http_csv_port", &iv) && iv >= 0 && iv < 65536) cfg->http_csv_port = iv;

    json_get_str(s, top_end, "serial_a0", cfg->serial_a0, sizeof(cfg->serial_a0));
    json_get_str(s, top_end, "serial_a255", cfg->serial_a255, sizeof(cfg->serial_a255));
    if (json_get_int(s, top_end, "baud_rate", &iv) && iv > 0) cfg->baud_rate = iv;

    json_get_bool(s, top_end, "cross_wall", &cfg->cross_wall);
    json_get_bool(s, top_end, "auto_jitter_excl", &cfg->auto_jitter_excl);
    json_get_double(s, top_end, "jitter_thresh_cm", &cfg->jitter_thresh_cm);
    if (json_get_int(s, top_end, "ignored_pair_mask", &iv)) cfg->ignored_pair_mask = (uint32_t)iv;
    if (json_get_int(s, top_end, "disabled_anchor_mask", &iv)) cfg->disabled_anchor_mask = (uint32_t)iv;

    char sbuf[64] = {0};
    if (json_get_str(s, top_end, "save_file", sbuf, sizeof(sbuf))) {
        sanitize_save_name(sbuf, cfg->save_file, sizeof(cfg->save_file));
    }
    if (json_get_int(s, top_end, "term_buf_lines", &iv)) {
        cfg->term_buf_lines = (iv < 20) ? 20 : ((iv > 2000) ? 2000 : iv);
    }
    if (json_get_int(s, top_end, "csv_dump_sec", &iv)) {
        cfg->csv_dump_sec = (iv < 1) ? 1 : ((iv > 60) ? 60 : iv);
    }

    /* Fallback keys if located after anchors array */
    if (anchors_v) {
        if (json_get_str(anchors_v, e, "lab_ip", sbuf, sizeof(sbuf))) snprintf(cfg->lab_ip, sizeof(cfg->lab_ip), "%s", sbuf);
        if (json_get_str(anchors_v, e, "drone_ip", sbuf, sizeof(sbuf))) snprintf(cfg->drone_ip, sizeof(cfg->drone_ip), "%s", sbuf);
        if (json_get_int(anchors_v, e, "udp_port", &iv) && iv > 0 && iv < 65536) cfg->udp_port = iv;
        if (json_get_int(anchors_v, e, "http_csv_port", &iv) && iv >= 0 && iv < 65536) cfg->http_csv_port = iv;
        if (json_get_int(anchors_v, e, "units", &iv)) cfg->units = (iv == UWB_UNIT_METERS) ? UWB_UNIT_METERS : UWB_UNIT_INCHES;
        if (json_get_str(anchors_v, e, "save_file", sbuf, sizeof(sbuf))) sanitize_save_name(sbuf, cfg->save_file, sizeof(cfg->save_file));
        if (json_get_int(anchors_v, e, "term_buf_lines", &iv)) cfg->term_buf_lines = (iv < 20) ? 20 : ((iv > 2000) ? 2000 : iv);
        if (json_get_int(anchors_v, e, "csv_dump_sec", &iv)) cfg->csv_dump_sec = (iv < 1) ? 1 : ((iv > 60) ? 60 : iv);

        const char *arr = strchr(anchors_v, '[');
        if (arr && arr < e) {
            const char *p = arr + 1;
            for (int i = 0; i < UWB_NUM_ANCHORS && p < e; i++) {
                const char *ob = strchr(p, '{');
                if (!ob || ob >= e) break;
                const char *cb = strchr(ob, '}');
                if (!cb || cb > e) break;
                json_get_str(ob, cb, "name", cfg->anchors[i].name, sizeof(cfg->anchors[i].name));
                json_get_double(ob, cb, "x", &cfg->anchors[i].x);
                json_get_double(ob, cb, "y", &cfg->anchors[i].y);
                json_get_double(ob, cb, "z", &cfg->anchors[i].z);
                json_get_bool(ob, cb, "pin_xy", &cfg->anchors[i].pin_xy);
                json_get_bool(ob, cb, "lock_z", &cfg->anchors[i].lock_z);
                json_get_double(ob, cb, "ant_delay_cm", &cfg->anchors[i].ant_delay_cm);
                p = cb + 1;
            }
        }
    }

    free(txt);
    if (err && err_cap > 0) err[0] = '\0';
    return true;
}

bool uwb_cfg_save_json(const char *path, const UwbRoomConfig *cfg, char *err, size_t err_cap) {
    if (!path || !cfg) return false;
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *fp = fopen(tmp, "wb");
    if (!fp) {
        if (err) snprintf(err, err_cap, "Cannot write %s: %s", path, strerror(errno));
        return false;
    }
    fprintf(fp, "{\n");
    fprintf(fp, "  \"units\": %d,\n", (cfg->units == UWB_UNIT_METERS) ? UWB_UNIT_METERS : UWB_UNIT_INCHES);
    fprintf(fp, "  \"room_lx_m\": %.4f,\n", cfg->room_lx);
    fprintf(fp, "  \"room_ly_m\": %.4f,\n", cfg->room_ly);
    fprintf(fp, "  \"room_lz_m\": %.4f,\n", cfg->room_lz);
    fprintf(fp, "  \"default_drone_z_m\": %.4f,\n", cfg->default_drone_z);
    fprintf(fp, "  \"lock_drone_z\": %s,\n", cfg->lock_drone_z ? "true" : "false");
    fprintf(fp, "  \"ref_anchor_idx\": %d,\n", cfg->ref_anchor_idx);
    fprintf(fp, "  \"lab_ip\": \"%s\",\n", cfg->lab_ip);
    fprintf(fp, "  \"drone_ip\": \"%s\",\n", cfg->drone_ip);
    fprintf(fp, "  \"udp_port\": %d,\n", cfg->udp_port);
    fprintf(fp, "  \"http_csv_port\": %d,\n", cfg->http_csv_port);
    fprintf(fp, "  \"serial_a0\": \"%s\",\n", cfg->serial_a0);
    fprintf(fp, "  \"serial_a255\": \"%s\",\n", cfg->serial_a255);
    fprintf(fp, "  \"baud_rate\": %d,\n", cfg->baud_rate);
    fprintf(fp, "  \"cross_wall\": %s,\n", cfg->cross_wall ? "true" : "false");
    fprintf(fp, "  \"auto_jitter_excl\": %s,\n", cfg->auto_jitter_excl ? "true" : "false");
    fprintf(fp, "  \"jitter_thresh_cm\": %.1f,\n", cfg->jitter_thresh_cm);
    fprintf(fp, "  \"ignored_pair_mask\": %u,\n", (unsigned)cfg->ignored_pair_mask);
    fprintf(fp, "  \"disabled_anchor_mask\": %u,\n", (unsigned)cfg->disabled_anchor_mask);
    fprintf(fp, "  \"save_file\": \"%s\",\n", cfg->save_file[0] ? cfg->save_file : "uwb_restore.csv");
    fprintf(fp, "  \"term_buf_lines\": %d,\n", cfg->term_buf_lines > 0 ? cfg->term_buf_lines : 100);
    fprintf(fp, "  \"csv_dump_sec\": %d,\n", cfg->csv_dump_sec > 0 ? cfg->csv_dump_sec : 1);
    fprintf(fp, "  \"anchors\": [\n");
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        const UwbAnchor *a = &cfg->anchors[i];
        fprintf(fp,
                "    {\"name\":\"%s\",\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,\"pin_xy\":%s,\"lock_z\":%s,\"ant_delay_cm\":%.2f}%s\n",
                a->name, a->x, a->y, a->z,
                a->pin_xy ? "true" : "false",
                a->lock_z ? "true" : "false",
                a->ant_delay_cm,
                (i + 1 < UWB_NUM_ANCHORS) ? "," : "");
    }
    fprintf(fp, "  ]\n");
    fprintf(fp, "}\n");
    fclose(fp);
    if (rename(tmp, path) != 0) {
        remove(tmp);
        if (err) snprintf(err, err_cap, "Rename failed for %s", path);
        return false;
    }
    if (err && err_cap > 0) err[0] = '\0';
    return true;
}

/* ---------------- CSV Snapshot, Flight Log, Checkpoint Save/Load ---------------- */

bool uwb_csv_write_snapshot(
    const char *path,
    const UwbRoomConfig *cfg,
    const UwbPairBuf *pairs,
    const UwbDronePose *pose,
    const UwbAutoGeomResult *autogeo,
    const UwbErrDist *err_dist
) {
    if (!path || !cfg) return false;
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *fp = fopen(tmp, "wb");
    if (!fp) return false;

    char ts[32];
    utc_iso(ts, sizeof(ts));
    fprintf(fp, "SECTION,KEY,V1,V2,V3,V4,V5,V6,V7,V8\n");
    fprintf(fp, "META,VERSION,%s,%s,%s,,,,,\n", UWB_SW_VERSION, UWB_BUILD_VERSION, ts);
    fprintf(fp, "META,ROOM,units=%d,lx_m=%.4f,ly_m=%.4f,lz_m=%.4f,def_z_m=%.4f,lock_z=%d,save=%s,\n",
            cfg->units, cfg->room_lx, cfg->room_ly, cfg->room_lz, cfg->default_drone_z,
            cfg->lock_drone_z ? 1 : 0, cfg->save_file);
    fprintf(fp, "META,NET,lab=%s,drone=%s,udp=%d,http=%d,term_buf=%d,csv_s=%d,dis=%u,\n",
            cfg->lab_ip, cfg->drone_ip, cfg->udp_port, cfg->http_csv_port,
            cfg->term_buf_lines, cfg->csv_dump_sec, (unsigned)cfg->disabled_anchor_mask);
    if (err_dist && err_dist->total > 0) {
        fprintf(fp, "META,ERR_DIST,src=%s,n=%d,min=%.1f,p50=%.1f,p95=%.1f,max=%.1f,sig=%.1f,\n",
                err_dist->from_tdoa ? "TDOA" : "RING", err_dist->total,
                err_dist->min_cm, err_dist->p50_cm, err_dist->p95_abs_cm,
                err_dist->max_cm, err_dist->sigma_cm);
    }

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        const UwbAnchor *a = &cfg->anchors[i];
        fprintf(fp, "ANCHOR,%s,%.4f,%.4f,%.4f,%.2f,%d,%d,%d,%.1f\n",
                a->name, a->x, a->y, a->z, a->ant_delay_cm,
                a->pin_xy ? 1 : 0, a->lock_z ? 1 : 0, (int)a->health, a->latest_res_cm);
    }
    if (pose && pose->valid) {
        fprintf(fp, "DRONE,POSE,%.4f,%.4f,%.4f,%.1f,%.1f,%d,%d,%.1f\n",
                pose->x, pose->y, pose->z, pose->rms_cm, pose->rx_hz,
                pose->used_anchors, (int)pose->mode, hypot(pose->kf_vel[0], pose->kf_vel[1]));
    } else {
        fprintf(fp, "DRONE,POSE,0,0,0,0,0,0,0,0\n");
    }
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
            int p = uwb_pair_index(i, j);
            if (p < 0) continue;
            double mod_d = hypot(hypot(cfg->anchors[i].x - cfg->anchors[j].x,
                                       cfg->anchors[i].y - cfg->anchors[j].y),
                                 cfg->anchors[i].z - cfg->anchors[j].z);
            double raw_d = 0.0, dmin = 0.0, dmax = 0.0;
            bool has = pairs && uwb_pair_stats(pairs, i, j, &raw_d, &dmin, &dmax);
            double bias_m = 0.01 * (cfg->anchors[i].ant_delay_cm + cfg->anchors[j].ant_delay_cm);
            double corr_d = has ? fmax(0.05, raw_d + bias_m) : 0.0;
            double sig_m = 0.05;
            if (pairs) (void)uwb_pair_sigma(pairs, i, j, &sig_m);
            double ag_r = autogeo ? autogeo->pair_residuals_cm[p] : 0.0;
            fprintf(fp, "PAIR,%s-%s,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.2f,%.1f\n",
                    cfg->anchors[i].name, cfg->anchors[j].name,
                    mod_d, has ? raw_d : 0.0, corr_d, has ? dmin : 0.0, has ? dmax : 0.0,
                    pairs ? pairs->counts[p] : 0, sig_m * 100.0, ag_r);
        }
    }
    fclose(fp);
    if (rename(tmp, path) != 0) {
        remove(tmp);
        return false;
    }
    return true;
}

bool uwb_csv_append_flight(const char *path, const UwbDronePose *pose, double uptime_s, bool reset_file) {
    if (!path) return false;
    if (reset_file) {
        FILE *fp = fopen(path, "wb");
        if (!fp) return false;
        fprintf(fp, "utc,uptime_s,seq,x_m,y_m,z_m,x_in,y_in,z_in,vx,vy,motion,rms_cm,used,mode,r0_cm,r1_cm,r2_cm,r3_cm,r4_cm\n");
        fclose(fp);
        if (!pose || !pose->valid) return true;
    }
    if (!pose || !pose->valid) return false;
    bool need_hdr = (access(path, F_OK) != 0);
    FILE *fp = fopen(path, "ab");
    if (!fp) return false;
    if (need_hdr) {
        fprintf(fp, "utc,uptime_s,seq,x_m,y_m,z_m,x_in,y_in,z_in,vx,vy,motion,rms_cm,used,mode,r0_cm,r1_cm,r2_cm,r3_cm,r4_cm\n");
    }
    char ts[32];
    utc_iso(ts, sizeof(ts));
    fprintf(fp, "%s,%.2f,%llu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.3f,%.3f,%.2f,%.1f,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f\n",
            ts, uptime_s, (unsigned long long)pose->seq,
            pose->x, pose->y, pose->z,
            pose->x * UWB_INCHES_PER_M, pose->y * UWB_INCHES_PER_M, pose->z * UWB_INCHES_PER_M,
            pose->kf_vel[0], pose->kf_vel[1], pose->kf_motion,
            pose->rms_cm, pose->used_anchors, (int)pose->mode,
            pose->residuals_cm[0], pose->residuals_cm[1], pose->residuals_cm[2],
            pose->residuals_cm[3], pose->residuals_cm[4]);
    fclose(fp);
    return true;
}

bool uwb_csv_save_checkpoint(
    const char *csv_dir,
    const char *filename,
    const UwbRoomConfig *cfg,
    const UwbPairBuf *pairs,
    const UwbDronePose *pose,
    const UwbAutoGeomResult *autogeo,
    char *out_path,
    size_t out_cap
) {
    if (!csv_dir || !cfg) return false;
    mkdir(csv_dir, 0755);
    char clean[64];
    sanitize_save_name(filename && filename[0] ? filename : cfg->save_file, clean, sizeof(clean));
    char full[256];
    snprintf(full, sizeof(full), "%s/%s", csv_dir, clean);
    UwbErrDist ed;
    uwb_compute_err_dist(cfg, pairs, NULL, pose, &ed);
    bool ok = uwb_csv_write_snapshot(full, cfg, pairs, pose, autogeo, &ed);
    if (ok && out_path) snprintf(out_path, out_cap, "%s", full);
    return ok;
}

bool uwb_csv_load_checkpoint(
    const char *csv_dir,
    const char *filename,
    UwbRoomConfig *cfg,
    UwbPairBuf *pairs,
    int *out_pairs,
    char *out_path,
    size_t out_cap
) {
    if (!csv_dir || !cfg) return false;
    char clean[64];
    sanitize_save_name(filename && filename[0] ? filename : cfg->save_file, clean, sizeof(clean));
    char full[256];
    snprintf(full, sizeof(full), "%s/%s", csv_dir, clean);
    FILE *fp = fopen(full, "rb");
    if (!fp) return false;

    UwbPairBuf tmp_pairs;
    memset(&tmp_pairs, 0, sizeof(tmp_pairs));
    int loaded_pairs = 0;

    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        char *cols[12] = {0};
        int nc = 0;
        char *p = line;
        cols[nc++] = p;
        while (*p && nc < 12) {
            if (*p == ',') { *p = '\0'; cols[nc++] = p + 1; }
            else if (*p == '\r' || *p == '\n') { *p = '\0'; break; }
            p++;
        }
        if (nc >= 8 && strcmp(cols[0], "ANCHOR") == 0 && cols[1][0] == 'A') {
            int idx = cols[1][1] - '0';
            if (idx >= 0 && idx < UWB_NUM_ANCHORS) {
                cfg->anchors[idx].x = strtod(cols[2], NULL);
                cfg->anchors[idx].y = strtod(cols[3], NULL);
                cfg->anchors[idx].z = strtod(cols[4], NULL);
                cfg->anchors[idx].ant_delay_cm = strtod(cols[5], NULL);
                cfg->anchors[idx].pin_xy = (atoi(cols[6]) != 0);
                cfg->anchors[idx].lock_z = (atoi(cols[7]) != 0);
            }
        } else if (nc >= 7 && strcmp(cols[0], "META") == 0 && strcmp(cols[1], "ROOM") == 0) {
            for (int c = 2; c < nc; c++) {
                if (strncmp(cols[c], "units=", 6) == 0) {
                    int u = atoi(cols[c] + 6);
                    cfg->units = (u == UWB_UNIT_METERS) ? UWB_UNIT_METERS : UWB_UNIT_INCHES;
                } else if (strncmp(cols[c], "lx_m=", 5) == 0) cfg->room_lx = strtod(cols[c] + 5, NULL);
                else if (strncmp(cols[c], "ly_m=", 5) == 0) cfg->room_ly = strtod(cols[c] + 5, NULL);
                else if (strncmp(cols[c], "lz_m=", 5) == 0) cfg->room_lz = strtod(cols[c] + 5, NULL);
                else if (strncmp(cols[c], "def_z_m=", 8) == 0) cfg->default_drone_z = strtod(cols[c] + 8, NULL);
                else if (strncmp(cols[c], "lock_z=", 7) == 0) cfg->lock_drone_z = (atoi(cols[c] + 7) != 0);
            }
        } else if (nc >= 8 && strcmp(cols[0], "PAIR") == 0) {
            int a = -1, b = -1;
            if (sscanf(cols[1], "A%d-A%d", &a, &b) == 2) {
                int pidx = uwb_pair_index(a, b);
                double raw_m = strtod(cols[3], NULL);
                double dmin  = strtod(cols[5], NULL);
                double dmax  = strtod(cols[6], NULL);
                int cnt = atoi(cols[7]);
                double sig_cm = (nc >= 9) ? strtod(cols[8], NULL) : 4.0;
                if (pidx >= 0 && raw_m > 0.05 && cnt > 0) {
                    int fill = (cnt < 2) ? 2 : ((cnt > UWB_DIAG_WIN) ? UWB_DIAG_WIN : cnt);
                    for (int k = 0; k < fill; k++) {
                        double v = raw_m;
                        if (dmax > dmin) v = (k == 0) ? dmin : ((k == fill - 1) ? dmax : raw_m);
                        tmp_pairs.samples[pidx][k] = v;
                    }
                    tmp_pairs.counts[pidx] = fill;
                    tmp_pairs.heads[pidx] = fill % UWB_DIAG_WIN;
                    tmp_pairs.kf_x[pidx] = raw_m;
                    double sig_m = clamp_d(sig_cm * 0.01, 0.02, 0.50);
                    tmp_pairs.kf_r[pidx] = sig_m * sig_m;
                    int div = (fill < 1) ? 1 : ((fill > 20) ? 20 : fill);
                    tmp_pairs.kf_p[pidx] = fmax(1e-5, tmp_pairs.kf_r[pidx] / (double)div);
                    tmp_pairs.kf_init[pidx] = true;
                    loaded_pairs++;
                }
            }
        }
    }
    fclose(fp);
    if (pairs && loaded_pairs > 0) *pairs = tmp_pairs;
    if (out_pairs) *out_pairs = loaded_pairs;
    if (out_path) snprintf(out_path, out_cap, "%s", full);
    return true;
}

static uint32_t png_crc32_update(uint32_t crc, const uint8_t *buf, size_t len) {
    uint32_t c = crc ^ 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        c ^= buf[i];
        for (int k = 0; k < 8; k++) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
    }
    return c ^ 0xFFFFFFFFu;
}

static void png_put_be32(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)((v >> 24) & 0xFFu);
    dst[1] = (uint8_t)((v >> 16) & 0xFFu);
    dst[2] = (uint8_t)((v >> 8) & 0xFFu);
    dst[3] = (uint8_t)(v & 0xFFu);
}

static bool png_write_chunk(FILE *f, const char tag[4], const uint8_t *data, uint32_t len) {
    uint8_t hdr[8];
    png_put_be32(hdr, len);
    memcpy(hdr + 4, tag, 4);
    if (fwrite(hdr, 1, 8, f) != 8) return false;
    if (len > 0 && fwrite(data, 1, len, f) != len) return false;
    uint32_t crc = png_crc32_update(0u, (const uint8_t *)tag, 4);
    if (len > 0) crc = png_crc32_update(crc, data, len);
    uint8_t cb[4];
    png_put_be32(cb, crc);
    return fwrite(cb, 1, 4, f) == 4;
}

bool uwb_screen_write_png(const char *path, const uint32_t *pixels_xrgb, int width, int height) {
    if (!path || !pixels_xrgb || width <= 0 || height <= 0) return false;
    size_t row_bytes = 1u + (size_t)width * 3u;
    size_t raw_len = (size_t)height * row_bytes;
    size_t max_blocks = (raw_len + 65534u) / 65535u;
    size_t zlen = 2u + raw_len + max_blocks * 5u + 4u;

    uint8_t *raw = (uint8_t *)malloc(raw_len);
    uint8_t *zbuf = (uint8_t *)malloc(zlen);
    if (!raw || !zbuf) {
        free(raw);
        free(zbuf);
        return false;
    }

    uint32_t adler_a = 1u, adler_b = 0u;
    for (int y = 0; y < height; y++) {
        uint8_t *dst = raw + (size_t)y * row_bytes;
        dst[0] = 0u;
        for (int x = 0; x < width; x++) {
            uint32_t px = pixels_xrgb[(size_t)y * (size_t)width + (size_t)x];
            dst[1 + x * 3 + 0] = (uint8_t)((px >> 16) & 0xFFu);
            dst[1 + x * 3 + 1] = (uint8_t)((px >> 8) & 0xFFu);
            dst[1 + x * 3 + 2] = (uint8_t)(px & 0xFFu);
        }
        for (size_t k = 0; k < row_bytes; k++) {
            adler_a = (adler_a + dst[k]) % 65521u;
            adler_b = (adler_b + adler_a) % 65521u;
        }
    }

    size_t zp = 0;
    zbuf[zp++] = 0x78u;
    zbuf[zp++] = 0x01u;
    size_t pos = 0;
    while (pos < raw_len) {
        size_t chunk = raw_len - pos;
        if (chunk > 65535u) chunk = 65535u;
        bool last = (pos + chunk == raw_len);
        uint16_t l16 = (uint16_t)chunk;
        uint16_t n16 = (uint16_t)(~l16);
        zbuf[zp++] = last ? 0x01u : 0x00u;
        zbuf[zp++] = (uint8_t)(l16 & 0xFFu);
        zbuf[zp++] = (uint8_t)((l16 >> 8) & 0xFFu);
        zbuf[zp++] = (uint8_t)(n16 & 0xFFu);
        zbuf[zp++] = (uint8_t)((n16 >> 8) & 0xFFu);
        memcpy(zbuf + zp, raw + pos, chunk);
        zp += chunk;
        pos += chunk;
    }
    png_put_be32(zbuf + zp, (adler_b << 16) | adler_a);
    zp += 4;
    free(raw);

    char tmp[300];
    snprintf(tmp, sizeof(tmp), "%.260s.tmp", path);
    FILE *f = fopen(tmp, "wb");
    if (!f) {
        free(zbuf);
        return false;
    }
    static const uint8_t sig[8] = { 0x89u, 'P', 'N', 'G', '\r', '\n', 0x1Au, '\n' };
    bool ok = (fwrite(sig, 1, 8, f) == 8);
    uint8_t ihdr[13];
    png_put_be32(ihdr + 0, (uint32_t)width);
    png_put_be32(ihdr + 4, (uint32_t)height);
    ihdr[8] = 8u; ihdr[9] = 2u; ihdr[10] = 0u; ihdr[11] = 0u; ihdr[12] = 0u;
    if (ok) ok = png_write_chunk(f, "IHDR", ihdr, 13);
    if (ok) ok = png_write_chunk(f, "IDAT", zbuf, (uint32_t)zp);
    if (ok) ok = png_write_chunk(f, "IEND", NULL, 0);
    fclose(f);
    free(zbuf);
    if (!ok) {
        unlink(tmp);
        return false;
    }
    chmod(tmp, 0644);
    if (rename(tmp, path) != 0) {
        unlink(tmp);
        return false;
    }
    return true;
}

/* ---------------- UDP Helpers ---------------- */

int uwb_udp_open_server(uint16_t port, int *out_errno) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        if (out_errno) *out_errno = errno;
        return -1;
    }
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) fcntl(fd, F_SETFL, fl | O_NONBLOCK);

    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    sa.sin_port = htons(port);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
        if (out_errno) *out_errno = errno;
        close(fd);
        return -1;
    }
    if (out_errno) *out_errno = 0;
    return fd;
}

int uwb_udp_open_client(void) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    return fd;
}

bool uwb_udp_parse_addr(const char *ip, uint16_t port, struct sockaddr_in *out) {
    if (!ip || !ip[0] || !out || port == 0) return false;
    memset(out, 0, sizeof(*out));
    out->sin_family = AF_INET;
    out->sin_port = htons(port);
    return inet_pton(AF_INET, ip, &out->sin_addr) == 1;
}

/* ---------------- Serial USB Helper ---------------- */

static speed_t map_baud(int baud) {
    switch (baud) {
        case 921600: return B921600;
        case 460800: return B460800;
        case 230400: return B230400;
        case 115200:
        default:     return B115200;
    }
}

static int open_uwb_tty(const char *dev, int baud, int *out_err) {
    if (out_err) *out_err = 0;
    if (!dev || !dev[0]) return -1;
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { if (out_err) *out_err = errno; return -1; }
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) { if (out_err) *out_err = errno; close(fd); return -1; }
    (void)ioctl(fd, TIOCEXCL);
    struct termios tio;
    if (tcgetattr(fd, &tio) == 0) {
        cfmakeraw(&tio);
        speed_t sp = map_baud(baud);
        cfsetispeed(&tio, sp);
        cfsetospeed(&tio, sp);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= (tcflag_t)~(HUPCL | CRTSCTS);
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        tcsetattr(fd, TCSANOW, &tio);
    }
    int mctl = TIOCM_DTR | TIOCM_RTS;
    (void)ioctl(fd, TIOCMBIS, &mctl);
    return fd;
}

typedef struct {
    int    fd;
    int    role; /* 0 unknown, 1 A0, 2 A255 */
    int    zero_reads;
    char   path[32];
    char   line[UWB_LOG_LINE_LEN];
    size_t len;
} TtySlot;

static int open_pref_or_scan(const char *pref, const char *other, int baud, char *out_path, size_t cap, int *out_err) {
    if (pref && pref[0] && (!other || strcmp(pref, other) != 0)) {
        int fd = open_uwb_tty(pref, baud, out_err);
        if (fd >= 0) { snprintf(out_path, cap, "%s", pref); return fd; }
    }
    static const char *const fmts[2] = { "/dev/ttyACM%d", "/dev/ttyUSB%d" };
    for (int f = 0; f < 2; f++) {
        for (int i = 0; i < 8; i++) {
            char cand[32];
            snprintf(cand, sizeof(cand), fmts[f], i);
            if (other && other[0] && strcmp(cand, other) == 0) continue;
            int err = 0;
            int fd = open_uwb_tty(cand, baud, &err);
            if (fd >= 0) { snprintf(out_path, cap, "%s", cand); if (out_err) *out_err = 0; return fd; }
            if (err == EACCES && out_err && *out_err == 0) *out_err = err;
        }
    }
    return -1;
}

static void ingest_line_locked(UwbWorker *w, const char *line, uint64_t now_ns, int *out_role) {
    UwbRawPacket pkt;
    uint64_t seq = w->pose_seq + 1;
    if (!uwb_parse_line(line, now_ns, seq, &pkt)) return;

    pthread_mutex_lock(&w->mu);
    w->pose_seq = seq;
    w->last_rx_ns = now_ns;
    w->last_raw = pkt;
    snprintf(w->rx_preview, sizeof(w->rx_preview), "%.90s", line);

    if (pkt.kind == UWB_PKT_RING) {
        if (out_role) *out_role = 1;
        w->a0_pkts++;
        if (w->last_ring_ns == 0 || now_ns <= w->last_ring_ns || (now_ns - w->last_ring_ns) >= 100000000ULL) {
            uwb_pair_push(&w->pairs, &pkt);
            uwb_compute_ring_anchor_diag(&w->cfg, &w->pairs);
            if (w->last_ring_ns > 0 && now_ns > w->last_ring_ns) {
                double dt = (double)(now_ns - w->last_ring_ns) * 1e-9;
                if (dt > 0.005 && dt < 2.0) {
                    double hz = 1.0 / dt;
                    w->ring_hz = (w->ring_hz < 0.1) ? hz : (0.8 * w->ring_hz + 0.2 * hz);
                }
            }
            w->last_ring_ns = now_ns;
        }
    } else {
        if (out_role) *out_role = 2;
        w->a255_pkts++;
        static uint64_t prev_tag_ns = 0;
        if (prev_tag_ns > 0 && now_ns > prev_tag_ns) {
            double dt = (double)(now_ns - prev_tag_ns) * 1e-9;
            if (dt > 0.002 && dt < 2.0) {
                double hz = 1.0 / dt;
                w->tag_hz = (w->tag_hz < 0.1) ? hz : (0.8 * w->tag_hz + 0.2 * hz);
            }
        }
        prev_tag_ns = now_ns;

        UwbDronePose solved;
        if (uwb_solve_live_pose(&w->cfg, &pkt, &w->last_pose, &solved)) {
            solved.rx_hz = (w->tag_hz > 0.1) ? w->tag_hz : w->ring_hz;
            uwb_update_diag(&w->cfg, &w->diag, &solved);
            w->last_pose = solved;
        }
    }
    pthread_mutex_unlock(&w->mu);
}

static void feed_tty(UwbWorker *w, TtySlot *tp, uint64_t now_ns) {
    char rx[512];
    ssize_t n = read(tp->fd, rx, sizeof(rx));
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return;
        close(tp->fd); memset(tp, 0, sizeof(*tp)); tp->fd = -1; return;
    }
    if (n == 0) {
        tp->zero_reads++;
        if (tp->zero_reads < 20) { struct timespec ts = {0, 1000000L}; nanosleep(&ts, NULL); return; }
        close(tp->fd); memset(tp, 0, sizeof(*tp)); tp->fd = -1; return;
    }
    tp->zero_reads = 0;
    for (ssize_t i = 0; i < n; i++) {
        char ch = rx[i];
        if (ch == '\r') continue;
        if (ch == '\n') {
            tp->line[tp->len] = '\0';
            if (tp->len > 0) ingest_line_locked(w, tp->line, now_ns, &tp->role);
            tp->len = 0;
        } else if (tp->len + 1 < sizeof(tp->line)) {
            tp->line[tp->len++] = ch;
        }
    }
}

static void handle_udp_msg(
    UwbWorker *w, int udp_fd,
    const uint8_t *buf, size_t len,
    const struct sockaddr_in *src, const char *src_ip, uint16_t src_port,
    uint64_t now_ns
) {
    UwbProtoHdr hdr;
    const uint8_t *pay = NULL;
    if (!uwb_proto_parse_hdr(buf, len, &hdr, &pay)) return;

    pthread_mutex_lock(&w->mu);
    w->udp_pkts++;
    w->drone_udp_up = true;
    w->last_rx_ns = now_ns;
    snprintf(w->drone_peer_ip, sizeof(w->drone_peer_ip), "%s", src_ip ? src_ip : "");
    w->drone_peer_port = src_port;

    if (hdr.type == UWB_MSG_ACK) {
        if (hdr.seq == w->pending_cfg_seq) {
            w->drone_synced = true;
            w->cfg_retries = 0;
        }
        pthread_mutex_unlock(&w->mu);
        return;
    }

    if (hdr.type == UWB_MSG_GET_CFG) {
        UwbRoomConfig snap = w->cfg;
        w->drone_synced = true;
        pthread_mutex_unlock(&w->mu);
        uint8_t out[UWB_PROTO_MAX_FRAME];
        size_t n = uwb_proto_encode_cfg(hdr.seq, &snap, out, sizeof(out));
        if (n > 0) sendto(udp_fd, out, n, 0, (const struct sockaddr *)src, sizeof(*src));
        return;
    }

    if (hdr.type == UWB_MSG_RAW) {
        UwbRawPacket pkt;
        if (uwb_proto_decode_raw(pay, hdr.len, &pkt)) {
            pkt.rx_ns = now_ns;
            pkt.seq = ++w->pose_seq;
            w->a255_pkts++;
            w->last_raw_udp_ns = now_ns;
            w->last_raw = pkt;
            snprintf(w->rx_preview, sizeof(w->rx_preview), "%.90s", pkt.raw_line);

            static uint64_t prev_raw_udp = 0;
            if (prev_raw_udp > 0 && now_ns > prev_raw_udp) {
                double dt = (double)(now_ns - prev_raw_udp) * 1e-9;
                if (dt > 0.002 && dt < 2.0) {
                    double hz = 1.0 / dt;
                    w->tag_hz = (w->tag_hz < 0.1) ? hz : (0.8 * w->tag_hz + 0.2 * hz);
                }
            }
            prev_raw_udp = now_ns;

            UwbDronePose solved;
            if (uwb_solve_live_pose(&w->cfg, &pkt, &w->last_pose, &solved)) {
                solved.rx_hz = (w->tag_hz > 0.1) ? w->tag_hz : w->ring_hz;
                uwb_update_diag(&w->cfg, &w->diag, &solved);
                w->last_pose = solved;
            }
        }
        pthread_mutex_unlock(&w->mu);
        return;
    }

    if (hdr.type == UWB_MSG_POSE) {
        UwbMsgPose mp;
        if (uwb_proto_decode_pose(pay, hdr.len, &mp)) {
            if (mp.rx_hz > 0.1f) w->tag_hz = (double)mp.rx_hz;
            /* Only accept pre-solved POSE if no RAW UDP packet arrived in last 2.0 seconds */
            if (w->last_raw_udp_ns == 0 ||
                (now_ns > w->last_raw_udp_ns && (now_ns - w->last_raw_udp_ns) > 2000000000ULL)) {
                UwbDronePose dp;
                memset(&dp, 0, sizeof(dp));
                dp.seq = mp.seq;
                dp.solve_ns = now_ns;
                dp.valid = (mp.valid != 0);
                dp.x = mp.x; dp.y = mp.y; dp.z = mp.z;
                dp.rms_cm = mp.rms_cm;
                dp.rx_hz = (mp.rx_hz > 0.1f) ? mp.rx_hz : w->tag_hz;
                dp.used_anchors = mp.used_anchors;
                dp.mode = (UwbSolveMode)mp.mode;
                for (int i = 0; i < UWB_NUM_ANCHORS; i++) dp.residuals_cm[i] = mp.res_cm[i];
                w->last_pose = dp;
                snprintf(w->rx_preview, sizeof(w->rx_preview),
                         "POSE (%.2f,%.2f,%.2f) rms=%.0fcm", dp.x, dp.y, dp.z, dp.rms_cm);
            }
        }
        pthread_mutex_unlock(&w->mu);
        return;
    }
    pthread_mutex_unlock(&w->mu);
}

static void sync_status(UwbWorker *w, const TtySlot ports[2], uint64_t now_ns) {
    bool a0_up = false, a255_up = false;
    char a0p[32] = {0}, a255p[32] = {0};
    for (int i = 0; i < 2; i++) {
        if (ports[i].fd < 0) continue;
        if (ports[i].role == 1)      { a0_up = true; snprintf(a0p, sizeof(a0p), "%s", ports[i].path); }
        else if (ports[i].role == 2) { a255_up = true; snprintf(a255p, sizeof(a255p), "%s", ports[i].path); }
    }
    for (int i = 0; i < 2; i++) {
        if (ports[i].fd < 0 || ports[i].role != 0) continue;
        if (!a0_up)        { a0_up = true; snprintf(a0p, sizeof(a0p), "%s", ports[i].path); }
        else if (!a255_up) { a255_up = true; snprintf(a255p, sizeof(a255p), "%s", ports[i].path); }
    }

    pthread_mutex_lock(&w->mu);
    if (w->drone_udp_up && w->last_rx_ns > 0 && now_ns > w->last_rx_ns &&
        (now_ns - w->last_rx_ns) > 3500000000ULL) {
        w->drone_udp_up = false;
    }
    if (!a255_up && w->drone_udp_up) {
        a255_up = true;
        snprintf(a255p, sizeof(a255p), "UDP:%.27s", w->drone_peer_ip[0] ? w->drone_peer_ip : w->cfg.drone_ip);
    }
    w->a0_up = a0_up;
    w->a255_up = a255_up;
    snprintf(w->a0_dev, sizeof(w->a0_dev), "%s", a0p);
    snprintf(w->a255_dev, sizeof(w->a255_dev), "%s", a255p);
    pthread_mutex_unlock(&w->mu);
}

static void *io_thread_main(void *arg) {
    UwbWorker *w = (UwbWorker *)arg;
    TtySlot ports[2];
    memset(ports, 0, sizeof(ports));
    ports[0].fd = -1; ports[1].fd = -1;
    uint64_t last_open_ns = 0;

    pthread_mutex_lock(&w->mu);
    uint16_t udp_port = (uint16_t)(w->cfg.udp_port > 0 ? w->cfg.udp_port : 5601);
    pthread_mutex_unlock(&w->mu);

    int udp_err = 0;
    int udp_fd = uwb_udp_open_server(udp_port, &udp_err);
    pthread_mutex_lock(&w->mu);
    w->udp_up = (udp_fd >= 0);
    pthread_mutex_unlock(&w->mu);

    while (w->running) {
        uint64_t now_ns = uwb_now_ns();

        if (w->reconnect_req) {
            for (int i = 0; i < 2; i++) {
                if (ports[i].fd >= 0) close(ports[i].fd);
                memset(&ports[i], 0, sizeof(ports[i]));
                ports[i].fd = -1;
            }
            w->reconnect_req = false;
            last_open_ns = 0;
            sync_status(w, ports, now_ns);
        }

        if (w->push_cfg_req) {
            w->push_cfg_req = false;
            pthread_mutex_lock(&w->mu);
            w->drone_synced = false;
            w->pending_cfg_seq++;
            if (w->pending_cfg_seq == 0) w->pending_cfg_seq = 1;
            w->cfg_retries = 3;
            w->cfg_last_tx_ns = 0;
            pthread_mutex_unlock(&w->mu);
        }

        if (w->cfg_retries > 0 && udp_fd >= 0 &&
            (w->cfg_last_tx_ns == 0 || (now_ns - w->cfg_last_tx_ns >= 250000000ULL))) {
            pthread_mutex_lock(&w->mu);
            UwbRoomConfig csnap = w->cfg;
            char peer_ip[64];
            snprintf(peer_ip, sizeof(peer_ip), "%s", w->drone_peer_ip);
            uint16_t peer_port = w->drone_peer_port;
            uint16_t seq = w->pending_cfg_seq;
            pthread_mutex_unlock(&w->mu);

            struct sockaddr_in dst;
            bool has_dst = (peer_ip[0] && peer_port > 0)
                               ? uwb_udp_parse_addr(peer_ip, peer_port, &dst)
                               : uwb_udp_parse_addr(csnap.drone_ip, udp_port, &dst);
            if (has_dst) {
                uint8_t frame[UWB_PROTO_MAX_FRAME];
                size_t n = uwb_proto_encode_cfg(seq, &csnap, frame, sizeof(frame));
                if (n > 0) sendto(udp_fd, frame, n, 0, (struct sockaddr *)&dst, sizeof(dst));
                pthread_mutex_lock(&w->mu);
                w->cfg_last_tx_ns = now_ns;
                w->cfg_retries--;
                pthread_mutex_unlock(&w->mu);
            } else {
                pthread_mutex_lock(&w->mu);
                w->cfg_retries = 0;
                pthread_mutex_unlock(&w->mu);
            }
        }

        if ((ports[0].fd < 0 || ports[1].fd < 0) &&
            (last_open_ns == 0 || now_ns - last_open_ns > 300000000ULL)) {
            pthread_mutex_lock(&w->mu);
            char dev0[64], dev1[64];
            snprintf(dev0, sizeof(dev0), "%s", w->cfg.serial_a0);
            snprintf(dev1, sizeof(dev1), "%s", w->cfg.serial_a255);
            int baud = w->cfg.baud_rate;
            pthread_mutex_unlock(&w->mu);

            int err0 = 0, err1 = 0;
            if (ports[0].fd < 0) {
                ports[0].fd = open_pref_or_scan(dev0, ports[1].path, baud, ports[0].path, sizeof(ports[0].path), &err0);
                ports[0].len = 0; ports[0].role = 0;
            }
            if (ports[1].fd < 0) {
                ports[1].fd = open_pref_or_scan(dev1, ports[0].path, baud, ports[1].path, sizeof(ports[1].path), &err1);
                ports[1].len = 0; ports[1].role = 0;
            }
            sync_status(w, ports, now_ns);
            pthread_mutex_lock(&w->mu);
            if (w->a0_up && w->a255_up) {
                snprintf(w->status, sizeof(w->status), "A0:%s | A255:%s", w->a0_dev, w->a255_dev);
            } else if (w->a0_up && w->udp_up) {
                snprintf(w->status, sizeof(w->status), "A0:%s OK | UDP:%u LISTEN", w->a0_dev, (unsigned)udp_port);
            } else if (w->a0_up) {
                snprintf(w->status, sizeof(w->status), "A0:%s OK (WAIT A255)", w->a0_dev);
            } else if (err0 == EACCES || err1 == EACCES) {
                snprintf(w->status, sizeof(w->status), "USB PERMISSION DENIED (SUDO/DIALOUT)");
            } else if (w->udp_up) {
                snprintf(w->status, sizeof(w->status), "UDP:%u READY (NO USB TTY)", (unsigned)udp_port);
            } else {
                snprintf(w->status, sizeof(w->status), "NO USB / UDP WAIT");
            }
            pthread_mutex_unlock(&w->mu);
            last_open_ns = now_ns;
        }

        struct pollfd pfds[3];
        int slot_for[3];
        int nfds = 0;
        for (int i = 0; i < 2; i++) {
            if (ports[i].fd >= 0) {
                slot_for[nfds] = i;
                pfds[nfds++] = (struct pollfd){ .fd = ports[i].fd, .events = POLLIN };
            }
        }
        if (udp_fd >= 0) {
            slot_for[nfds] = 2;
            pfds[nfds++] = (struct pollfd){ .fd = udp_fd, .events = POLLIN };
        }
        if (nfds == 0) {
            struct timespec ts = { 0, 100000000L };
            nanosleep(&ts, NULL);
            continue;
        }
        int pr = poll(pfds, (nfds_t)nfds, 80);
        now_ns = uwb_now_ns();
        if (pr <= 0) { sync_status(w, ports, now_ns); continue; }

        for (int k = 0; k < nfds; k++) {
            int s = slot_for[k];
            if (s == 2) {
                if (pfds[k].revents & POLLIN) {
                    uint8_t ubuf[UWB_PROTO_MAX_FRAME];
                    struct sockaddr_in src;
                    for (int b = 0; b < 16; b++) {
                        socklen_t sl = sizeof(src);
                        ssize_t un = recvfrom(udp_fd, ubuf, sizeof(ubuf), 0, (struct sockaddr *)&src, &sl);
                        if (un <= 0) break;
                        char ip[64] = {0};
                        inet_ntop(AF_INET, &src.sin_addr, ip, sizeof(ip));
                        handle_udp_msg(w, udp_fd, ubuf, (size_t)un, &src, ip, ntohs(src.sin_port), now_ns);
                    }
                }
                continue;
            }
            if (pfds[k].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                close(ports[s].fd);
                memset(&ports[s], 0, sizeof(ports[s]));
                ports[s].fd = -1;
            } else if (pfds[k].revents & POLLIN) {
                feed_tty(w, &ports[s], now_ns);
            }
        }
        sync_status(w, ports, now_ns);
    }

    for (int i = 0; i < 2; i++) if (ports[i].fd >= 0) close(ports[i].fd);
    if (udp_fd >= 0) close(udp_fd);
    return NULL;
}

/* ---------------- Lightweight HTTP CSV Server for Desktop Fetch ---------------- */

static void send_http_file(int cfd, const char *ctype, const char *path) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        const char *nf = "HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: close\r\n\r\nNot Found";
        (void)write(cfd, nf, strlen(nf));
        return;
    }
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz < 0) sz = 0;
    char hdr[256];
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %ld\r\n"
                      "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n",
                      ctype, sz);
    (void)write(cfd, hdr, (size_t)hl);
    char buf[4096];
    size_t nr;
    while ((nr = fread(buf, 1, sizeof(buf), fp)) > 0) {
        (void)write(cfd, buf, nr);
    }
    fclose(fp);
}

static void *http_thread_main(void *arg) {
    UwbWorker *w = (UwbWorker *)arg;
    pthread_mutex_lock(&w->mu);
    int port = w->cfg.http_csv_port;
    char csv_dir[128];
    snprintf(csv_dir, sizeof(csv_dir), "%s", w->csv_dir[0] ? w->csv_dir : "csv");
    pthread_mutex_unlock(&w->mu);
    if (port <= 0) return NULL;

    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) return NULL;
    int opt = 1;
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    int fl = fcntl(lfd, F_GETFL, 0);
    if (fl >= 0) fcntl(lfd, F_SETFL, fl | O_NONBLOCK);

    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    sa.sin_port = htons((uint16_t)port);
    if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(lfd, 8) != 0) {
        close(lfd);
        return NULL;
    }
    w->http_up = true;

    while (w->running) {
        struct pollfd pfd = { .fd = lfd, .events = POLLIN };
        if (poll(&pfd, 1, 200) <= 0) continue;
        int cfd = accept(lfd, NULL, NULL);
        if (cfd < 0) continue;

        char req[1024];
        ssize_t n = read(cfd, req, sizeof(req) - 1);
        if (n > 0) {
            req[n] = '\0';
            char path[128] = "/";
            if (sscanf(req, "GET %127s", path) == 1) {
                char *q = strchr(path, '?');
                if (q) *q = '\0';

                if (strcmp(path, "/") == 0) {
                    UwbRoomConfig csnap;
                    UwbDronePose psnap;
                    uwb_worker_snapshot(w, &csnap, NULL, &psnap, NULL);
                    char body[2048];
                    int bl = snprintf(body, sizeof(body),
                        "<!doctype html><html><body style='font-family:monospace;background:#0b1220;color:#f1f5f9;padding:24px'>"
                        "<h2>UWB Lite CSV Server (%s)</h2>"
                        "<p>Drone: (%.3fm, %.3fm, %.3fm) | (%.1f\", %.1f\", %.1f\") | RMS %.1f cm</p>"
                        "<ul>"
                        "<li><a style='color:#38bdf8' href='/uwb_screen_latest.png'>/uwb_screen_latest.png</a> (1s screen PNG)</li>"
                        "<li><a style='color:#38bdf8' href='/latest.csv'>/latest.csv</a> (1s live snapshot)</li>"
                        "<li><a style='color:#38bdf8' href='/flight_log.csv'>/flight_log.csv</a> (1s flight track)</li>"
                        "<li><a style='color:#38bdf8' href='/%s'>/%s</a> (saved restore file)</li>"
                        "<li><a style='color:#38bdf8' href='/live.json'>/live.json</a> (live JSON telemetry)</li>"
                        "<li><a style='color:#38bdf8' href='/room_config.json'>/room_config.json</a> (current config)</li>"
                        "</ul></body></html>",
                        UWB_SW_VERSION,
                        psnap.x, psnap.y, psnap.z,
                        psnap.x * UWB_INCHES_PER_M, psnap.y * UWB_INCHES_PER_M, psnap.z * UWB_INCHES_PER_M,
                        psnap.rms_cm,
                        csnap.save_file, csnap.save_file);
                    char hdr[256];
                    int hl = snprintf(hdr, sizeof(hdr),
                        "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: %d\r\nConnection: close\r\n\r\n", bl);
                    (void)write(cfd, hdr, (size_t)hl);
                    (void)write(cfd, body, (size_t)bl);
                } else if (strcmp(path, "/live.json") == 0) {
                    UwbRoomConfig csnap;
                    UwbDronePose psnap;
                    UwbErrDist esnap;
                    uwb_worker_snapshot(w, &csnap, NULL, &psnap, NULL);
                    uwb_worker_err_dist(w, &esnap);
                    char body[768];
                    int bl = snprintf(body, sizeof(body),
                        "{\"units\":%d,\"valid\":%s,\"x_m\":%.4f,\"y_m\":%.4f,\"z_m\":%.4f,"
                        "\"x_in\":%.2f,\"y_in\":%.2f,\"z_in\":%.2f,\"vx\":%.3f,\"vy\":%.3f,"
                        "\"rms_cm\":%.1f,\"hz\":%.1f,\"used\":%d,\"disabled_mask\":%u,"
                        "\"ring_links\":[%d,%d,%d,%d,%d],\"err_p95_cm\":%.1f}\n",
                        csnap.units, psnap.valid ? "true" : "false",
                        psnap.x, psnap.y, psnap.z,
                        psnap.x * UWB_INCHES_PER_M, psnap.y * UWB_INCHES_PER_M, psnap.z * UWB_INCHES_PER_M,
                        psnap.kf_vel[0], psnap.kf_vel[1], psnap.rms_cm, psnap.rx_hz, psnap.used_anchors,
                        (unsigned)csnap.disabled_anchor_mask,
                        csnap.anchors[0].ring_samples, csnap.anchors[1].ring_samples,
                        csnap.anchors[2].ring_samples, csnap.anchors[3].ring_samples,
                        csnap.anchors[4].ring_samples, esnap.p95_abs_cm);
                    char hdr[256];
                    int hl = snprintf(hdr, sizeof(hdr),
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %d\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n", bl);
                    (void)write(cfd, hdr, (size_t)hl);
                    (void)write(cfd, body, (size_t)bl);
                } else if (strcmp(path, "/room_config.json") == 0) {
                    send_http_file(cfd, "application/json", "config/room_config.json");
                } else {
                    char clean[64];
                    sanitize_save_name(path + 1, clean, sizeof(clean));
                    char fpath[256];
                    snprintf(fpath, sizeof(fpath), "%s/%s", csv_dir, clean);
                    size_t clen = strlen(clean);
                    const char *ctype = "text/csv; charset=utf-8";
                    if (clen >= 4 && strcmp(clean + clen - 4, ".png") == 0) ctype = "image/png";
                    else if (clen >= 5 && strcmp(clean + clen - 5, ".json") == 0) ctype = "application/json";
                    send_http_file(cfd, ctype, fpath);
                }
            }
        }
        close(cfd);
    }
    close(lfd);
    w->http_up = false;
    return NULL;
}

/* ---------------- Worker Public API ---------------- */

bool uwb_worker_start(UwbWorker *w, const UwbRoomConfig *cfg, const char *csv_dir, bool start_http) {
    if (!w || !cfg) return false;
    memset(w, 0, sizeof(*w));
    pthread_mutex_init(&w->mu, NULL);
    w->cfg = *cfg;
    snprintf(w->csv_dir, sizeof(w->csv_dir), "%s", csv_dir ? csv_dir : "csv");
    mkdir(w->csv_dir, 0755);
    w->running = true;
    snprintf(w->status, sizeof(w->status), "Starting USB + UDP...");
    if (pthread_create(&w->io_thread, NULL, io_thread_main, w) != 0) {
        w->running = false;
        return false;
    }
    if (start_http && cfg->http_csv_port > 0) {
        (void)pthread_create(&w->http_thread, NULL, http_thread_main, w);
    }
    return true;
}

void uwb_worker_stop(UwbWorker *w) {
    if (!w) return;
    w->running = false;
    pthread_join(w->io_thread, NULL);
    if (w->http_thread) pthread_join(w->http_thread, NULL);
    pthread_mutex_destroy(&w->mu);
}

void uwb_worker_update_cfg(UwbWorker *w, const UwbRoomConfig *cfg) {
    if (!w || !cfg) return;
    pthread_mutex_lock(&w->mu);
    bool reopen = (strcmp(w->cfg.serial_a0, cfg->serial_a0) != 0) ||
                  (strcmp(w->cfg.serial_a255, cfg->serial_a255) != 0) ||
                  (w->cfg.baud_rate != cfg->baud_rate);
    w->cfg = *cfg;
    uwb_compute_ring_anchor_diag(&w->cfg, &w->pairs);
    pthread_mutex_unlock(&w->mu);
    w->push_cfg_req = true;
    if (reopen) w->reconnect_req = true;
}

void uwb_worker_reconnect(UwbWorker *w) {
    if (w) w->reconnect_req = true;
}

void uwb_worker_push_cfg(UwbWorker *w) {
    if (w) w->push_cfg_req = true;
}

void uwb_worker_load_pairs(UwbWorker *w, const UwbPairBuf *pairs) {
    if (!w || !pairs) return;
    pthread_mutex_lock(&w->mu);
    w->pairs = *pairs;
    uwb_compute_ring_anchor_diag(&w->cfg, &w->pairs);
    pthread_mutex_unlock(&w->mu);
}

void uwb_worker_reset_pose_diag(UwbWorker *w) {
    if (!w) return;
    pthread_mutex_lock(&w->mu);
    memset(&w->last_pose, 0, sizeof(w->last_pose));
    memset(&w->diag, 0, sizeof(w->diag));
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        w->cfg.anchors[i].health = UWB_HEALTH_IDLE;
        w->cfg.anchors[i].sample_count = 0;
        w->cfg.anchors[i].latest_res_cm = 0.0;
    }
    pthread_mutex_unlock(&w->mu);
}

bool uwb_worker_run_autogeo(UwbWorker *w, UwbAutoGeomResult *out) {
    if (!w || !out) return false;
    pthread_mutex_lock(&w->mu);
    UwbRoomConfig c = w->cfg;
    UwbPairBuf p = w->pairs;
    pthread_mutex_unlock(&w->mu);

    bool ok = uwb_solve_autogeo(&c, &p, out);
    if (ok) {
        pthread_mutex_lock(&w->mu);
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            if (w->cfg.disabled_anchor_mask & (1u << i)) continue;
            if (!w->cfg.anchors[i].pin_xy) {
                w->cfg.anchors[i].x = out->est_xy[i][0];
                w->cfg.anchors[i].y = out->est_xy[i][1];
            }
            if (!w->cfg.anchors[i].lock_z) {
                w->cfg.anchors[i].z = out->est_z[i];
            }
        }
        uwb_compute_ring_anchor_diag(&w->cfg, &w->pairs);
        pthread_mutex_unlock(&w->mu);
        w->push_cfg_req = true;
    }
    return ok;
}

void uwb_worker_snapshot(UwbWorker *w, UwbRoomConfig *out_cfg, UwbPairBuf *out_pairs, UwbDronePose *out_pose, uint64_t *out_seq) {
    if (!w) return;
    pthread_mutex_lock(&w->mu);
    if (out_cfg)   *out_cfg = w->cfg;
    if (out_pairs) *out_pairs = w->pairs;
    if (out_pose)  *out_pose = w->last_pose;
    if (out_seq)   *out_seq = w->pose_seq;
    pthread_mutex_unlock(&w->mu);
}

void uwb_worker_err_dist(UwbWorker *w, UwbErrDist *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!w) return;
    pthread_mutex_lock(&w->mu);
    uwb_compute_err_dist(&w->cfg, &w->pairs, &w->diag, &w->last_pose, out);
    pthread_mutex_unlock(&w->mu);
}
