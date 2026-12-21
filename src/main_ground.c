#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "uwb_ui.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#if defined(__linux__)
#include <xf86drm.h>
#include <xf86drmMode.h>
#endif

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

/* ---------------- Minimal Direct DRM/KMS Dumb-Buffer Display ---------------- */

typedef struct {
    int      fd;
    uint32_t conn_id;
    uint32_t crtc_id;
    drmModeModeInfo mode;
    drmModeCrtc *saved_crtc;
    uint32_t fb_id;
    uint32_t handle;
    uint32_t pitch;
    uint32_t size;
    uint8_t *map;
    uint32_t *back;
    int      width;
    int      height;
    bool     ok;
} DrmDisp;

static bool drm_open(DrmDisp *d) {
    memset(d, 0, sizeof(*d));
    d->fd = -1;
    for (int card = 0; card < 4; card++) {
        char path[32];
        snprintf(path, sizeof(path), "/dev/dri/card%d", card);
        int fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0) continue;
        drmModeRes *res = drmModeGetResources(fd);
        if (!res) { close(fd); continue; }
        for (int c = 0; c < res->count_connectors; c++) {
            drmModeConnector *conn = drmModeGetConnector(fd, res->connectors[c]);
            if (!conn) continue;
            if (conn->connection == DRM_MODE_CONNECTED && conn->count_modes > 0) {
                int best_m = 0;
                for (int m = 0; m < conn->count_modes; m++) {
                    if (conn->modes[m].hdisplay == UWB_HDMI_W && conn->modes[m].vdisplay == UWB_HDMI_H) {
                        best_m = m; break;
                    }
                    if (conn->modes[m].type & DRM_MODE_TYPE_PREFERRED) best_m = m;
                }
                drmModeEncoder *enc = conn->encoder_id ? drmModeGetEncoder(fd, conn->encoder_id) : NULL;
                uint32_t crtc_id = enc ? enc->crtc_id : 0;
                if (enc) drmModeFreeEncoder(enc);
                if (!crtc_id) {
                    for (int e = 0; e < conn->count_encoders && !crtc_id; e++) {
                        drmModeEncoder *ee = drmModeGetEncoder(fd, conn->encoders[e]);
                        if (!ee) continue;
                        for (int cr = 0; cr < res->count_crtcs; cr++) {
                            if (ee->possible_crtcs & (1u << cr)) { crtc_id = res->crtcs[cr]; break; }
                        }
                        drmModeFreeEncoder(ee);
                    }
                }
                if (crtc_id) {
                    d->fd = fd;
                    d->conn_id = conn->connector_id;
                    d->crtc_id = crtc_id;
                    d->mode = conn->modes[best_m];
                    d->width = (int)d->mode.hdisplay;
                    d->height = (int)d->mode.vdisplay;
                    drmModeFreeConnector(conn);
                    drmModeFreeResources(res);
                    goto found;
                }
            }
            drmModeFreeConnector(conn);
        }
        drmModeFreeResources(res);
        close(fd);
    }
    return false;

found:;
    struct drm_mode_create_dumb creq;
    memset(&creq, 0, sizeof(creq));
    creq.width  = (uint32_t)d->width;
    creq.height = (uint32_t)d->height;
    creq.bpp    = 32;
    if (drmIoctl(d->fd, DRM_IOCTL_MODE_CREATE_DUMB, &creq) < 0) { close(d->fd); d->fd = -1; return false; }
    d->handle = creq.handle;
    d->pitch  = creq.pitch;
    d->size   = (uint32_t)creq.size;

    if (drmModeAddFB(d->fd, (uint32_t)d->width, (uint32_t)d->height, 24, 32,
                     d->pitch, d->handle, &d->fb_id) != 0) {
        close(d->fd); d->fd = -1; return false;
    }

    struct drm_mode_map_dumb mreq;
    memset(&mreq, 0, sizeof(mreq));
    mreq.handle = d->handle;
    if (drmIoctl(d->fd, DRM_IOCTL_MODE_MAP_DUMB, &mreq) < 0) { close(d->fd); d->fd = -1; return false; }
    d->map = mmap(0, d->size, PROT_READ | PROT_WRITE, MAP_SHARED, d->fd, (off_t)mreq.offset);
    if (d->map == MAP_FAILED) { d->map = NULL; close(d->fd); d->fd = -1; return false; }

    d->back = (uint32_t *)calloc((size_t)d->width * (size_t)d->height, sizeof(uint32_t));
    d->saved_crtc = drmModeGetCrtc(d->fd, d->crtc_id);
    (void)drmModeSetCrtc(d->fd, d->crtc_id, d->fb_id, 0, 0, &d->conn_id, 1, &d->mode);
    d->ok = true;
    return true;
}

static void drm_present(DrmDisp *d) {
    if (!d->ok || !d->map || !d->back) return;
    for (int y = 0; y < d->height; y++) {
        memcpy(d->map + (size_t)y * d->pitch, d->back + (size_t)y * (size_t)d->width, (size_t)d->width * 4u);
    }
    drmModeDirtyFB(d->fd, d->fb_id, NULL, 0);
}

static void drm_close(DrmDisp *d) {
    if (!d || d->fd < 0) return;
    if (d->saved_crtc) {
        (void)drmModeSetCrtc(d->fd, d->saved_crtc->crtc_id, d->saved_crtc->buffer_id,
                             d->saved_crtc->x, d->saved_crtc->y, &d->conn_id, 1, &d->saved_crtc->mode);
        drmModeFreeCrtc(d->saved_crtc);
    }
    if (d->map) munmap(d->map, d->size);
    if (d->fb_id) drmModeRmFB(d->fd, d->fb_id);
    if (d->handle) {
        struct drm_mode_destroy_dumb dreq = { .handle = d->handle };
        (void)drmIoctl(d->fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
    }
    free(d->back);
    close(d->fd);
    d->fd = -1;
    d->ok = false;
}

/* ---------------- Evdev Keyboard + Mouse/Touch Input ---------------- */

#define MAX_EVDEVS 16

typedef struct {
    int  fds[MAX_EVDEVS];
    bool is_abs[MAX_EVDEVS];
    int  abs_x_min[MAX_EVDEVS], abs_x_max[MAX_EVDEVS];
    int  abs_y_min[MAX_EVDEVS], abs_y_max[MAX_EVDEVS];
    int  cnt;
    bool shift;
    bool ctrl;
    int  mx, my;
    int  disp_w, disp_h;
} EvSet;

static int test_bit(int bit, const unsigned long *arr) {
    return (int)((arr[bit / (8 * sizeof(long))] >> (bit % (8 * sizeof(long)))) & 1UL);
}

static void ev_open_all(EvSet *es, int disp_w, int disp_h) {
    memset(es, 0, sizeof(*es));
    es->disp_w = disp_w;
    es->disp_h = disp_h;
    es->mx = disp_w / 2;
    es->my = disp_h / 2;

    DIR *dir = opendir("/dev/input");
    if (!dir) return;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL && es->cnt < MAX_EVDEVS) {
        if (strncmp(de->d_name, "event", 5) != 0) continue;
        char path[64];
        snprintf(path, sizeof(path), "/dev/input/%.50s", de->d_name);
        int fd = open(path, O_RDONLY | O_NONBLOCK);
        if (fd < 0) continue;

        unsigned long ev_bits[2] = {0};
        ioctl(fd, EVIOCGBIT(0, sizeof(ev_bits)), ev_bits);
        int idx = es->cnt;
        es->fds[idx] = fd;
        if (test_bit(EV_ABS, ev_bits)) {
            struct input_absinfo ax = {0}, ay = {0};
            if (ioctl(fd, EVIOCGABS(ABS_X), &ax) == 0 && ioctl(fd, EVIOCGABS(ABS_Y), &ay) == 0 &&
                ax.maximum > ax.minimum && ay.maximum > ay.minimum) {
                es->is_abs[idx] = true;
                es->abs_x_min[idx] = ax.minimum; es->abs_x_max[idx] = ax.maximum;
                es->abs_y_min[idx] = ay.minimum; es->abs_y_max[idx] = ay.maximum;
            }
        }
        es->cnt++;
    }
    closedir(dir);
}

static void ev_close_all(EvSet *es) {
    for (int i = 0; i < es->cnt; i++) if (es->fds[i] >= 0) close(es->fds[i]);
    es->cnt = 0;
}

static char keycode_to_ascii(uint16_t code, bool shift) {
    static const char row1[] = "1234567890-=";
    static const char row1s[] = "!@#$%^&*()_+";
    if (code >= KEY_1 && code <= KEY_EQUAL) return shift ? row1s[code - KEY_1] : row1[code - KEY_1];

    static const char row2[] = "qwertyuiop[]";
    static const char row2s[] = "QWERTYUIOP{}";
    if (code >= KEY_Q && code <= KEY_RIGHTBRACE) return shift ? row2s[code - KEY_Q] : row2[code - KEY_Q];

    static const char row3[] = "asdfghjkl;'`";
    static const char row3s[] = "ASDFGHJKL:\"~";
    if (code >= KEY_A && code <= KEY_GRAVE) return shift ? row3s[code - KEY_A] : row3[code - KEY_A];

    static const char row4[] = "\\zxcvbnm,./";
    static const char row4s[] = "|ZXCVBNM<>?";
    if (code >= KEY_BACKSLASH && code <= KEY_SLASH) return shift ? row4s[code - KEY_BACKSLASH] : row4[code - KEY_BACKSLASH];

    if (code == KEY_SPACE) return ' ';
    if (code >= KEY_KP7 && code <= KEY_KPDOT) {
        switch (code) {
            case KEY_KP0: return '0'; case KEY_KP1: return '1'; case KEY_KP2: return '2';
            case KEY_KP3: return '3'; case KEY_KP4: return '4'; case KEY_KP5: return '5';
            case KEY_KP6: return '6'; case KEY_KP7: return '7'; case KEY_KP8: return '8';
            case KEY_KP9: return '9'; case KEY_KPDOT: return '.'; case KEY_KPMINUS: return '-';
            default: break;
        }
    }
    return 0;
}

static struct termios g_saved_tty;
static bool g_tty_raw = false;

static void tty_restore(void) {
    if (g_tty_raw) tcsetattr(STDIN_FILENO, TCSANOW, &g_saved_tty);
}

static void tty_raw_stdin(void) {
    if (!isatty(STDIN_FILENO)) return;
    if (tcgetattr(STDIN_FILENO, &g_saved_tty) == 0) {
        struct termios raw = g_saved_tty;
        raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL, 0) | O_NONBLOCK);
        g_tty_raw = true;
    }
}

int main(int argc, char **argv) {
    const char *cfg_path = "config/room_config.json";
    bool headless = false;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--version") == 0 || strcmp(argv[i], "-v") == 0) {
            printf("uwb_lab %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);
            return 0;
        } else if (strcmp(argv[i], "--headless") == 0) {
            headless = true;
        } else if (strcmp(argv[i], "--cfg") == 0 && i + 1 < argc) {
            cfg_path = argv[++i];
        }
    }

    printf("[VER] uwb_lab %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);
    fflush(stdout);

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    UwbRoomConfig cfg;
    uwb_cfg_defaults(&cfg);
    char jerr[128] = {0};
    if (!uwb_cfg_load_json(cfg_path, &cfg, jerr, sizeof(jerr))) {
        (void)uwb_cfg_save_json(cfg_path, &cfg, NULL, 0);
    }

    mkdir("csv", 0755);
    UwbWorker worker;
    if (!uwb_worker_start(&worker, &cfg, "csv", true)) {
        fprintf(stderr, "Failed to start USB/UDP worker\n");
        return 1;
    }

    UwbUiState ui;
    uwb_ui_init(&ui);

    UwbTerm term;
    uwb_term_init(&term, 1336, cfg.term_buf_lines);
    if (!headless) (void)uwb_term_spawn(&term);

    DrmDisp disp;
    memset(&disp, 0, sizeof(disp));
    disp.fd = -1;
    if (!headless) {
        if (!drm_open(&disp)) {
            printf("[DRM] No /dev/dri/card* display available — running in headless CSV/HTTP mode.\n");
            headless = true;
        } else {
            printf("[DRM] %dx%d HDMI active\n", disp.width, disp.height);
        }
    }

    uint32_t *offscreen = NULL;
    if (!disp.ok) {
        offscreen = (uint32_t *)calloc((size_t)UWB_HDMI_W * (size_t)UWB_HDMI_H, sizeof(uint32_t));
    }

    EvSet ev;
    ev_open_all(&ev, disp.ok ? disp.width : UWB_HDMI_W, disp.ok ? disp.height : UWB_HDMI_H);
    tty_raw_stdin();

    UwbAutoGeomResult ag;
    memset(&ag, 0, sizeof(ag));

    bool cfg_dirty = false;
    bool btn_down = false;
    uint64_t last_csv_ns = 0;
    uint64_t last_cfg_save_ns = 0;
    uint64_t last_render_ns = 0;
    uint64_t start_ns = uwb_now_ns();
    uint64_t last_trail_seq = 0;

    /* Reset flight log header on startup */
    uwb_csv_append_flight("csv/flight_log.csv", NULL, 0.0, true);

    while (!g_stop) {
        uint64_t now_ns = uwb_now_ns();
        uwb_term_poll(&term);

        /* Poll evdev inputs */
        for (int i = 0; i < ev.cnt; i++) {
            struct input_event ie[16];
            ssize_t n = read(ev.fds[i], ie, sizeof(ie));
            if (n <= 0) continue;
            int cnt = (int)(n / (ssize_t)sizeof(struct input_event));
            for (int k = 0; k < cnt; k++) {
                const struct input_event *e = &ie[k];
                if (e->type == EV_REL) {
                    if (e->code == REL_X) ev.mx = (ev.mx + e->value < 0) ? 0 : ((ev.mx + e->value >= ev.disp_w) ? ev.disp_w - 1 : ev.mx + e->value);
                    else if (e->code == REL_Y) ev.my = (ev.my + e->value < 0) ? 0 : ((ev.my + e->value >= ev.disp_h) ? ev.disp_h - 1 : ev.my + e->value);
                    else if (e->code == REL_WHEEL) uwb_term_scroll(&term, e->value * 3);
                    if (btn_down && term.dragging_sb) uwb_term_on_drag(&term, ev.my);
                } else if (e->type == EV_ABS) {
                    if (e->code == ABS_X || e->code == ABS_MT_POSITION_X) {
                        double span = (double)(ev.abs_x_max[i] - ev.abs_x_min[i]);
                        if (span > 1.0) ev.mx = (int)((double)(e->value - ev.abs_x_min[i]) / span * (double)(ev.disp_w - 1));
                    } else if (e->code == ABS_Y || e->code == ABS_MT_POSITION_Y) {
                        double span = (double)(ev.abs_y_max[i] - ev.abs_y_min[i]);
                        if (span > 1.0) ev.my = (int)((double)(e->value - ev.abs_y_min[i]) / span * (double)(ev.disp_h - 1));
                    }
                    if (btn_down && term.dragging_sb) uwb_term_on_drag(&term, ev.my);
                } else if (e->type == EV_KEY) {
                    if (e->code == BTN_LEFT || e->code == BTN_TOUCH) {
                        if (e->value == 1) {
                            btn_down = true;
                            if (uwb_term_on_click(&term, ev.mx, ev.my)) {
                                ui.editing = false;
                            } else {
                                term.focused = false;
                                UwbUiAction act = uwb_ui_on_click(&ui, ev.mx, ev.my, &cfg, &cfg_dirty);
                                if (act == UWB_ACT_EXIT) { g_stop = 1; }
                                else if (act == UWB_ACT_CONN_A0 || act == UWB_ACT_CONN_A255) {
                                    uwb_worker_reconnect(&worker);
                                    snprintf(ui.toast, sizeof(ui.toast), "USB RECONNECT TRIGGERED");
                                    ui.toast_col = UWB_COL_CYAN;
                                } else if (act == UWB_ACT_TOGGLE_RUN) {
                                    ui.run_live = !ui.run_live;
                                    if (ui.run_live) {
                                        uwb_worker_push_cfg(&worker);
                                        snprintf(ui.toast, sizeof(ui.toast), "RUN LIVE: TRACKING + 1S CSV ACTIVE");
                                        ui.toast_col = UWB_COL_EMERALD;
                                    } else {
                                        snprintf(ui.toast, sizeof(ui.toast), "SETUP MODE");
                                        ui.toast_col = UWB_COL_CYAN;
                                    }
                                } else if (act == UWB_ACT_AUTOGEO) {
                                    if (cfg_dirty) { uwb_worker_update_cfg(&worker, &cfg); }
                                    if (uwb_worker_run_autogeo(&worker, &ag)) {
                                        uwb_worker_snapshot(&worker, &cfg, NULL, NULL, NULL);
                                        cfg_dirty = true;
                                        snprintf(ui.toast, sizeof(ui.toast), "AUTOGEO OK: %.80s", ag.status_msg);
                                        ui.toast_col = UWB_COL_EMERALD;
                                    } else {
                                        snprintf(ui.toast, sizeof(ui.toast), "AUTOGEO: %.80s", ag.status_msg);
                                        ui.toast_col = UWB_COL_AMBER;
                                    }
                                } else if (act == UWB_ACT_SAVE_CSV) {
                                    UwbPairBuf pb; UwbDronePose ps;
                                    uwb_worker_snapshot(&worker, NULL, &pb, &ps, NULL);
                                    char saved[256] = {0};
                                    if (uwb_csv_save_checkpoint("csv", cfg.save_file, &cfg, &pb, &ps, &ag, saved, sizeof(saved))) {
                                        snprintf(ui.toast, sizeof(ui.toast), "SAVED -> %.80s", saved);
                                        ui.toast_col = UWB_COL_EMERALD;
                                    } else {
                                        snprintf(ui.toast, sizeof(ui.toast), "SAVE CSV FAILED");
                                        ui.toast_col = UWB_COL_ROSE;
                                    }
                                } else if (act == UWB_ACT_LOAD_CSV) {
                                    UwbPairBuf pb; memset(&pb, 0, sizeof(pb));
                                    int n_p = 0; char loaded[256] = {0};
                                    if (uwb_csv_load_checkpoint("csv", cfg.save_file, &cfg, &pb, &n_p, loaded, sizeof(loaded))) {
                                        if (n_p > 0) uwb_worker_load_pairs(&worker, &pb);
                                        uwb_worker_update_cfg(&worker, &cfg);
                                        cfg_dirty = true;
                                        snprintf(ui.toast, sizeof(ui.toast), "LOADED %.60s (%d PAIRS)", loaded, n_p);
                                        ui.toast_col = UWB_COL_EMERALD;
                                    } else {
                                        snprintf(ui.toast, sizeof(ui.toast), "NOT FOUND: csv/%.60s", cfg.save_file);
                                        ui.toast_col = UWB_COL_ROSE;
                                    }
                                }
                            }
                        } else if (e->value == 0) {
                            btn_down = false;
                            term.dragging_sb = false;
                        }
                    } else if (e->code == KEY_LEFTSHIFT || e->code == KEY_RIGHTSHIFT) {
                        ev.shift = (e->value != 0);
                    } else if (e->code == KEY_LEFTCTRL || e->code == KEY_RIGHTCTRL) {
                        ev.ctrl = (e->value != 0);
                    } else if (e->value >= 1) {
                        if (term.focused) {
                            if (e->code == KEY_PAGEUP) { uwb_term_scroll(&term, 4); }
                            else if (e->code == KEY_PAGEDOWN) { uwb_term_scroll(&term, -4); }
                            else if (e->code == KEY_ENTER || e->code == KEY_KPENTER) { uwb_term_write(&term, "\r", 1); }
                            else if (e->code == KEY_BACKSPACE) { uwb_term_write(&term, "\x7f", 1); }
                            else if (e->code == KEY_TAB) { uwb_term_write(&term, "\t", 1); }
                            else if (e->code == KEY_UP) { uwb_term_write(&term, "\x1b[A", 3); }
                            else if (e->code == KEY_DOWN) { uwb_term_write(&term, "\x1b[B", 3); }
                            else if (e->code == KEY_LEFT) { uwb_term_write(&term, "\x1b[D", 3); }
                            else if (e->code == KEY_RIGHT) { uwb_term_write(&term, "\x1b[C", 3); }
                            else {
                                char c = keycode_to_ascii(e->code, ev.shift);
                                if (c) {
                                    if (ev.ctrl && c >= 'a' && c <= 'z') c = (char)(c - 'a' + 1);
                                    else if (ev.ctrl && c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 1);
                                    uwb_term_write(&term, &c, 1);
                                }
                            }
                        } else if (ui.editing) {
                            bool bs  = (e->code == KEY_BACKSPACE);
                            bool ent = (e->code == KEY_ENTER || e->code == KEY_KPENTER);
                            bool tab = (e->code == KEY_TAB);
                            bool esc = (e->code == KEY_ESC);
                            char c   = keycode_to_ascii(e->code, ev.shift);
                            uwb_ui_on_key(&ui, c, bs, ent, tab, esc, &cfg, &cfg_dirty);
                        } else if (e->code == KEY_Q && ev.ctrl) {
                            g_stop = 1;
                        }
                    }
                }
            }
        }

        /* Non-blocking stdin fallback for SSH terminal typing */
        if (g_tty_raw) {
            char sb[64];
            ssize_t sn = read(STDIN_FILENO, sb, sizeof(sb));
            if (sn > 0) {
                for (ssize_t k = 0; k < sn; k++) {
                    if (sb[k] == 3) g_stop = 1;
                    else if (term.focused) uwb_term_write(&term, &sb[k], 1);
                }
            }
        }

        /* Propagate & persist JSON edits */
        if (cfg_dirty && (last_cfg_save_ns == 0 || now_ns - last_cfg_save_ns >= 300000000ULL)) {
            uwb_worker_update_cfg(&worker, &cfg);
            (void)uwb_cfg_save_json(cfg_path, &cfg, NULL, 0);
            uwb_term_set_buf_lines(&term, cfg.term_buf_lines);
            cfg_dirty = false;
            last_cfg_save_ns = now_ns;
        }

        UwbRoomConfig csnap; UwbPairBuf pbsnap; UwbDronePose posesnap; uint64_t seqsnap = 0;
        uwb_worker_snapshot(&worker, &csnap, &pbsnap, &posesnap, &seqsnap);
        /* Keep computed anchor health in sync for UI & CSV */
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) cfg.anchors[i] = csnap.anchors[i];

        if (posesnap.valid && posesnap.seq != last_trail_seq) {
            uwb_ui_push_trail(&ui, &posesnap);
            last_trail_seq = posesnap.seq;
        }

        /* 1-second CSV + PNG screenshot auto-dump (latest.csv + flight_log.csv + uwb_screen_latest.png) */
        uint64_t dump_ns = (uint64_t)(cfg.csv_dump_sec > 0 ? cfg.csv_dump_sec : 1) * 1000000000ULL;
        bool need_dump = (last_csv_ns == 0 || (now_ns - last_csv_ns) >= dump_ns);
        if (need_dump) {
            UwbErrDist ed;
            uwb_worker_err_dist(&worker, &ed);
            (void)uwb_csv_write_snapshot("csv/latest.csv", &csnap, &pbsnap, &posesnap, &ag, &ed);
            double up_s = (double)(now_ns - start_ns) * 1e-9;
            (void)uwb_csv_append_flight("csv/flight_log.csv", &posesnap, up_s, false);
            last_csv_ns = now_ns;
        }

        /* 30 FPS HDMI Render + 1-second PNG Snapshot */
        if (disp.ok && (need_dump || last_render_ns == 0 || (now_ns - last_render_ns) >= 33000000ULL)) {
            UwbSurface surf = {
                .pixels = disp.back,
                .width = disp.width,
                .height = disp.height,
                .stride_px = disp.width,
                .is_argb = false
            };
            uwb_ui_render(&surf, &ui, &term, &worker, &csnap, &pbsnap, &posesnap, &ag, ev.mx, ev.my);
            drm_present(&disp);
            last_render_ns = now_ns;
            if (need_dump) {
                (void)uwb_screen_write_png("csv/uwb_screen_latest.png", disp.back, disp.width, disp.height);
            }
        } else if (!disp.ok && offscreen && need_dump) {
            UwbSurface surf = {
                .pixels = offscreen,
                .width = UWB_HDMI_W,
                .height = UWB_HDMI_H,
                .stride_px = UWB_HDMI_W,
                .is_argb = false
            };
            uwb_ui_render(&surf, &ui, &term, &worker, &csnap, &pbsnap, &posesnap, &ag, -1, -1);
            (void)uwb_screen_write_png("csv/uwb_screen_latest.png", offscreen, UWB_HDMI_W, UWB_HDMI_H);
        }

        struct timespec ts = { 0, 12000000L };
        nanosleep(&ts, NULL);
    }

    uwb_cfg_save_json(cfg_path, &cfg, NULL, 0);
    tty_restore();
    ev_close_all(&ev);
    drm_close(&disp);
    free(offscreen);
    uwb_term_destroy(&term);
    uwb_worker_stop(&worker);
    return 0;
}
