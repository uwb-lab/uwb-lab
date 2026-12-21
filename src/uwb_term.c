#define _XOPEN_SOURCE 600
#define _POSIX_C_SOURCE 200809L
#include "uwb_term.h"
#include "uwb_ui.h"

#include <errno.h>
#include <fcntl.h>
#include <pty.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

static int clamp_i(int v, int lo, int hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint32_t ansi_color(int code, bool bright) {
    static const uint32_t norm[8] = {
        0x0B1220u, 0xF43F5Eu, 0x10B981u, 0xF59E0Bu,
        0x38BDF8u, 0xC084FCu, 0x22D3EEu, 0xE2E8F0u
    };
    static const uint32_t hi[8] = {
        0x64748Bu, 0xFB7185u, 0x34D399u, 0xFBBF24u,
        0x7DD3FCu, 0xD8B4FEu, 0x67E8F9u, 0xFFFFFFu
    };
    if (code < 0 || code > 7) return UWB_COL_TEXT;
    return bright ? hi[code] : norm[code];
}

static void clear_row(UwbTerm *t, int r) {
    if (r < 0 || r >= t->vis_rows) return;
    for (int c = 0; c < UWB_TERM_MAX_COLS; c++) {
        t->screen[r][c].ch = ' ';
        t->screen[r][c].fg = UWB_COL_TEXT;
        t->screen[r][c].bg = UWB_COL_TERM_BG;
    }
}

static void push_hist_row(UwbTerm *t, const UwbTermCell row[UWB_TERM_MAX_COLS]) {
    if (!t->hist || t->buf_cap <= 0) return;
    memcpy(t->hist[t->hist_head], row, sizeof(UwbTermCell) * UWB_TERM_MAX_COLS);
    t->hist_head = (t->hist_head + 1) % t->buf_cap;
    if (t->hist_count < t->buf_cap) t->hist_count++;
}

static void scroll_up_one(UwbTerm *t) {
    push_hist_row(t, t->screen[0]);
    for (int r = 0; r < t->vis_rows - 1; r++) {
        memcpy(t->screen[r], t->screen[r + 1], sizeof(t->screen[r]));
    }
    clear_row(t, t->vis_rows - 1);
    if (t->scroll_back > 0 && t->scroll_back < t->hist_count) {
        t->scroll_back++;
    }
}

static void term_put_nl(UwbTerm *t) {
    t->cur_c = 0;
    if (t->cur_r + 1 < t->vis_rows) {
        t->cur_r++;
    } else {
        scroll_up_one(t);
    }
}

static void term_put_char(UwbTerm *t, char ch) {
    if (t->cur_c >= t->cols) term_put_nl(t);
    if (t->cur_r >= 0 && t->cur_r < t->vis_rows && t->cur_c >= 0 && t->cur_c < UWB_TERM_MAX_COLS) {
        t->screen[t->cur_r][t->cur_c].ch = ch;
        t->screen[t->cur_r][t->cur_c].fg = t->cur_fg;
        t->screen[t->cur_r][t->cur_c].bg = t->cur_bg;
    }
    t->cur_c++;
}

static void handle_csi(UwbTerm *t, char final_ch) {
    int p1 = 0, p2 = 0;
    int n_nums = 0;
    int vals[8] = {0};
    const char *p = t->esc_buf;
    if (*p == '?') p++;
    while (*p && n_nums < 8) {
        if (*p >= '0' && *p <= '9') {
            int v = 0;
            while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; }
            vals[n_nums++] = v;
        } else {
            if (*p == ';' && n_nums == 0) vals[n_nums++] = 0;
            p++;
        }
    }
    if (n_nums > 0) p1 = vals[0];
    if (n_nums > 1) p2 = vals[1];

    switch (final_ch) {
        case 'm': {
            if (n_nums == 0) {
                t->cur_fg = UWB_COL_TEXT;
                t->cur_bg = UWB_COL_TERM_BG;
            } else {
                for (int i = 0; i < n_nums; i++) {
                    int c = vals[i];
                    if (c == 0) { t->cur_fg = UWB_COL_TEXT; t->cur_bg = UWB_COL_TERM_BG; }
                    else if (c == 39) t->cur_fg = UWB_COL_TEXT;
                    else if (c == 49) t->cur_bg = UWB_COL_TERM_BG;
                    else if (c >= 30 && c <= 37) t->cur_fg = ansi_color(c - 30, false);
                    else if (c >= 90 && c <= 97) t->cur_fg = ansi_color(c - 90, true);
                    else if (c >= 40 && c <= 47) t->cur_bg = ansi_color(c - 40, false);
                }
            }
            break;
        }
        case 'K': {
            int mode = (n_nums > 0) ? p1 : 0;
            int c0 = (mode == 1 || mode == 2) ? 0 : t->cur_c;
            int c1 = (mode == 0 || mode == 2) ? t->cols : (t->cur_c + 1);
            for (int c = clamp_i(c0, 0, t->cols); c < clamp_i(c1, 0, t->cols); c++) {
                t->screen[t->cur_r][c].ch = ' ';
                t->screen[t->cur_r][c].fg = UWB_COL_TEXT;
                t->screen[t->cur_r][c].bg = UWB_COL_TERM_BG;
            }
            break;
        }
        case 'J': {
            int mode = (n_nums > 0) ? p1 : 0;
            if (mode == 2 || mode == 3) {
                for (int r = 0; r < t->vis_rows; r++) clear_row(t, r);
                t->cur_r = 0; t->cur_c = 0;
            } else if (mode == 0) {
                for (int c = t->cur_c; c < t->cols; c++) t->screen[t->cur_r][c].ch = ' ';
                for (int r = t->cur_r + 1; r < t->vis_rows; r++) clear_row(t, r);
            }
            break;
        }
        case 'H':
        case 'f': {
            int rr = (p1 > 0 ? p1 : 1) - 1;
            int cc = (p2 > 0 ? p2 : 1) - 1;
            t->cur_r = clamp_i(rr, 0, t->vis_rows - 1);
            t->cur_c = clamp_i(cc, 0, t->cols - 1);
            break;
        }
        case 'A': t->cur_r = clamp_i(t->cur_r - (p1 > 0 ? p1 : 1), 0, t->vis_rows - 1); break;
        case 'B': t->cur_r = clamp_i(t->cur_r + (p1 > 0 ? p1 : 1), 0, t->vis_rows - 1); break;
        case 'C': t->cur_c = clamp_i(t->cur_c + (p1 > 0 ? p1 : 1), 0, t->cols - 1); break;
        case 'D': t->cur_c = clamp_i(t->cur_c - (p1 > 0 ? p1 : 1), 0, t->cols - 1); break;
        case 'G': t->cur_c = clamp_i((p1 > 0 ? p1 : 1) - 1, 0, t->cols - 1); break;
        default: break;
    }
}

static void feed_bytes(UwbTerm *t, const char *buf, size_t len) {
    for (size_t i = 0; i < len; i++) {
        unsigned char ch = (unsigned char)buf[i];
        if (t->esc_state == 0) {
            if (ch == 0x1Bu) {
                t->esc_state = 1;
                t->esc_len = 0;
            } else if (ch == '\r') {
                t->cur_c = 0;
            } else if (ch == '\n') {
                term_put_nl(t);
            } else if (ch == '\b' || ch == 0x7Fu) {
                if (t->cur_c > 0) t->cur_c--;
            } else if (ch == '\t') {
                int nxt = ((t->cur_c / 8) + 1) * 8;
                while (t->cur_c < nxt && t->cur_c < t->cols) term_put_char(t, ' ');
            } else if (ch >= 32u && ch < 127u) {
                term_put_char(t, (char)ch);
            }
        } else if (t->esc_state == 1) {
            if (ch == '[') { t->esc_state = 2; t->esc_len = 0; }
            else if (ch == ']') { t->esc_state = 3; t->esc_len = 0; }
            else { t->esc_state = 0; }
        } else if (t->esc_state == 2) {
            if (ch >= '@' && ch <= '~') {
                t->esc_buf[t->esc_len] = '\0';
                handle_csi(t, (char)ch);
                t->esc_state = 0;
            } else if (t->esc_len + 1 < (int)sizeof(t->esc_buf)) {
                t->esc_buf[t->esc_len++] = (char)ch;
            } else {
                t->esc_state = 0;
            }
        } else if (t->esc_state == 3) {
            if (ch == 0x07u || ch == '\\') t->esc_state = 0;
        }
    }
    t->dirty = true;
}

void uwb_term_init(UwbTerm *t, int px_w, int buf_lines) {
    if (!t) return;
    memset(t, 0, sizeof(*t));
    t->pty_fd = -1;
    t->child_pid = -1;
    t->vis_rows = UWB_TERM_VIS_ROWS;
    t->cols = clamp_i((px_w - 40) / 8, 60, UWB_TERM_MAX_COLS);
    t->cur_fg = UWB_COL_TEXT;
    t->cur_bg = UWB_COL_TERM_BG;
    for (int r = 0; r < UWB_TERM_VIS_ROWS; r++) clear_row(t, r);

    uwb_term_set_buf_lines(t, buf_lines);

    static const struct { const char *lbl; const char *cmd; } qb[6] = {
        { "ttyACM*",   "ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo no-tty\r" },
        { "dmesg",     "dmesg | tail -n 10\r" },
        { "lsusb",     "lsusb\r" },
        { "ip",        "ip -br addr\r" },
        { "latest.csv","head -n 14 csv/latest.csv 2>/dev/null\r" },
        { "clear",     "clear\r" }
    };
    t->btn_count = 6;
    for (int i = 0; i < 6; i++) {
        snprintf(t->btns[i].label, sizeof(t->btns[i].label), "%s", qb[i].lbl);
        snprintf(t->btns[i].cmd, sizeof(t->btns[i].cmd), "%s", qb[i].cmd);
    }
    t->dirty = true;
}

void uwb_term_set_buf_lines(UwbTerm *t, int buf_lines) {
    if (!t) return;
    int cap = clamp_i(buf_lines > 0 ? buf_lines : 100, UWB_TERM_MIN_BUF, UWB_TERM_MAX_BUF);
    if (t->hist && t->buf_cap == cap) return;

    UwbTermCell (*nhist)[UWB_TERM_MAX_COLS] = calloc((size_t)cap, sizeof(*nhist));
    if (!nhist) return;

    int keep = 0;
    if (t->hist && t->hist_count > 0) {
        keep = (t->hist_count < cap) ? t->hist_count : cap;
        int start = (t->hist_head - keep + t->buf_cap) % t->buf_cap;
        for (int k = 0; k < keep; k++) {
            int idx = (start + k) % t->buf_cap;
            memcpy(nhist[k], t->hist[idx], sizeof(nhist[k]));
        }
    }
    free(t->hist);
    t->hist = nhist;
    t->buf_cap = cap;
    t->hist_count = keep;
    t->hist_head = keep % cap;
    if (t->scroll_back > t->hist_count) t->scroll_back = t->hist_count;
    t->dirty = true;
}

void uwb_term_destroy(UwbTerm *t) {
    if (!t) return;
    if (t->pty_fd >= 0) { close(t->pty_fd); t->pty_fd = -1; }
    if (t->child_pid > 0) {
        kill(t->child_pid, SIGHUP);
        int st = 0;
        waitpid(t->child_pid, &st, WNOHANG);
        t->child_pid = -1;
    }
    free(t->hist);
    t->hist = NULL;
    t->alive = false;
}

bool uwb_term_spawn(UwbTerm *t) {
    if (!t) return false;
    struct winsize ws;
    memset(&ws, 0, sizeof(ws));
    ws.ws_row = (unsigned short)t->vis_rows;
    ws.ws_col = (unsigned short)t->cols;

    int master = -1;
    pid_t pid = forkpty(&master, NULL, NULL, &ws);
    if (pid < 0) return false;

    if (pid == 0) {
        setenv("TERM", "xterm-256color", 1);
        char *const sh1[] = { "/bin/bash", "--noprofile", "--norc", "-i", NULL };
        execv("/bin/bash", sh1);
        char *const sh2[] = { "/bin/sh", "-i", NULL };
        execv("/bin/sh", sh2);
        _exit(127);
    }

    int fl = fcntl(master, F_GETFL, 0);
    if (fl >= 0) fcntl(master, F_SETFL, fl | O_NONBLOCK);
    t->pty_fd = master;
    t->child_pid = (int)pid;
    t->alive = true;
    t->scroll_back = 0;
    return true;
}

bool uwb_term_poll(UwbTerm *t) {
    if (!t || !t->alive || t->pty_fd < 0) return false;
    char buf[4096];
    bool any = false;
    for (int iter = 0; iter < 8; iter++) {
        ssize_t n = read(t->pty_fd, buf, sizeof(buf));
        if (n > 0) {
            feed_bytes(t, buf, (size_t)n);
            any = true;
        } else {
            if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                int st = 0;
                if (t->child_pid > 0 && waitpid(t->child_pid, &st, WNOHANG) > 0) {
                    t->alive = false;
                    t->child_pid = -1;
                }
            }
            break;
        }
    }
    return any;
}

void uwb_term_write(UwbTerm *t, const char *data, size_t len) {
    if (!t || !t->alive || t->pty_fd < 0 || !data || len == 0) return;
    t->scroll_back = 0;
    (void)write(t->pty_fd, data, len);
    t->dirty = true;
}

void uwb_term_scroll(UwbTerm *t, int delta_lines) {
    if (!t) return;
    t->scroll_back = clamp_i(t->scroll_back + delta_lines, 0, t->hist_count);
    t->dirty = true;
}

bool uwb_term_on_click(UwbTerm *t, int mx, int my) {
    if (!t) return false;
    if (mx < t->panel_x || mx >= t->panel_x + t->panel_w ||
        my < t->panel_y || my >= t->panel_y + t->panel_h) {
        t->dragging_sb = false;
        return false;
    }
    t->focused = true;

    for (int i = 0; i < t->btn_count; i++) {
        const UwbTermBtn *b = &t->btns[i];
        if (mx >= b->rx && mx < b->rx + b->rw && my >= b->ry && my < b->ry + b->rh) {
            uwb_term_write(t, b->cmd, strlen(b->cmd));
            return true;
        }
    }

    if (mx >= t->sb_x - 4 && mx <= t->sb_x + t->sb_w + 4 &&
        my >= t->sb_y && my <= t->sb_y + t->sb_h) {
        t->dragging_sb = true;
        uwb_term_on_drag(t, my);
        return true;
    }
    t->dragging_sb = false;
    return true;
}

void uwb_term_on_drag(UwbTerm *t, int my) {
    if (!t || !t->dragging_sb || t->hist_count <= 0) return;
    int track = (t->sb_h > t->thumb_h) ? (t->sb_h - t->thumb_h) : 1;
    int rel = clamp_i(my - t->sb_y - t->thumb_h / 2, 0, track);
    /* Top of track = max scrollback, bottom of track = 0 (live) */
    double frac_from_top = (double)rel / (double)track;
    int sb = (int)((1.0 - frac_from_top) * (double)t->hist_count + 0.5);
    t->scroll_back = clamp_i(sb, 0, t->hist_count);
    t->dirty = true;
}

static const UwbTermCell *get_visible_row(const UwbTerm *t, int vis_r) {
    if (t->scroll_back == 0) return t->screen[vis_r];
    int total = t->hist_count + t->vis_rows;
    int top_abs = total - t->vis_rows - t->scroll_back;
    int abs_r = top_abs + vis_r;
    if (abs_r < 0) abs_r = 0;
    if (abs_r < t->hist_count && t->hist) {
        int oldest = (t->hist_head - t->hist_count + t->buf_cap) % t->buf_cap;
        int idx = (oldest + abs_r) % t->buf_cap;
        return t->hist[idx];
    }
    int sr = clamp_i(abs_r - t->hist_count, 0, t->vis_rows - 1);
    return t->screen[sr];
}

void uwb_term_render(UwbSurface *surf, int x, int y, int w, int h, UwbTerm *t) {
    if (!surf || !t) return;
    t->panel_x = x; t->panel_y = y; t->panel_w = w; t->panel_h = h;

    uint32_t bd = t->focused ? UWB_COL_CYAN : UWB_COL_BORDER;
    uwb_rect_bd(surf, x, y, w, h, UWB_COL_TERM_BG, bd);

    /* Top header strip (26 px) */
    uwb_rect(surf, x + 1, y + 1, w - 2, 26, UWB_COL_PANEL);
    uwb_rect(surf, x + 1, y + 27, w - 2, 1, UWB_COL_BORDER);

    char title[96];
    if (t->scroll_back > 0) {
        snprintf(title, sizeof(title), "SHELL (~/uwb)   BUF:%d/%dL   SCROLL -%d",
                 t->hist_count, t->buf_cap, t->scroll_back);
    } else {
        snprintf(title, sizeof(title), "SHELL (~/uwb)   BUF:%d/%dL   %s",
                 t->hist_count, t->buf_cap, t->focused ? "FOCUSED" : "CLICK TO TYPE");
    }
    uwb_text(surf, x + 10, y + 7, title, t->focused ? UWB_COL_CYAN : UWB_COL_MUTED, 1);

    /* Quick buttons right-aligned before scrollbar */
    int bx = x + w - 22;
    for (int i = t->btn_count - 1; i >= 0; i--) {
        int lw = uwb_text_w(t->btns[i].label, 1);
        int bw = lw + 16;
        bx -= (bw + 6);
        t->btns[i].rx = bx;
        t->btns[i].ry = y + 3;
        t->btns[i].rw = bw;
        t->btns[i].rh = 20;
        uwb_rect_bd(surf, bx, y + 3, bw, 20, UWB_COL_CARD, UWB_COL_BORDER);
        uwb_text(surf, bx + 8, y + 7, t->btns[i].label, UWB_COL_TEXT, 1);
    }

    /* Terminal 8 rows */
    int ty0 = y + 32;
    int tx0 = x + 10;
    int row_h = 18;
    int max_cols = clamp_i((w - 34) / 8, 40, t->cols);

    for (int r = 0; r < t->vis_rows; r++) {
        const UwbTermCell *row = get_visible_row(t, r);
        int ry = ty0 + r * row_h;
        char run[UWB_TERM_MAX_COLS + 1];
        int c = 0;
        while (c < max_cols) {
            uint32_t fg = row[c].fg;
            uint32_t bg = row[c].bg;
            int start = c;
            int rlen = 0;
            while (c < max_cols && row[c].fg == fg && row[c].bg == bg) {
                run[rlen++] = row[c].ch ? row[c].ch : ' ';
                c++;
            }
            while (rlen > 0 && run[rlen - 1] == ' ' && bg == UWB_COL_TERM_BG) rlen--;
            if (bg != UWB_COL_TERM_BG) {
                uwb_rect(surf, tx0 + start * 8, ry, (c - start) * 8, 15, bg);
            }
            if (rlen > 0) {
                run[rlen] = '\0';
                uwb_text(surf, tx0 + start * 8, ry + 2, run, fg, 1);
            }
        }
        if (t->scroll_back == 0 && t->focused && r == t->cur_r && t->cur_c < max_cols) {
            uwb_rect(surf, tx0 + t->cur_c * 8, ry + 1, 7, 14, UWB_COL_CYAN);
            char cur_s[2] = { row[t->cur_c].ch ? row[t->cur_c].ch : ' ', '\0' };
            if (cur_s[0] != ' ') uwb_text(surf, tx0 + t->cur_c * 8, ry + 2, cur_s, UWB_COL_TERM_BG, 1);
        }
    }

    /* Scrollbar track on right */
    t->sb_w = 12;
    t->sb_x = x + w - 16;
    t->sb_y = y + 32;
    t->sb_h = h - 38;
    uwb_rect_bd(surf, t->sb_x, t->sb_y, t->sb_w, t->sb_h, 0x0A1324u, UWB_COL_BORDER);

    int total_lines = t->hist_count + t->vis_rows;
    int th = (total_lines > t->vis_rows) ? (t->sb_h * t->vis_rows) / total_lines : t->sb_h;
    if (th < 18) th = 18;
    if (th > t->sb_h) th = t->sb_h;
    t->thumb_h = th;
    int track = (t->sb_h > th) ? (t->sb_h - th) : 0;
    double frac_from_top = (t->hist_count > 0) ? (1.0 - (double)t->scroll_back / (double)t->hist_count) : 1.0;
    t->thumb_y = t->sb_y + (int)(frac_from_top * (double)track + 0.5);
    uwb_rect(surf, t->sb_x + 2, t->thumb_y, t->sb_w - 4, th,
             (t->scroll_back > 0 || t->dragging_sb) ? UWB_COL_CYAN : UWB_COL_MUTED);
}
