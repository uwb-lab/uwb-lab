#ifndef UWB_TERM_H
#define UWB_TERM_H

#include "uwb_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UWB_TERM_MAX_COLS 192
#define UWB_TERM_VIS_ROWS 8
#define UWB_TERM_MIN_BUF  20
#define UWB_TERM_MAX_BUF  2000

typedef struct {
    char     ch;
    uint32_t fg;
    uint32_t bg;
} UwbTermCell;

typedef struct {
    char label[16];
    char cmd[128];
    int  rx, ry, rw, rh;
} UwbTermBtn;

typedef struct {
    int  pty_fd;
    int  child_pid;
    bool alive;
    bool focused;

    int  cols;
    int  vis_rows; /* 8 visible rows */
    int  cur_r;
    int  cur_c;
    uint32_t cur_fg;
    uint32_t cur_bg;
    int  esc_state;
    char esc_buf[64];
    int  esc_len;

    UwbTermCell screen[UWB_TERM_VIS_ROWS][UWB_TERM_MAX_COLS];
    UwbTermCell (*hist)[UWB_TERM_MAX_COLS];
    int  buf_cap;     /* configured scrollback lines from JSON (default 100) */
    int  hist_head;
    int  hist_count;
    int  scroll_back; /* 0 = live bottom, >0 = scrolled up */

    int  panel_x, panel_y, panel_w, panel_h;
    int  sb_x, sb_y, sb_w, sb_h;
    int  thumb_y, thumb_h;
    bool dragging_sb;

    UwbTermBtn btns[6];
    int  btn_count;
    bool dirty;
} UwbTerm;

void uwb_term_init(UwbTerm *t, int px_w, int buf_lines);
void uwb_term_set_buf_lines(UwbTerm *t, int buf_lines);
void uwb_term_destroy(UwbTerm *t);
bool uwb_term_spawn(UwbTerm *t);
bool uwb_term_poll(UwbTerm *t);
void uwb_term_write(UwbTerm *t, const char *data, size_t len);
void uwb_term_scroll(UwbTerm *t, int delta_lines);
bool uwb_term_on_click(UwbTerm *t, int mx, int my);
void uwb_term_on_drag(UwbTerm *t, int my);
void uwb_term_render(UwbSurface *surf, int x, int y, int w, int h, UwbTerm *t);

#ifdef __cplusplus
}
#endif

#endif /* UWB_TERM_H */
