#ifndef UWB_UI_H
#define UWB_UI_H

#include "uwb_io.h"
#include "uwb_term.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal integer 2D primitives (implemented in uwb_ui.c) */
void uwb_px(UwbSurface *s, int x, int y, uint32_t col);
void uwb_rect(UwbSurface *s, int x, int y, int w, int h, uint32_t col);
void uwb_rect_bd(UwbSurface *s, int x, int y, int w, int h, uint32_t bg, uint32_t bd);
void uwb_line(UwbSurface *s, int x0, int y0, int x1, int y1, uint32_t col);
void uwb_circle(UwbSurface *s, int cx, int cy, int r, uint32_t col, bool filled);
int  uwb_text_w(const char *txt, int scale);
void uwb_text(UwbSurface *s, int x, int y, const char *txt, uint32_t col, int scale);

typedef enum {
    UWB_FLD_NONE = 0,
    UWB_FLD_NUM,
    UWB_FLD_TEXT,
    UWB_FLD_TOGGLE,
    UWB_FLD_BTN
} UwbUiFieldType;

typedef enum {
    UWB_ACT_NONE = 0,
    UWB_ACT_CONN_A0,
    UWB_ACT_CONN_A255,
    UWB_ACT_TOGGLE_RUN,
    UWB_ACT_AUTOGEO,
    UWB_ACT_SAVE_CSV,
    UWB_ACT_LOAD_CSV,
    UWB_ACT_EXIT
} UwbUiAction;

typedef struct {
    UwbUiFieldType type;
    UwbUiAction    action;
    char           key[32];
    double         min_v;
    double         max_v;
    int            rx, ry, rw, rh;
} UwbUiBox;

#define UWB_UI_MAX_BOXES 64

typedef struct {
    bool      run_live;
    int       focus_idx;
    bool      editing;
    bool      replace_on_type;
    char      edit_buf[64];

    UwbUiBox  boxes[UWB_UI_MAX_BOXES];
    int       box_count;

    int       pair_rx[UWB_NUM_PAIRS];
    int       pair_ry[UWB_NUM_PAIRS];
    int       pair_rw[UWB_NUM_PAIRS];
    int       pair_rh[UWB_NUM_PAIRS];
    int       pair_pidx[UWB_NUM_PAIRS];
    int       pair_cnt;

    char      toast[96];
    uint32_t  toast_col;

    double    trail[UWB_TRAIL_MAX][3];
    int       trail_cnt;
    int       trail_head;
} UwbUiState;

void uwb_ui_init(UwbUiState *ui);
void uwb_ui_push_trail(UwbUiState *ui, const UwbDronePose *pose);
void uwb_ui_clear_trail(UwbUiState *ui);
void uwb_ui_commit(UwbUiState *ui, UwbRoomConfig *cfg, bool *out_dirty);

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
);

UwbUiAction uwb_ui_on_click(UwbUiState *ui, int mx, int my, UwbRoomConfig *cfg, bool *out_dirty);
bool        uwb_ui_on_key(UwbUiState *ui, char ch, bool bs, bool ent, bool tab, bool esc, UwbRoomConfig *cfg, bool *out_dirty);

#ifdef __cplusplus
}
#endif

#endif /* UWB_UI_H */
