#ifndef UWB_TYPES_H
#define UWB_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UWB_SW_VERSION     "v1.0"
#ifndef UWB_BUILD_VERSION
#define UWB_BUILD_VERSION  "dev"
#endif

#define UWB_NUM_ANCHORS    5
#define UWB_NUM_PAIRS      ((UWB_NUM_ANCHORS * (UWB_NUM_ANCHORS - 1)) / 2)
#define UWB_DIAG_WIN       40
#define UWB_HIST_BINS      7
#define UWB_LOG_LINE_LEN   160
#define UWB_TRAIL_MAX      120

#define UWB_HDMI_W         1920
#define UWB_HDMI_H         1080

#define UWB_M_PER_INCH     0.0254
#define UWB_INCHES_PER_M   39.37007874015748

/* Units setting in room_config.json: 1 = meters, 2 = inches (default 2) */
#define UWB_UNIT_METERS    1
#define UWB_UNIT_INCHES    2

/* Dark CAD color palette (XRGB8888 / ARGB8888) */
#define UWB_COL_BG         0x0B1220u
#define UWB_COL_PANEL      0x111A2Eu
#define UWB_COL_CARD       0x162238u
#define UWB_COL_BORDER     0x26354Fu
#define UWB_COL_TEXT       0xF1F5F9u
#define UWB_COL_MUTED      0x94A3B8u
#define UWB_COL_CYAN       0x38BDF8u
#define UWB_COL_EMERALD    0x10B981u
#define UWB_COL_EMERALD_DK 0x064E3Bu
#define UWB_COL_AMBER      0xF59E0Bu
#define UWB_COL_ROSE       0xF43F5Eu
#define UWB_COL_GRID       0x1B2940u
#define UWB_COL_TERM_BG    0x060B14u

typedef enum {
    UWB_HEALTH_IDLE = 0,
    UWB_HEALTH_OK   = 1,
    UWB_HEALTH_NLOS = 2,
    UWB_HEALTH_JIT  = 3
} UwbAnchorHealth;

typedef enum {
    UWB_PKT_NONE = 0,
    UWB_PKT_RING = 1,
    UWB_PKT_TDOA = 2,
    UWB_PKT_RTAG = 3,
    UWB_PKT_SEQ5 = 4
} UwbPacketKind;

typedef enum {
    UWB_MODE_NONE = 0,
    UWB_MODE_3D   = 1,
    UWB_MODE_25D  = 2
} UwbSolveMode;

typedef struct {
    char            name[8];
    double          x;
    double          y;
    double          z;
    bool            pin_xy;
    bool            lock_z;
    double          ant_delay_cm;
    double          signed_median_cm;
    double          robust_sigma_cm;
    double          latest_res_cm;
    double          res_min_cm;
    double          res_max_cm;
    double          res_span_cm;
    int             sample_count;
    /* Per-anchor RING pair diagnostics (live even before TDoA or when unpinned) */
    double          ring_min_cm;
    double          ring_max_cm;
    double          ring_jit_cm;
    double          ring_sigma_cm;
    int             ring_samples;
    UwbAnchorHealth health;
} UwbAnchor;

/* Error distribution across active samples:
 * bins: [<-20, -20..-10, -10..-3, -3..+3, +3..+10, +10..+20, >+20 cm] */
typedef struct {
    int    bins[UWB_HIST_BINS];
    int    total;
    double min_cm;
    double max_cm;
    double p50_cm;
    double p95_abs_cm;
    double sigma_cm;
    bool   from_tdoa;
} UwbErrDist;

typedef struct {
    int       units;           /* 1 = meters, 2 = inches (default 2) */
    double    room_lx;
    double    room_ly;
    double    room_lz;
    double    default_drone_z;
    bool      lock_drone_z;
    int       ref_anchor_idx;  /* 0 = A0 */
    UwbAnchor anchors[UWB_NUM_ANCHORS];

    char      lab_ip[64];
    char      drone_ip[64];
    int       udp_port;        /* default 5601 */
    int       http_csv_port;   /* default 8080 (0 disables) */

    char      serial_a0[64];
    char      serial_a255[64];
    int       baud_rate;

    bool      cross_wall;
    bool      auto_jitter_excl;
    double    jitter_thresh_cm;
    uint32_t  ignored_pair_mask;
    uint32_t  disabled_anchor_mask;

    char      save_file[64];   /* editable Save/Restore filename inside csv/ */
    int       term_buf_lines;  /* scrollback lines (default 100) */
    int       csv_dump_sec;    /* auto-dump period in seconds (default 1) */
} UwbRoomConfig;

typedef struct {
    uint64_t      seq;
    uint64_t      rx_ns;
    uint32_t      round_id;
    UwbPacketKind kind;
    int           tdoa_ref_idx;
    uint32_t      valid_mask;
    double        pair_dist_m[UWB_NUM_PAIRS];
    double        tdoa_diff_m[UWB_NUM_ANCHORS];
    double        range_m[UWB_NUM_ANCHORS];
    char          raw_line[UWB_LOG_LINE_LEN];
} UwbRawPacket;

typedef struct {
    uint64_t     seq;
    uint64_t     solve_ns;
    bool         valid;
    double       x;
    double       y;
    double       z;
    double       rms_cm;
    UwbSolveMode mode;
    int          used_anchors;
    uint32_t     residual_mask;
    double       residuals_cm[UWB_NUM_ANCHORS];
    double       rx_hz;
    /* Adaptive 6-DoF IEKF internal state [x,y,z,vx,vy,vz] */
    bool         kf_init;
    double       kf_vel[3];
    double       kf_P[36];
    double       kf_r_var[UWB_NUM_ANCHORS];
    double       kf_innov_lp[3];
    double       kf_motion;
    int          kf_jump_streak;
} UwbDronePose;

typedef struct {
    bool   converged;
    int    used_pairs;
    double rms_cm;
    double max_pair_err_cm;
    double est_xy[UWB_NUM_ANCHORS][2];
    double est_z[UWB_NUM_ANCHORS];
    double pair_residuals_cm[UWB_NUM_PAIRS];
    char   status_msg[96];
} UwbAutoGeomResult;

typedef struct {
    uint32_t *pixels;
    int       width;
    int       height;
    int       stride_px;
    bool      is_argb;
} UwbSurface;

static inline int uwb_pair_index(int i, int j) {
    if (i > j) { int t = i; i = j; j = t; }
    if (i < 0 || j >= UWB_NUM_ANCHORS || i == j) return -1;
    return i * UWB_NUM_ANCHORS - (i * (i + 1)) / 2 + (j - i - 1);
}

#ifdef __cplusplus
}
#endif

#endif /* UWB_TYPES_H */
