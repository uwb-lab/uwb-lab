#ifndef UWB_MATH_H
#define UWB_MATH_H

#include "uwb_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double samples[UWB_NUM_PAIRS][UWB_DIAG_WIN];
    int    counts[UWB_NUM_PAIRS];
    int    heads[UWB_NUM_PAIRS];
    double kf_x[UWB_NUM_PAIRS];
    double kf_p[UWB_NUM_PAIRS];
    double kf_r[UWB_NUM_PAIRS];
    bool   kf_init[UWB_NUM_PAIRS];
} UwbPairBuf;

typedef struct {
    double res_m[UWB_NUM_ANCHORS][UWB_DIAG_WIN];
    int    counts[UWB_NUM_ANCHORS];
    int    heads[UWB_NUM_ANCHORS];
} UwbDiagBuf;

bool uwb_parse_line(const char *line, uint64_t rx_ns, uint64_t seq, UwbRawPacket *out);

void uwb_pair_push(UwbPairBuf *buf, const UwbRawPacket *pkt);
bool uwb_pair_stats(const UwbPairBuf *buf, int i, int j, double *out_med_m, double *out_min_m, double *out_max_m);
bool uwb_pair_sigma(const UwbPairBuf *buf, int i, int j, double *out_sigma_m);

bool uwb_solve_autogeo(const UwbRoomConfig *cfg, const UwbPairBuf *pairs, UwbAutoGeomResult *out);
bool uwb_solve_live_pose(const UwbRoomConfig *cfg, const UwbRawPacket *pkt, const UwbDronePose *prev_pose, UwbDronePose *out);
void uwb_update_diag(UwbRoomConfig *cfg, UwbDiagBuf *diag, const UwbDronePose *pose);
void uwb_compute_ring_anchor_diag(UwbRoomConfig *cfg, const UwbPairBuf *pairs);
void uwb_compute_err_dist(const UwbRoomConfig *cfg, const UwbPairBuf *pairs, const UwbDiagBuf *diag, const UwbDronePose *pose, UwbErrDist *out);

#ifdef __cplusplus
}
#endif

#endif /* UWB_MATH_H */
