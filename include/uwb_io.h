#ifndef UWB_IO_H
#define UWB_IO_H

#include "uwb_math.h"
#include "uwb_proto.h"

#include <netinet/in.h>
#include <pthread.h>

#ifdef __cplusplus
extern "C" {
#endif

uint64_t uwb_now_ns(void);

void uwb_cfg_defaults(UwbRoomConfig *cfg);
bool uwb_cfg_load_json(const char *path, UwbRoomConfig *cfg, char *err, size_t err_cap);
bool uwb_cfg_save_json(const char *path, const UwbRoomConfig *cfg, char *err, size_t err_cap);

/* Build full snapshot CSV (latest.csv or user save_file) */
bool uwb_csv_write_snapshot(
    const char *path,
    const UwbRoomConfig *cfg,
    const UwbPairBuf *pairs,
    const UwbDronePose *pose,
    const UwbAutoGeomResult *autogeo,
    const UwbErrDist *err_dist
);
bool uwb_csv_append_flight(const char *path, const UwbDronePose *pose, double uptime_s, bool reset_file);
bool uwb_csv_save_checkpoint(
    const char *csv_dir,
    const char *filename,
    const UwbRoomConfig *cfg,
    const UwbPairBuf *pairs,
    const UwbDronePose *pose,
    const UwbAutoGeomResult *autogeo,
    char *out_path,
    size_t out_cap
);
bool uwb_csv_load_checkpoint(
    const char *csv_dir,
    const char *filename,
    UwbRoomConfig *cfg,
    UwbPairBuf *pairs,
    int *out_pairs,
    char *out_path,
    size_t out_cap
);

/* Atomic PNG writer (XRGB8888 pixel buffer -> 24-bit RGB PNG) */
bool uwb_screen_write_png(const char *path, const uint32_t *pixels_xrgb, int width, int height);

/* Simple non-blocking thread worker for USB A0/A255 + UDP (4 structs) + optional HTTP CSV server */
typedef struct {
    pthread_mutex_t mu;
    pthread_t       io_thread;
    pthread_t       http_thread;
    volatile bool   running;
    volatile bool   reconnect_req;
    volatile bool   push_cfg_req;
    bool            http_up;

    UwbRoomConfig   cfg;
    UwbPairBuf      pairs;
    UwbDiagBuf      diag;
    UwbDronePose    last_pose;
    UwbRawPacket    last_raw;
    uint64_t        pose_seq;

    bool            a0_up;
    bool            a255_up;
    bool            udp_up;
    bool            drone_udp_up;
    bool            drone_synced;
    char            a0_dev[32];
    char            a255_dev[32];
    char            drone_peer_ip[64];
    uint16_t        drone_peer_port;
    uint64_t        a0_pkts;
    uint64_t        a255_pkts;
    uint64_t        udp_pkts;
    uint64_t        last_rx_ns;
    uint64_t        last_raw_udp_ns;
    uint64_t        last_ring_ns;
    uint16_t        pending_cfg_seq;
    int             cfg_retries;
    uint64_t        cfg_last_tx_ns;
    double          ring_hz;
    double          tag_hz;
    char            rx_preview[96];
    char            status[96];
    char            csv_dir[128];
} UwbWorker;

bool uwb_worker_start(UwbWorker *w, const UwbRoomConfig *cfg, const char *csv_dir, bool start_http);
void uwb_worker_stop(UwbWorker *w);
void uwb_worker_update_cfg(UwbWorker *w, const UwbRoomConfig *cfg);
void uwb_worker_reconnect(UwbWorker *w);
void uwb_worker_push_cfg(UwbWorker *w);
void uwb_worker_load_pairs(UwbWorker *w, const UwbPairBuf *pairs);
void uwb_worker_reset_pose_diag(UwbWorker *w);
bool uwb_worker_run_autogeo(UwbWorker *w, UwbAutoGeomResult *out);
void uwb_worker_snapshot(UwbWorker *w, UwbRoomConfig *out_cfg, UwbPairBuf *out_pairs, UwbDronePose *out_pose, uint64_t *out_seq);
void uwb_worker_err_dist(UwbWorker *w, UwbErrDist *out);

/* UDP helpers shared by drone daemon */
int  uwb_udp_open_server(uint16_t port, int *out_errno);
int  uwb_udp_open_client(void);
bool uwb_udp_parse_addr(const char *ip, uint16_t port, struct sockaddr_in *out);

#ifdef __cplusplus
}
#endif

#endif /* UWB_IO_H */
