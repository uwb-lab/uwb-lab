#include "uwb_proto.h"

#include <stdio.h>
#include <string.h>

static void put_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void put_f32(uint8_t *p, float v) {
    uint32_t u = 0;
    memcpy(&u, &v, 4);
    put_u32(p, u);
}

static uint16_t get_u16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t get_u32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static float get_f32(const uint8_t *p) {
    uint32_t u = get_u32(p);
    float v = 0.0f;
    memcpy(&v, &u, 4);
    return v;
}

static void write_hdr(uint8_t *out, uint8_t type, uint16_t seq, uint16_t len) {
    put_u16(out + 0, UWB_PROTO_MAGIC);
    out[2] = (uint8_t)UWB_PROTO_VER;
    out[3] = type;
    put_u16(out + 4, seq);
    put_u16(out + 6, len);
}

size_t uwb_proto_encode_get_cfg(uint16_t seq, uint8_t *out, size_t cap) {
    if (!out || cap < UWB_PROTO_HDR_LEN) return 0;
    write_hdr(out, (uint8_t)UWB_MSG_GET_CFG, seq, 0);
    return UWB_PROTO_HDR_LEN;
}

size_t uwb_proto_encode_ack(uint16_t seq, uint8_t ack_type, uint8_t *out, size_t cap) {
    if (!out || cap < UWB_PROTO_HDR_LEN + 1u) return 0;
    write_hdr(out, (uint8_t)UWB_MSG_ACK, seq, 1u);
    out[UWB_PROTO_HDR_LEN] = ack_type;
    return UWB_PROTO_HDR_LEN + 1u;
}

/* Fixed CFG payload layout (184 bytes):
 *   [0]     units (1=M, 2=IN)
 *   [1]     lock_drone_z
 *   [2]     ref_anchor_idx
 *   [3]     cross_wall
 *   [4]     auto_jitter_excl
 *   [5]     csv_dump_sec
 *   [6..7]  udp_port (u16)
 *   [8..11] room_lx (f32)
 *   [12..15] room_ly (f32)
 *   [16..19] room_lz (f32)
 *   [20..23] default_drone_z (f32)
 *   [24..27] jitter_thresh_cm (f32)
 *   [28..31] ignored_pair_mask (u32)
 *   [32..35] disabled_anchor_mask (u32)
 *   [36..135] 5 anchors * 20 bytes:
 *       x(f32), y(f32), z(f32), ant_delay_cm(f32), pin_xy(u8), lock_z(u8), pad(2)
 *   [136..167] save_file (32 bytes, NUL terminated)
 *   [168..183] reserved (16 bytes)
 */
#define CFG_PAY_LEN 184u

size_t uwb_proto_encode_cfg(uint16_t seq, const UwbRoomConfig *cfg, uint8_t *out, size_t cap) {
    if (!cfg || !out || cap < UWB_PROTO_HDR_LEN + CFG_PAY_LEN) return 0;
    uint8_t *p = out + UWB_PROTO_HDR_LEN;
    memset(p, 0, CFG_PAY_LEN);

    p[0] = (uint8_t)((cfg->units == UWB_UNIT_METERS) ? UWB_UNIT_METERS : UWB_UNIT_INCHES);
    p[1] = cfg->lock_drone_z ? 1u : 0u;
    p[2] = (uint8_t)(cfg->ref_anchor_idx & 0xFF);
    p[3] = cfg->cross_wall ? 1u : 0u;
    p[4] = cfg->auto_jitter_excl ? 1u : 0u;
    p[5] = (uint8_t)(cfg->csv_dump_sec > 0 ? cfg->csv_dump_sec : 1);
    put_u16(p + 6, (uint16_t)(cfg->udp_port > 0 ? cfg->udp_port : 5601));
    put_f32(p + 8,  (float)cfg->room_lx);
    put_f32(p + 12, (float)cfg->room_ly);
    put_f32(p + 16, (float)cfg->room_lz);
    put_f32(p + 20, (float)cfg->default_drone_z);
    put_f32(p + 24, (float)cfg->jitter_thresh_cm);
    put_u32(p + 28, cfg->ignored_pair_mask);
    put_u32(p + 32, cfg->disabled_anchor_mask);

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        uint8_t *ap = p + 36 + (size_t)i * 20u;
        put_f32(ap + 0,  (float)cfg->anchors[i].x);
        put_f32(ap + 4,  (float)cfg->anchors[i].y);
        put_f32(ap + 8,  (float)cfg->anchors[i].z);
        put_f32(ap + 12, (float)cfg->anchors[i].ant_delay_cm);
        ap[16] = cfg->anchors[i].pin_xy ? 1u : 0u;
        ap[17] = cfg->anchors[i].lock_z ? 1u : 0u;
    }
    snprintf((char *)(p + 136), 32, "%.31s", cfg->save_file);

    write_hdr(out, (uint8_t)UWB_MSG_CFG, seq, (uint16_t)CFG_PAY_LEN);
    return UWB_PROTO_HDR_LEN + CFG_PAY_LEN;
}

/* Fixed RAW payload layout (28 bytes):
 *   [0..3] seq (u32)
 *   [4]    kind (u8)
 *   [5]    ref_idx (u8)
 *   [6..7] valid_mask (u16)
 *   [8..27] val[5] (5 * f32)
 */
#define RAW_PAY_LEN 28u

size_t uwb_proto_encode_raw(uint16_t seq, const UwbRawPacket *pkt, uint8_t *out, size_t cap) {
    if (!pkt || !out || cap < UWB_PROTO_HDR_LEN + RAW_PAY_LEN) return 0;
    uint8_t *p = out + UWB_PROTO_HDR_LEN;
    memset(p, 0, RAW_PAY_LEN);

    put_u32(p + 0, (uint32_t)pkt->seq);
    p[4] = (uint8_t)pkt->kind;
    p[5] = (uint8_t)(pkt->tdoa_ref_idx >= 0 ? pkt->tdoa_ref_idx : 0);
    put_u16(p + 6, (uint16_t)(pkt->valid_mask & 0xFFFFu));
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        double v = (pkt->kind == UWB_PKT_TDOA) ? pkt->tdoa_diff_m[i] : pkt->range_m[i];
        put_f32(p + 8 + (size_t)i * 4u, (float)v);
    }

    write_hdr(out, (uint8_t)UWB_MSG_RAW, seq, (uint16_t)RAW_PAY_LEN);
    return UWB_PROTO_HDR_LEN + RAW_PAY_LEN;
}

/* Fixed POSE payload layout (56 bytes):
 *   [0..3]   seq (u32)
 *   [4..7]   x (f32)
 *   [8..11]  y (f32)
 *   [12..15] z (f32)
 *   [16..19] rms_cm (f32)
 *   [20..23] rx_hz (f32)
 *   [24]     used_anchors (u8)
 *   [25]     mode (u8)
 *   [26]     a255_up (u8)
 *   [27]     valid (u8)
 *   [28..31] bad_pkts (u32)
 *   [32..35] uptime_s (u32)
 *   [36..55] res_cm[5] (5 * f32)
 */
#define POSE_PAY_LEN 56u

size_t uwb_proto_encode_pose(
    uint16_t seq, const UwbDronePose *pose,
    bool a255_up, uint32_t bad_pkts, uint32_t uptime_s,
    uint8_t *out, size_t cap
) {
    if (!pose || !out || cap < UWB_PROTO_HDR_LEN + POSE_PAY_LEN) return 0;
    uint8_t *p = out + UWB_PROTO_HDR_LEN;
    memset(p, 0, POSE_PAY_LEN);

    put_u32(p + 0, (uint32_t)pose->seq);
    put_f32(p + 4, (float)pose->x);
    put_f32(p + 8, (float)pose->y);
    put_f32(p + 12, (float)pose->z);
    put_f32(p + 16, (float)pose->rms_cm);
    put_f32(p + 20, (float)pose->rx_hz);
    p[24] = (uint8_t)pose->used_anchors;
    p[25] = (uint8_t)pose->mode;
    p[26] = a255_up ? 1u : 0u;
    p[27] = pose->valid ? 1u : 0u;
    put_u32(p + 28, bad_pkts);
    put_u32(p + 32, uptime_s);
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        put_f32(p + 36 + (size_t)i * 4u, (float)pose->residuals_cm[i]);
    }

    write_hdr(out, (uint8_t)UWB_MSG_POSE, seq, (uint16_t)POSE_PAY_LEN);
    return UWB_PROTO_HDR_LEN + POSE_PAY_LEN;
}

bool uwb_proto_parse_hdr(const uint8_t *buf, size_t len, UwbProtoHdr *out_hdr, const uint8_t **out_pay) {
    if (!buf || !out_hdr || len < UWB_PROTO_HDR_LEN) return false;
    uint16_t magic = get_u16(buf + 0);
    if (magic != UWB_PROTO_MAGIC) return false;
    uint8_t ver = buf[2];
    if (ver != UWB_PROTO_VER) return false;
    uint16_t plen = get_u16(buf + 6);
    if (UWB_PROTO_HDR_LEN + (size_t)plen > len || plen > UWB_PROTO_MAX_FRAME) return false;

    out_hdr->magic = magic;
    out_hdr->ver   = ver;
    out_hdr->type  = buf[3];
    out_hdr->seq   = get_u16(buf + 4);
    out_hdr->len   = plen;
    if (out_pay) *out_pay = buf + UWB_PROTO_HDR_LEN;
    return true;
}

bool uwb_proto_decode_ack(const uint8_t *pay, size_t len, uint8_t *out_ack_type) {
    if (!pay || len < 1u) return false;
    if (out_ack_type) *out_ack_type = pay[0];
    return true;
}

bool uwb_proto_decode_cfg(const uint8_t *pay, size_t len, UwbRoomConfig *io_cfg) {
    if (!pay || !io_cfg || len < CFG_PAY_LEN) return false;

    /* Note: deliberately preserve io_cfg->lab_ip, serial_*, term_buf_lines, http_csv_port */
    io_cfg->units = (pay[0] == UWB_UNIT_METERS) ? UWB_UNIT_METERS : UWB_UNIT_INCHES;
    io_cfg->lock_drone_z = (pay[1] != 0);
    if (pay[2] < UWB_NUM_ANCHORS) io_cfg->ref_anchor_idx = (int)pay[2];
    io_cfg->cross_wall = (pay[3] != 0);
    io_cfg->auto_jitter_excl = (pay[4] != 0);
    if (pay[5] >= 1 && pay[5] <= 60) io_cfg->csv_dump_sec = (int)pay[5];
    uint16_t up = get_u16(pay + 6);
    if (up > 0) io_cfg->udp_port = (int)up;

    double rx = (double)get_f32(pay + 8);
    double ry = (double)get_f32(pay + 12);
    double rz = (double)get_f32(pay + 16);
    double dz = (double)get_f32(pay + 20);
    double jt = (double)get_f32(pay + 24);
    if (rx >= 0.5 && rx <= 100.0) io_cfg->room_lx = rx;
    if (ry >= 0.5 && ry <= 100.0) io_cfg->room_ly = ry;
    if (rz >= 0.5 && rz <= 30.0)  io_cfg->room_lz = rz;
    if (dz >= 0.0 && dz <= 30.0)  io_cfg->default_drone_z = dz;
    if (jt >= 0.0 && jt <= 500.0) io_cfg->jitter_thresh_cm = jt;

    io_cfg->ignored_pair_mask = get_u32(pay + 28);
    io_cfg->disabled_anchor_mask = get_u32(pay + 32);

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        const uint8_t *ap = pay + 36 + (size_t)i * 20u;
        snprintf(io_cfg->anchors[i].name, sizeof(io_cfg->anchors[i].name), "A%d", i);
        io_cfg->anchors[i].x = (double)get_f32(ap + 0);
        io_cfg->anchors[i].y = (double)get_f32(ap + 4);
        io_cfg->anchors[i].z = (double)get_f32(ap + 8);
        io_cfg->anchors[i].ant_delay_cm = (double)get_f32(ap + 12);
        io_cfg->anchors[i].pin_xy = (ap[16] != 0);
        io_cfg->anchors[i].lock_z = (ap[17] != 0);
    }
    if (pay[136] != '\0') {
        char tmp[33];
        memcpy(tmp, pay + 136, 32);
        tmp[32] = '\0';
        snprintf(io_cfg->save_file, sizeof(io_cfg->save_file), "%s", tmp);
    }
    return true;
}

bool uwb_proto_decode_raw(const uint8_t *pay, size_t len, UwbRawPacket *out_pkt) {
    if (!pay || !out_pkt || len < RAW_PAY_LEN) return false;
    memset(out_pkt, 0, sizeof(*out_pkt));

    out_pkt->seq = (uint64_t)get_u32(pay + 0);
    out_pkt->kind = (UwbPacketKind)pay[4];
    out_pkt->tdoa_ref_idx = (int)pay[5];
    out_pkt->valid_mask = (uint32_t)get_u16(pay + 6);

    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        double v = (double)get_f32(pay + 8 + (size_t)i * 4u);
        if (out_pkt->kind == UWB_PKT_TDOA) {
            out_pkt->tdoa_diff_m[i] = v;
        } else {
            out_pkt->range_m[i] = v;
        }
    }

    if (out_pkt->kind == UWB_PKT_TDOA) {
        int off = snprintf(out_pkt->raw_line, sizeof(out_pkt->raw_line), "TDOA,%u", (unsigned)out_pkt->seq);
        for (int i = 0; i < UWB_NUM_ANCHORS && off < (int)sizeof(out_pkt->raw_line) - 16; i++) {
            if ((out_pkt->valid_mask & (1u << i)) && i != out_pkt->tdoa_ref_idx) {
                off += snprintf(out_pkt->raw_line + off, sizeof(out_pkt->raw_line) - (size_t)off,
                                ",%d-%d:%.3f", out_pkt->tdoa_ref_idx, i, out_pkt->tdoa_diff_m[i]);
            }
        }
    } else if (out_pkt->kind == UWB_PKT_RTAG || out_pkt->kind == UWB_PKT_SEQ5) {
        const char *tag = (out_pkt->kind == UWB_PKT_RTAG) ? "RTAG" : "SEQ5";
        int off = snprintf(out_pkt->raw_line, sizeof(out_pkt->raw_line), "%s,%u", tag, (unsigned)out_pkt->seq);
        for (int i = 0; i < UWB_NUM_ANCHORS && off < (int)sizeof(out_pkt->raw_line) - 16; i++) {
            if (out_pkt->valid_mask & (1u << i)) {
                off += snprintf(out_pkt->raw_line + off, sizeof(out_pkt->raw_line) - (size_t)off,
                                ",%02d:%.2f", (out_pkt->kind == UWB_PKT_SEQ5) ? (i + 1) : i, out_pkt->range_m[i]);
            }
        }
    }
    return true;
}

bool uwb_proto_decode_pose(const uint8_t *pay, size_t len, UwbMsgPose *out_pose) {
    if (!pay || !out_pose || len < POSE_PAY_LEN) return false;
    memset(out_pose, 0, sizeof(*out_pose));
    out_pose->seq          = get_u32(pay + 0);
    out_pose->x            = get_f32(pay + 4);
    out_pose->y            = get_f32(pay + 8);
    out_pose->z            = get_f32(pay + 12);
    out_pose->rms_cm       = get_f32(pay + 16);
    out_pose->rx_hz        = get_f32(pay + 20);
    out_pose->used_anchors = pay[24];
    out_pose->mode         = pay[25];
    out_pose->a255_up      = pay[26];
    out_pose->valid        = pay[27];
    out_pose->bad_pkts     = get_u32(pay + 28);
    out_pose->uptime_s     = get_u32(pay + 32);
    for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
        out_pose->res_cm[i] = get_f32(pay + 36 + (size_t)i * 4u);
    }
    return true;
}
