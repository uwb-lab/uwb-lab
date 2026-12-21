#ifndef UWB_PROTO_H
#define UWB_PROTO_H

#include "uwb_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Fixed Binary UDP Protocol (NO dictionary, 4 simple message types):
 * Header (8 bytes LE):
 *   [0..1] magic = 0x55AA
 *   [2]    ver   = 1
 *   [3]    type  (UwbMsgType)
 *   [4..5] seq   (uint16 LE)
 *   [6..7] len   (uint16 LE payload bytes)
 */

#define UWB_PROTO_MAGIC      0x55AAu
#define UWB_PROTO_VER        1u
#define UWB_PROTO_HDR_LEN    8u
#define UWB_PROTO_MAX_FRAME  512u

typedef enum {
    UWB_MSG_GET_CFG = 1,
    UWB_MSG_CFG     = 2,
    UWB_MSG_ACK     = 3,
    UWB_MSG_RAW     = 4,
    UWB_MSG_POSE    = 5
} UwbMsgType;

typedef struct {
    uint16_t magic;
    uint8_t  ver;
    uint8_t  type;
    uint16_t seq;
    uint16_t len;
} UwbProtoHdr;

typedef struct {
    uint32_t seq;
    uint8_t  kind;       /* UwbPacketKind */
    uint8_t  ref_idx;
    uint16_t valid_mask;
    float    val[UWB_NUM_ANCHORS];
} UwbMsgRaw;

typedef struct {
    uint32_t seq;
    float    x;
    float    y;
    float    z;
    float    rms_cm;
    float    rx_hz;
    uint8_t  used_anchors;
    uint8_t  mode;
    uint8_t  a255_up;
    uint8_t  valid;
    uint32_t bad_pkts;
    uint32_t uptime_s;
    float    res_cm[UWB_NUM_ANCHORS];
} UwbMsgPose;

size_t uwb_proto_encode_get_cfg(uint16_t seq, uint8_t *out, size_t cap);
size_t uwb_proto_encode_ack(uint16_t seq, uint8_t ack_type, uint8_t *out, size_t cap);
size_t uwb_proto_encode_cfg(uint16_t seq, const UwbRoomConfig *cfg, uint8_t *out, size_t cap);
size_t uwb_proto_encode_raw(uint16_t seq, const UwbRawPacket *pkt, uint8_t *out, size_t cap);
size_t uwb_proto_encode_pose(uint16_t seq, const UwbDronePose *pose, bool a255_up, uint32_t bad_pkts, uint32_t uptime_s, uint8_t *out, size_t cap);

bool uwb_proto_parse_hdr(const uint8_t *buf, size_t len, UwbProtoHdr *out_hdr, const uint8_t **out_pay);
bool uwb_proto_decode_ack(const uint8_t *pay, size_t len, uint8_t *out_ack_type);
bool uwb_proto_decode_cfg(const uint8_t *pay, size_t len, UwbRoomConfig *io_cfg);
bool uwb_proto_decode_raw(const uint8_t *pay, size_t len, UwbRawPacket *out_pkt);
bool uwb_proto_decode_pose(const uint8_t *pay, size_t len, UwbMsgPose *out_pose);

#ifdef __cplusplus
}
#endif

#endif /* UWB_PROTO_H */
