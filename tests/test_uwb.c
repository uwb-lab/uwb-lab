#define _POSIX_C_SOURCE 200809L
#include "uwb_ui.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static uint64_t rng_state = 0xCAFEBABE12345678ULL;
static double rand_norm(double sigma) {
    double sum = 0.0;
    for (int i = 0; i < 6; i++) {
        rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
        sum += ((double)((rng_state >> 32) & 0xFFFFFFu) / (double)0x1000000u) - 0.5;
    }
    return sum * sqrt(2.0) * sigma;
}

static double d3(double ax, double ay, double az, double bx, double by, double bz) {
    return sqrt((ax - bx) * (ax - bx) + (ay - by) * (ay - by) + (az - bz) * (az - bz));
}

static void test_proto_roundtrip(void) {
    uint8_t buf[UWB_PROTO_MAX_FRAME];
    UwbProtoHdr hdr;
    const uint8_t *pay = NULL;

    size_t n = uwb_proto_encode_get_cfg(42, buf, sizeof(buf));
    assert(n == UWB_PROTO_HDR_LEN);
    assert(uwb_proto_parse_hdr(buf, n, &hdr, &pay));
    assert(hdr.type == UWB_MSG_GET_CFG && hdr.seq == 42 && hdr.len == 0);

    n = uwb_proto_encode_ack(77, UWB_MSG_CFG, buf, sizeof(buf));
    assert(uwb_proto_parse_hdr(buf, n, &hdr, &pay));
    uint8_t ack_t = 0;
    assert(hdr.type == UWB_MSG_ACK && uwb_proto_decode_ack(pay, hdr.len, &ack_t) && ack_t == UWB_MSG_CFG);

    UwbRoomConfig tx_cfg, rx_cfg;
    uwb_cfg_defaults(&tx_cfg);
    tx_cfg.units = UWB_UNIT_METERS;
    snprintf(tx_cfg.save_file, sizeof(tx_cfg.save_file), "rig_custom.csv");
    tx_cfg.anchors[2].x = 1.45;
    snprintf(tx_cfg.lab_ip, sizeof(tx_cfg.lab_ip), "10.0.0.1");

    uwb_cfg_defaults(&rx_cfg);
    snprintf(rx_cfg.lab_ip, sizeof(rx_cfg.lab_ip), "192.168.1.99"); /* Drone's own lab_ip */

    n = uwb_proto_encode_cfg(9, &tx_cfg, buf, sizeof(buf));
    assert(n > UWB_PROTO_HDR_LEN);
    assert(uwb_proto_parse_hdr(buf, n, &hdr, &pay) && hdr.type == UWB_MSG_CFG);
    assert(uwb_proto_decode_cfg(pay, hdr.len, &rx_cfg));
    assert(rx_cfg.units == UWB_UNIT_METERS);
    assert(strcmp(rx_cfg.save_file, "rig_custom.csv") == 0);
    assert(fabs(rx_cfg.anchors[2].x - 1.45) < 1e-4);
    /* Crucial check: Drone preserves its own configured lab_ip */
    assert(strcmp(rx_cfg.lab_ip, "192.168.1.99") == 0);

    UwbRawPacket rp_in, rp_out;
    memset(&rp_in, 0, sizeof(rp_in));
    rp_in.seq = 1234;
    rp_in.kind = UWB_PKT_TDOA;
    rp_in.tdoa_ref_idx = 0;
    rp_in.valid_mask = 0x1E;
    rp_in.tdoa_diff_m[1] = 3.25;
    rp_in.tdoa_diff_m[4] = -1.12;
    n = uwb_proto_encode_raw(11, &rp_in, buf, sizeof(buf));
    assert(uwb_proto_parse_hdr(buf, n, &hdr, &pay) && hdr.type == UWB_MSG_RAW);
    assert(uwb_proto_decode_raw(pay, hdr.len, &rp_out));
    assert(rp_out.seq == 1234 && rp_out.kind == UWB_PKT_TDOA && rp_out.valid_mask == 0x1E);
    assert(fabs(rp_out.tdoa_diff_m[1] - 3.25) < 1e-4 && fabs(rp_out.tdoa_diff_m[4] + 1.12) < 1e-4);

    UwbDronePose pose;
    memset(&pose, 0, sizeof(pose));
    pose.seq = 55; pose.valid = true; pose.x = 2.1; pose.y = 4.4; pose.z = 1.42;
    pose.rms_cm = 4.5; pose.rx_hz = 10.0; pose.used_anchors = 5; pose.mode = UWB_MODE_25D;
    pose.residuals_cm[3] = -6.2;
    n = uwb_proto_encode_pose(12, &pose, true, 3, 99, buf, sizeof(buf));
    UwbMsgPose mp;
    assert(uwb_proto_parse_hdr(buf, n, &hdr, &pay) && hdr.type == UWB_MSG_POSE);
    assert(uwb_proto_decode_pose(pay, hdr.len, &mp));
    assert(mp.seq == 55 && mp.valid == 1 && mp.bad_pkts == 3 && mp.uptime_s == 99);
    assert(fabs(mp.x - 2.1f) < 1e-3 && fabs(mp.res_cm[3] + 6.2f) < 1e-2);

    printf("[PASS] test_proto_roundtrip\n");
}

static void test_parser_and_autogeo(void) {
    UwbRawPacket p;
    assert(uwb_parse_line("RING,12,0-1:8.420,0-2:2.650,1-2:5.890,0-3:8.350,1-3:1.345", 1000, 1, &p));
    assert(p.kind == UWB_PKT_RING && p.round_id == 12);
    assert(uwb_parse_line("TDOA,44,0-1:7.120,0-2:1.540,0-3:8.110,0-4:0.990", 2000, 2, &p));
    assert(p.kind == UWB_PKT_TDOA && p.tdoa_ref_idx == 0 && fabs(p.tdoa_diff_m[1] - 7.120) < 1e-6);
    assert(uwb_parse_line("RTAG,7,00:2.15,01:4.80,02:3.10,03:4.90,04:2.40", 3000, 3, &p));
    assert(p.kind == UWB_PKT_RTAG && fabs(p.range_m[0] - 2.15) < 1e-6);
    assert(uwb_parse_line("SEQ5,9,01:2.15,02:4.80,03:3.10,04:4.90,05:2.40", 4000, 4, &p));
    assert(p.kind == UWB_PKT_SEQ5 && fabs(p.range_m[0] - 2.15) < 1e-6 && fabs(p.range_m[4] - 2.40) < 1e-6);
    assert(!uwb_parse_line("GARBAGE,1,2,3", 5000, 5, &p));

    UwbRoomConfig cfg;
    uwb_cfg_defaults(&cfg);
    double true_x2 = cfg.anchors[2].x, true_y2 = cfg.anchors[2].y;
    cfg.anchors[2].x = 0.5; cfg.anchors[2].y = 0.5; /* Perturb unpinned A2 */

    UwbPairBuf pairs;
    memset(&pairs, 0, sizeof(pairs));
    UwbRoomConfig truth;
    uwb_cfg_defaults(&truth);

    for (int s = 0; s < 10; s++) {
        UwbRawPacket rp;
        memset(&rp, 0, sizeof(rp));
        rp.kind = UWB_PKT_RING;
        rp.seq = (uint64_t)(s + 1);
        rp.rx_ns = (uint64_t)(s + 1) * 100000000ULL;
        for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
            for (int j = i + 1; j < UWB_NUM_ANCHORS; j++) {
                int pidx = uwb_pair_index(i, j);
                double d = d3(truth.anchors[i].x, truth.anchors[i].y, truth.anchors[i].z,
                              truth.anchors[j].x, truth.anchors[j].y, truth.anchors[j].z);
                double bias = 0.01 * (truth.anchors[i].ant_delay_cm + truth.anchors[j].ant_delay_cm);
                rp.pair_dist_m[pidx] = d - bias;
                rp.valid_mask |= (1u << pidx);
            }
        }
        uwb_pair_push(&pairs, &rp);
    }
    UwbAutoGeomResult ag;
    assert(uwb_solve_autogeo(&cfg, &pairs, &ag));
    assert(ag.converged && ag.rms_cm < 3.0);
    assert(hypot(ag.est_xy[2][0] - true_x2, ag.est_xy[2][1] - true_y2) < 0.05);

    printf("[PASS] test_parser_and_autogeo (A2 err=%.1f cm, RMS=%.2f cm)\n",
           hypot(ag.est_xy[2][0] - true_x2, ag.est_xy[2][1] - true_y2) * 100.0, ag.rms_cm);
}

static void test_units_and_csv_durability(void) {
    UwbRoomConfig cfg, loaded;
    uwb_cfg_defaults(&cfg);
    assert(cfg.units == UWB_UNIT_INCHES); /* Default must be 2 = inches */
    assert(strcmp(cfg.lab_ip, "192.168.1.10") == 0);
    assert(strcmp(cfg.drone_ip, "192.168.1.20") == 0);
    assert(cfg.term_buf_lines == 100);

    cfg.units = UWB_UNIT_METERS;
    snprintf(cfg.lab_ip, sizeof(cfg.lab_ip), "192.168.1.50");
    snprintf(cfg.drone_ip, sizeof(cfg.drone_ip), "192.168.1.51");
    snprintf(cfg.save_file, sizeof(cfg.save_file), "my_rig_check.csv");
    cfg.term_buf_lines = 180;

    mkdir("/tmp/uwb_test_dir", 0755);
    assert(uwb_cfg_save_json("/tmp/uwb_test_dir/cfg.json", &cfg, NULL, 0));
    uwb_cfg_defaults(&loaded);
    assert(uwb_cfg_load_json("/tmp/uwb_test_dir/cfg.json", &loaded, NULL, 0));
    assert(loaded.units == UWB_UNIT_METERS);
    assert(strcmp(loaded.lab_ip, "192.168.1.50") == 0);
    assert(strcmp(loaded.drone_ip, "192.168.1.51") == 0);
    assert(strcmp(loaded.save_file, "my_rig_check.csv") == 0);
    assert(loaded.term_buf_lines == 180);

    UwbPairBuf pairs;
    memset(&pairs, 0, sizeof(pairs));
    UwbRawPacket rp;
    memset(&rp, 0, sizeof(rp));
    rp.kind = UWB_PKT_RING;
    for (int p = 0; p < UWB_NUM_PAIRS; p++) { rp.pair_dist_m[p] = 3.5 + 0.2 * p; rp.valid_mask |= (1u << p); }
    for (int k = 0; k < 5; k++) uwb_pair_push(&pairs, &rp);

    char outp[256] = {0};
    assert(uwb_csv_save_checkpoint("/tmp/uwb_test_dir", loaded.save_file, &loaded, &pairs, NULL, NULL, outp, sizeof(outp)));

    /* Auto 1s latest.csv dump must NOT clobber my_rig_check.csv */
    loaded.anchors[0].x = 9.99;
    assert(uwb_csv_write_snapshot("/tmp/uwb_test_dir/latest.csv", &loaded, &pairs, NULL, NULL, NULL));

    UwbPairBuf rpairs; memset(&rpairs, 0, sizeof(rpairs));
    int np = 0;
    assert(uwb_csv_load_checkpoint("/tmp/uwb_test_dir", "my_rig_check.csv", &loaded, &rpairs, &np, NULL, 0));
    assert(np == UWB_NUM_PAIRS);
    assert(fabs(loaded.anchors[0].x - cfg.anchors[0].x) < 1e-3);
    assert(rpairs.kf_init[0] && rpairs.kf_p[0] > 1e-6);

    uint32_t png_px[8 * 4];
    memset(png_px, 0x33, sizeof(png_px));
    assert(uwb_screen_write_png("/tmp/uwb_test_dir/test_screen.png", png_px, 8, 4));
    FILE *pf = fopen("/tmp/uwb_test_dir/test_screen.png", "rb");
    assert(pf != NULL);
    uint8_t sig[8] = {0};
    assert(fread(sig, 1, 8, pf) == 8);
    fclose(pf);
    assert(sig[0] == 0x89 && sig[1] == 'P' && sig[2] == 'N' && sig[3] == 'G');

    printf("[PASS] test_units_and_csv_durability\n");
}

static void test_term_scrollback(void) {
    UwbTerm t;
    uwb_term_init(&t, 1336, 100);
    assert(t.vis_rows == 8 && t.buf_cap == 100);

    /* Simulate changing scrollback size cleanly */
    uwb_term_set_buf_lines(&t, 150);
    assert(t.buf_cap == 150);
    uwb_term_scroll(&t, 50);
    assert(t.scroll_back == 0); /* hist_count is 0 -> clamped cleanly */
    uwb_term_destroy(&t);

    printf("[PASS] test_term_scrollback\n");
}

static void run_kinematic_iekf_test(UwbPacketKind kind) {
    UwbRoomConfig cfg;
    uwb_cfg_defaults(&cfg);
    cfg.lock_drone_z = true;
    cfg.default_drone_z = 1.42;

    UwbDiagBuf diag;
    memset(&diag, 0, sizeof(diag));
    UwbDronePose pose;
    memset(&pose, 0, sizeof(pose));

    double dt = 0.1; /* 10 Hz */
    double x = 2.0, y = 2.0, vy = 0.0, z = 1.42;
    double hover_err_sq = 0.0;
    int hover_n = 0;
    double sprint_max_err = 0.0;
    double sprint_motion_peak = 0.0;
    double spike_err = 0.0;

    for (int f = 0; f < 65; f++) {
        double ay = 0.0;
        if (f >= 25 && f < 37) ay = 3.0;       /* 3 m/s^2 acceleration forward */
        else if (f >= 37 && f < 49) ay = -3.0; /* 3 m/s^2 hard braking */
        else if (f >= 49) { vy = 0.0; }

        if (f >= 25 && f < 49) {
            y += vy * dt + 0.5 * ay * dt * dt;
            vy += ay * dt;
        }

        UwbRawPacket pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.kind = kind;
        pkt.seq = (uint64_t)(f + 1);
        pkt.rx_ns = 10000000000ULL + (uint64_t)f * 100000000ULL;

        if (kind == UWB_PKT_TDOA) {
            pkt.tdoa_ref_idx = 0;
            double d0 = d3(x, y, z, cfg.anchors[0].x, cfg.anchors[0].y, cfg.anchors[0].z);
            for (int i = 1; i < UWB_NUM_ANCHORS; i++) {
                double di = d3(x, y, z, cfg.anchors[i].x, cfg.anchors[i].y, cfg.anchors[i].z);
                double base = d3(cfg.anchors[0].x, cfg.anchors[0].y, cfg.anchors[0].z,
                                 cfg.anchors[i].x, cfg.anchors[i].y, cfg.anchors[i].z);
                double noise = rand_norm(0.035);
                if (f == 15 && i == 2) noise += 1.80; /* Single-anchor 1.8m NLOS spike during hover */
                pkt.tdoa_diff_m[i] = (di - d0) + base - 0.02 * cfg.anchors[i].ant_delay_cm + noise;
                pkt.valid_mask |= (1u << i);
            }
        } else {
            for (int i = 0; i < UWB_NUM_ANCHORS; i++) {
                double di = d3(x, y, z, cfg.anchors[i].x, cfg.anchors[i].y, cfg.anchors[i].z);
                double noise = rand_norm(0.035);
                if (f == 15 && i == 2) noise += 1.80; /* Single-anchor NLOS spike */
                pkt.range_m[i] = di - 0.01 * cfg.anchors[i].ant_delay_cm + noise;
                pkt.valid_mask |= (1u << i);
            }
        }

        UwbDronePose next;
        assert(uwb_solve_live_pose(&cfg, &pkt, &pose, &next));
        uwb_update_diag(&cfg, &diag, &next);
        pose = next;

        double err = hypot(pose.x - x, pose.y - y);
        if (f >= 4 && f < 25 && f != 15) {
            hover_err_sq += err * err;
            hover_n++;
        }
        if (f == 15) spike_err = err;
        if (f >= 25 && f < 49) {
            if (err > sprint_max_err) sprint_max_err = err;
            if (pose.kf_motion > sprint_motion_peak) sprint_motion_peak = pose.kf_motion;
        }
    }

    double hover_rms_cm = sqrt(hover_err_sq / (double)hover_n) * 100.0;
    double final_err_cm = hypot(pose.x - x, pose.y - y) * 100.0;
    assert(hover_rms_cm < 10.0);
    assert(spike_err < 0.20);
    assert(sprint_motion_peak > 0.45);
    assert(sprint_max_err < 0.30);
    assert(final_err_cm < 12.0);

    printf("[PASS] adaptive_iekf(%s): hover_rms=%.1fcm, nlos_spike=%.1fcm, mot_peak=%.2f, sprint_max=%.1fcm, end=%.1fcm\n",
           (kind == UWB_PKT_TDOA) ? "TDOA" : "RTAG",
           hover_rms_cm, spike_err * 100.0, sprint_motion_peak, sprint_max_err * 100.0, final_err_cm);
}

static void test_offline_anchor_and_err_dist(void) {
    UwbRoomConfig cfg;
    uwb_cfg_defaults(&cfg);

    /* Simulate A4 physically powered off (only A0..A3 RING pairs arrive) */
    UwbPairBuf pairs;
    memset(&pairs, 0, sizeof(pairs));
    for (int s = 0; s < 6; s++) {
        UwbRawPacket rp;
        memset(&rp, 0, sizeof(rp));
        rp.kind = UWB_PKT_RING;
        rp.seq = (uint64_t)(s + 1);
        rp.rx_ns = (uint64_t)(s + 1) * 100000000ULL;
        for (int i = 0; i < 4; i++) {
            for (int j = i + 1; j < 4; j++) {
                int p = uwb_pair_index(i, j);
                double d = d3(cfg.anchors[i].x, cfg.anchors[i].y, cfg.anchors[i].z,
                              cfg.anchors[j].x, cfg.anchors[j].y, cfg.anchors[j].z);
                double bias = 0.01 * (cfg.anchors[i].ant_delay_cm + cfg.anchors[j].ant_delay_cm);
                rp.pair_dist_m[p] = d - bias;
                rp.valid_mask |= (1u << p);
            }
        }
        uwb_pair_push(&pairs, &rp);
    }
    uwb_compute_ring_anchor_diag(&cfg, &pairs);
    assert(cfg.anchors[0].ring_samples == 3);
    assert(cfg.anchors[3].ring_samples == 3);
    assert(cfg.anchors[4].ring_samples == 0); /* A4 clearly detected as 0 RING links! */

    /* AutoGeom still solves remaining anchors & explicitly reports NO TX A4 */
    UwbAutoGeomResult ag;
    assert(uwb_solve_autogeo(&cfg, &pairs, &ag));
    assert(strstr(ag.status_msg, "A4") != NULL);

    /* Disabling A4 manually keeps AutoGeom clean with 6/10 pairs */
    cfg.disabled_anchor_mask = (1u << 4);
    assert(uwb_solve_autogeo(&cfg, &pairs, &ag));
    assert(strstr(ag.status_msg, "NO TX") == NULL);

    UwbErrDist ed;
    uwb_compute_err_dist(&cfg, &pairs, NULL, NULL, &ed);
    assert(!ed.from_tdoa && ed.total == 36 && ed.p95_abs_cm < 3.0);

    printf("[PASS] test_offline_anchor_and_err_dist (A4 links=%d, status='%s')\n",
           cfg.anchors[4].ring_samples, ag.status_msg);
}

int main(void) {
    printf("[VER] test_uwb %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);
    test_proto_roundtrip();
    test_parser_and_autogeo();
    test_units_and_csv_durability();
    test_term_scrollback();
    run_kinematic_iekf_test(UWB_PKT_TDOA);
    run_kinematic_iekf_test(UWB_PKT_RTAG);
    test_offline_anchor_and_err_dist();
    printf("ALL UWB LITE TESTS PASSED!\n");
    return 0;
}
