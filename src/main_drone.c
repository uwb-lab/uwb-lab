#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "uwb_io.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

static speed_t map_baud(int baud) {
    switch (baud) {
        case 921600: return B921600;
        case 460800: return B460800;
        case 230400: return B230400;
        default:     return B115200;
    }
}

static int open_drone_tty(const char *pref, int baud, char *out_path, size_t cap) {
    const char *cands[10];
    char buf[10][64];
    int n = 0;
    if (pref && pref[0]) { snprintf(buf[n], 64, "%.63s", pref); cands[n] = buf[n]; n++; }
    for (int i = 0; i < 4 && n < 10; i++) { snprintf(buf[n], 64, "/dev/ttyACM%d", i); cands[n] = buf[n]; n++; }
    for (int i = 0; i < 4 && n < 10; i++) { snprintf(buf[n], 64, "/dev/ttyUSB%d", i); cands[n] = buf[n]; n++; }

    for (int i = 0; i < n; i++) {
        int fd = open(cands[i], O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) continue;
        if (flock(fd, LOCK_EX | LOCK_NB) != 0) { close(fd); continue; }
        (void)ioctl(fd, TIOCEXCL);
        struct termios tio;
        if (tcgetattr(fd, &tio) == 0) {
            cfmakeraw(&tio);
            speed_t sp = map_baud(baud);
            cfsetispeed(&tio, sp);
            cfsetospeed(&tio, sp);
            tio.c_cflag |= (CLOCAL | CREAD);
            tio.c_cflag &= (tcflag_t)~(HUPCL | CRTSCTS);
            tio.c_cc[VMIN] = 0;
            tio.c_cc[VTIME] = 0;
            tcsetattr(fd, TCSANOW, &tio);
        }
        int mctl = TIOCM_DTR | TIOCM_RTS;
        (void)ioctl(fd, TIOCMBIS, &mctl);
        snprintf(out_path, cap, "%s", cands[i]);
        return fd;
    }
    return -1;
}

int main(int argc, char **argv) {
    const char *cfg_path = "config/room_config.json";
    const char *cli_lab_ip = NULL;
    bool stream_raw = true;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--version") == 0 || strcmp(argv[i], "-v") == 0) {
            printf("uwb_drone %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);
            return 0;
        } else if (strcmp(argv[i], "--cfg") == 0 && i + 1 < argc) {
            cfg_path = argv[++i];
        } else if (strcmp(argv[i], "--lab") == 0 && i + 1 < argc) {
            cli_lab_ip = argv[++i];
        } else if (strcmp(argv[i], "--no-raw") == 0) {
            stream_raw = false;
        }
    }

    printf("[VER] uwb_drone %s (build %s)\n", UWB_SW_VERSION, UWB_BUILD_VERSION);
    fflush(stdout);

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    UwbRoomConfig cfg;
    uwb_cfg_defaults(&cfg);
    (void)uwb_cfg_load_json(cfg_path, &cfg, NULL, 0);
    if (cli_lab_ip && cli_lab_ip[0]) {
        snprintf(cfg.lab_ip, sizeof(cfg.lab_ip), "%s", cli_lab_ip);
    }

    struct sockaddr_in lab_addr;
    if (!uwb_udp_parse_addr(cfg.lab_ip, (uint16_t)cfg.udp_port, &lab_addr)) {
        fprintf(stderr, "Invalid lab_ip: %s\n", cfg.lab_ip);
        return 1;
    }

    int udp_fd = uwb_udp_open_client();
    if (udp_fd < 0) {
        fprintf(stderr, "Failed to open UDP socket\n");
        return 1;
    }

    printf("[DRONE] lab=%s:%d serial_pref=%s raw=%s\n",
           cfg.lab_ip, cfg.udp_port, cfg.serial_a255, stream_raw ? "ON" : "OFF");

    mkdir("csv", 0755);
    uwb_csv_append_flight("csv/drone_flight_latest.csv", NULL, 0.0, true);

    int tty_fd = -1;
    char tty_dev[32] = {0};
    char line_buf[UWB_LOG_LINE_LEN];
    size_t line_len = 0;

    UwbDiagBuf diag;
    memset(&diag, 0, sizeof(diag));
    UwbDronePose pose;
    memset(&pose, 0, sizeof(pose));

    uint64_t start_ns = uwb_now_ns();
    uint64_t last_open_ns = 0;
    uint64_t last_get_cfg_ns = 0;
    uint64_t last_csv_ns = 0;
    uint64_t seq = 0;
    uint32_t bad_pkts = 0;
    uint16_t udp_seq = 1;
    bool cfg_synced = false;
    double rx_hz = 0.0;
    uint64_t prev_pkt_ns = 0;

    while (!g_stop) {
        uint64_t now_ns = uwb_now_ns();

        if (!cfg_synced && (last_get_cfg_ns == 0 || now_ns - last_get_cfg_ns >= 1500000000ULL)) {
            uint8_t out[UWB_PROTO_MAX_FRAME];
            size_t n = uwb_proto_encode_get_cfg(udp_seq++, out, sizeof(out));
            if (n > 0) sendto(udp_fd, out, n, 0, (struct sockaddr *)&lab_addr, sizeof(lab_addr));
            last_get_cfg_ns = now_ns;
        }

        if (tty_fd < 0 && (last_open_ns == 0 || now_ns - last_open_ns >= 500000000ULL)) {
            tty_fd = open_drone_tty(cfg.serial_a255, cfg.baud_rate, tty_dev, sizeof(tty_dev));
            line_len = 0;
            if (tty_fd >= 0) printf("[DRONE] Opened %s\n", tty_dev);
            last_open_ns = now_ns;
        }

        /* Drain incoming UDP (CFG updates from Lab) */
        for (int b = 0; b < 8; b++) {
            uint8_t ubuf[UWB_PROTO_MAX_FRAME];
            struct sockaddr_in src;
            socklen_t sl = sizeof(src);
            ssize_t un = recvfrom(udp_fd, ubuf, sizeof(ubuf), 0, (struct sockaddr *)&src, &sl);
            if (un <= 0) break;
            UwbProtoHdr hdr;
            const uint8_t *pay = NULL;
            if (uwb_proto_parse_hdr(ubuf, (size_t)un, &hdr, &pay) && hdr.type == UWB_MSG_CFG) {
                if (uwb_proto_decode_cfg(pay, hdr.len, &cfg)) {
                    /* Ensure CLI --lab override or local lab_ip is never lost */
                    if (cli_lab_ip && cli_lab_ip[0]) snprintf(cfg.lab_ip, sizeof(cfg.lab_ip), "%s", cli_lab_ip);
                    (void)uwb_cfg_save_json(cfg_path, &cfg, NULL, 0);
                    cfg_synced = true;
                    uint8_t ack[UWB_PROTO_MAX_FRAME];
                    size_t an = uwb_proto_encode_ack(hdr.seq, UWB_MSG_CFG, ack, sizeof(ack));
                    if (an > 0) sendto(udp_fd, ack, an, 0, (struct sockaddr *)&lab_addr, sizeof(lab_addr));
                    printf("[DRONE] Synced CFG from Lab (units=%d, lock_z=%d)\n", cfg.units, cfg.lock_drone_z);
                }
            }
        }

        struct pollfd pfds[2];
        int nfds = 0;
        if (tty_fd >= 0) pfds[nfds++] = (struct pollfd){ .fd = tty_fd, .events = POLLIN };
        pfds[nfds++] = (struct pollfd){ .fd = udp_fd, .events = POLLIN };

        int pr = poll(pfds, (nfds_t)nfds, 80);
        now_ns = uwb_now_ns();
        if (pr > 0 && tty_fd >= 0 && (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL))) {
            close(tty_fd); tty_fd = -1; tty_dev[0] = '\0'; line_len = 0;
        } else if (pr > 0 && tty_fd >= 0 && (pfds[0].revents & POLLIN)) {
            char rx[512];
            ssize_t n = read(tty_fd, rx, sizeof(rx));
            if (n <= 0 && n != -1) {
                close(tty_fd); tty_fd = -1; tty_dev[0] = '\0'; line_len = 0;
            } else if (n > 0) {
                for (ssize_t i = 0; i < n; i++) {
                    char ch = rx[i];
                    if (ch == '\r') continue;
                    if (ch == '\n') {
                        line_buf[line_len] = '\0';
                        if (line_len > 0) {
                            UwbRawPacket pkt;
                            if (uwb_parse_line(line_buf, now_ns, ++seq, &pkt)) {
                                if (pkt.kind == UWB_PKT_TDOA || pkt.kind == UWB_PKT_RTAG || pkt.kind == UWB_PKT_SEQ5) {
                                    if (prev_pkt_ns > 0 && now_ns > prev_pkt_ns) {
                                        double dt = (double)(now_ns - prev_pkt_ns) * 1e-9;
                                        if (dt > 0.002 && dt < 2.0) {
                                            double ihz = 1.0 / dt;
                                            rx_hz = (rx_hz < 0.1) ? ihz : (0.8 * rx_hz + 0.2 * ihz);
                                        }
                                    }
                                    prev_pkt_ns = now_ns;

                                    if (stream_raw) {
                                        uint8_t rbuf[UWB_PROTO_MAX_FRAME];
                                        size_t rn = uwb_proto_encode_raw(udp_seq++, &pkt, rbuf, sizeof(rbuf));
                                        if (rn > 0) sendto(udp_fd, rbuf, rn, 0, (struct sockaddr *)&lab_addr, sizeof(lab_addr));
                                    }

                                    UwbDronePose solved;
                                    if (uwb_solve_live_pose(&cfg, &pkt, &pose, &solved)) {
                                        solved.rx_hz = rx_hz;
                                        uwb_update_diag(&cfg, &diag, &solved);
                                        pose = solved;
                                        uint8_t pbuf[UWB_PROTO_MAX_FRAME];
                                        uint32_t up = (uint32_t)((now_ns - start_ns) / 1000000000ULL);
                                        size_t pn = uwb_proto_encode_pose(udp_seq++, &pose, true, bad_pkts, up, pbuf, sizeof(pbuf));
                                        if (pn > 0) sendto(udp_fd, pbuf, pn, 0, (struct sockaddr *)&lab_addr, sizeof(lab_addr));
                                    }
                                }
                            } else {
                                bad_pkts++;
                            }
                        }
                        line_len = 0;
                    } else if (line_len + 1 < sizeof(line_buf)) {
                        line_buf[line_len++] = ch;
                    }
                }
            }
        }

        uint64_t dump_ns = (uint64_t)(cfg.csv_dump_sec > 0 ? cfg.csv_dump_sec : 1) * 1000000000ULL;
        if (last_csv_ns == 0 || (now_ns - last_csv_ns) >= dump_ns) {
            if (pose.valid) {
                double up_s = (double)(now_ns - start_ns) * 1e-9;
                (void)uwb_csv_append_flight("csv/drone_flight_latest.csv", &pose, up_s, false);
            }
            last_csv_ns = now_ns;
        }
    }

    if (tty_fd >= 0) close(tty_fd);
    close(udp_fd);
    return 0;
}
