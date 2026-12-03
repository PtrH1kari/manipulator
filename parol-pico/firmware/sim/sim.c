// PC simulator of the Pico controller: runs the SAME motion core + protocol in real time
// and exposes it on a pseudo-terminal, so the Raspberry Pi software can be tested
// without hardware:   ./build/parol_sim [--port-file F] [--home-dirs -1,1,-1,-1,1,1]
//
// Simulated hardware: every joint starts at a random place; its home switch is active when
// the "physical" position is past 0 in the homing direction. Extra command for tests:
//   SIM ESTOP 1|0      press / release the E-stop (cuts motor power)
//   SIM PHYS           print physical positions
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "../core/motion.h"
#include "../core/protocol.h"

static int master_fd;
static uint32_t dir_mask;
static int32_t phys[NJ];
static int home_dir[NJ] = {-1, -1, -1, -1, -1, -1};
static bool power = true, enabled;
static uint32_t tmc[NJ][128];
static uint64_t steps_while_disabled;

void hal_set_dir(uint32_t m) { dir_mask = m; }
void hal_step_pulse(uint32_t mask) {
    if (!enabled || !power) {  // driver ignores steps when disabled: count it, it's a host bug
        steps_while_disabled++;
        return;
    }
    for (int j = 0; j < NJ; j++)
        if (mask & (1u << j)) phys[j] += (dir_mask >> j) & 1 ? 1 : -1;
}
uint32_t hal_read_limits(void) {
    uint32_t m = 0;
    for (int j = 0; j < NJ; j++)
        if ((home_dir[j] < 0 && phys[j] <= 0) || (home_dir[j] > 0 && phys[j] >= 0)) m |= 1u << j;
    return m;
}
bool hal_motor_power_ok(void) { return power; }
void hal_enable(bool en) { enabled = en; }
int hal_tmc_write(int j, uint8_t reg, uint32_t v, uint8_t *status) {
    tmc[j][reg] = v;
    *status = enabled ? 0x08 : 0x00;  // 0x08 = standstill flag on a real TMC5160 SPI status byte
    return 0;
}
int hal_tmc_read(int j, uint8_t reg, uint32_t *v) {
    *v = reg == 0x04 ? 0x30000000u : tmc[j][reg];  // IOIN: VERSION field = 0x30 like a real TMC5160
    return 0;
}
void hal_write(const char *s) {
    size_t n = strlen(s);
    while (n) {
        ssize_t w = write(master_fd, s, n);
        if (w < 0) {
            if (errno == EINTR || errno == EAGAIN) continue;
            return;
        }
        s += w;
        n -= (size_t)w;
    }
}

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

// intercept SIM commands, pass everything else to the real protocol
static void feed(const char *buf, size_t n) {
    static char line[200];
    static size_t len;
    for (size_t i = 0; i < n; i++) {
        if (buf[i] != '\n') {
            if (len < sizeof line - 1) line[len++] = buf[i];
            continue;
        }
        line[len] = 0;
        if (!strncmp(line, "SIM ESTOP ", 10)) {
            power = line[10] != '1';
            hal_write("OK SIM\n");
        } else if (!strcmp(line, "SIM PHYS")) {
            char o[160];
            snprintf(o, sizeof o, "OK PHYS %d,%d,%d,%d,%d,%d lost=%llu\n", phys[0], phys[1], phys[2],
                     phys[3], phys[4], phys[5], (unsigned long long)steps_while_disabled);
            hal_write(o);
        } else {
            line[len] = '\n';
            protocol_feed(line, len + 1);
        }
        len = 0;
    }
}

int main(int argc, char **argv) {
    const char *port_file = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--port-file") && i + 1 < argc) port_file = argv[++i];
        else if (!strcmp(argv[i], "--home-dirs") && i + 1 < argc) {
            char *p = argv[++i];
            for (int j = 0; j < NJ && p; j++) {
                home_dir[j] = atoi(p) < 0 ? -1 : 1;
                p = strchr(p, ',');
                if (p) p++;
            }
        }
    }
    srand((unsigned)time(NULL));
    for (int j = 0; j < NJ; j++) phys[j] = -home_dir[j] * (2000 + rand() % 6000);

    int slave_fd;
    char name[128];
    struct termios tio;
    cfmakeraw(&tio);
    if (openpty(&master_fd, &slave_fd, name, &tio, NULL) < 0) {
        perror("openpty");
        return 1;
    }
    printf("%s\n", name);
    fflush(stdout);
    if (port_file) {
        FILE *f = fopen(port_file, "w");
        if (f) {
            fprintf(f, "%s\n", name);
            fclose(f);
        }
    }

    motion_init();
    uint64_t start = now_us(), done = 0;
    char buf[512];
    for (;;) {
        struct pollfd pfd = {master_fd, POLLIN, 0};
        if (poll(&pfd, 1, 1) > 0 && (pfd.revents & POLLIN)) {
            ssize_t n = read(master_fd, buf, sizeof buf);
            if (n > 0) feed(buf, (size_t)n);
        }
        uint64_t due = (now_us() - start) / TICK_US;
        uint32_t budget = 20000;  // don't spiral if the PC stalls
        while (done < due && budget--) {
            motion_tick();
            done++;
        }
        if (done < due) done = due;
        protocol_poll_events();
    }
}
