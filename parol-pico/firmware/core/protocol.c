#include "protocol.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "motion.h"

#define MAXARGS 12
#define LINE_MAX 160

static void out(const char *s) { hal_write(s); }

static void reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void reply(const char *fmt, ...) {
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf - 2, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof buf - 3) n = sizeof buf - 3;
    buf[n++] = '\n';
    buf[n] = 0;
    out(buf);
}

static const char *err_name(int e) {
    switch (e) {
        case E_FULL: return "full";
        case E_STATE: return "state";
        case E_BUSY: return "busy";
        case E_ARG: return "arg";
        default: return "?";
    }
}

static bool to_long(const char *s, long *v) {
    char *end;
    *v = strtol(s, &end, 0);  // base 0: accepts 123 and 0x7B
    return *s && !*end;
}

static bool to_ulong(const char *s, unsigned long *v) {
    char *end;
    if (*s == '-') return false;
    *v = strtoul(s, &end, 0);
    return *s && !*end;
}

#define NEED(n)                                   \
    if (argc != (n)) {                            \
        reply("ERR %s args", argv[0]);            \
        return;                                   \
    }

void protocol_handle_line(char *line) {
    char *argv[MAXARGS];
    int argc = 0;
    for (char *tok = strtok(line, " \t\r"); tok && argc < MAXARGS; tok = strtok(NULL, " \t\r"))
        argv[argc++] = tok;
    if (argc == 0) return;
    const char *c = argv[0];

    if (!strcmp(c, "PING")) {
        reply("OK PING parol-pico %s", FW_VERSION);

    } else if (!strcmp(c, "STAT")) {
        mstate_t s = motion_state();
        reply("OK STAT %s homed=0x%02lx lim=0x%02lx pwr=%d qfree=%lu pos=%ld,%ld,%ld,%ld,%ld,%ld",
              motion_state_name(s), (unsigned long)motion_homed_mask(),
              (unsigned long)motion_limits(), hal_motor_power_ok() ? 1 : 0,
              (unsigned long)motion_queue_free(), (long)motion_pos(0), (long)motion_pos(1),
              (long)motion_pos(2), (long)motion_pos(3), (long)motion_pos(4), (long)motion_pos(5));

    } else if (!strcmp(c, "SEG")) {  // SEG <id> <dt_us> p1..p6
        NEED(9);
        unsigned long id, dt;
        long p;
        segment_t s;
        if (!to_ulong(argv[1], &id) || !to_ulong(argv[2], &dt) || dt == 0 || dt % TICK_US ||
            dt > 1000000UL) {
            reply("ERR SEG %s dt", argv[1]);
            return;
        }
        s.id = (uint32_t)id;
        s.ticks = (uint32_t)(dt / TICK_US);
        for (int j = 0; j < NJ; j++) {
            if (!to_long(argv[3 + j], &p)) {
                reply("ERR SEG %lu arg", id);
                return;
            }
            s.target[j] = (int32_t)p;
        }
        int r = motion_push(&s);
        if (r) reply("ERR SEG %lu %s", id, err_name(r));
        else reply("OK SEG %lu %lu", id, (unsigned long)motion_queue_free());

    } else if (!strcmp(c, "EN")) {  // EN 0|1
        NEED(2);
        mstate_t s = motion_state();
        if (argv[1][0] == '1') {
            if (s == ST_ESTOP || s == ST_FAULT) {
                reply("ERR EN state");
                return;
            }
            hal_enable(true);
        } else {
            // Disabling drops holding torque: J2/J3 will fall under gravity. Host asks for it explicitly.
            motion_request_stop();
            hal_enable(false);
        }
        reply("OK EN");

    } else if (!strcmp(c, "STOP")) {
        int r = motion_request_stop();
        if (r) reply("ERR STOP %s", err_name(r));
        else reply("OK STOP");

    } else if (!strcmp(c, "HOME")) {  // HOME <j> <dir +1/-1> <rate steps/s> <backoff> <max_travel>
        NEED(6);
        long j, dir;
        unsigned long rate, back, maxt;
        if (!to_long(argv[1], &j) || !to_long(argv[2], &dir) || !to_ulong(argv[3], &rate) ||
            !to_ulong(argv[4], &back) || !to_ulong(argv[5], &maxt)) {
            reply("ERR HOME arg");
            return;
        }
        int r = motion_request_home((int)j, (int)dir, rate, back, maxt);
        if (r) reply("ERR HOME %s", err_name(r));
        else reply("OK HOME %ld", j);

    } else if (!strcmp(c, "SETPOS")) {  // SETPOS <j> <steps>
        NEED(3);
        long j, v;
        if (!to_long(argv[1], &j) || !to_long(argv[2], &v)) {
            reply("ERR SETPOS arg");
            return;
        }
        int r = motion_request_setpos((int)j, (int32_t)v);
        if (r) reply("ERR SETPOS %s", err_name(r));
        else reply("OK SETPOS");

    } else if (!strcmp(c, "RESET")) {
        if (!hal_motor_power_ok()) {  // E-stop still pressed: say so instead of silently ignoring
            reply("ERR RESET power");
            return;
        }
        int r = motion_request_reset();
        if (r) reply("ERR RESET %s", err_name(r));
        else reply("OK RESET");

    } else if (!strcmp(c, "TMCW")) {  // TMCW <j> <reg> <value>
        NEED(4);
        long j;
        unsigned long reg, val;
        uint8_t status = 0;
        if (!to_long(argv[1], &j) || j < 0 || j >= NJ || !to_ulong(argv[2], &reg) || reg > 0x7F ||
            !to_ulong(argv[3], &val)) {
            reply("ERR TMCW arg");
            return;
        }
        if (hal_tmc_write((int)j, (uint8_t)reg, (uint32_t)val, &status)) reply("ERR TMCW spi");
        else reply("OK TMCW 0x%02x", status);

    } else if (!strcmp(c, "TMCR")) {  // TMCR <j> <reg>
        NEED(3);
        long j;
        unsigned long reg;
        uint32_t val;
        if (!to_long(argv[1], &j) || j < 0 || j >= NJ || !to_ulong(argv[2], &reg) || reg > 0x7F) {
            reply("ERR TMCR arg");
            return;
        }
        if (hal_tmc_read((int)j, (uint8_t)reg, &val)) reply("ERR TMCR spi");
        else reply("OK TMCR 0x%08lx", (unsigned long)val);

    } else {
        reply("ERR %s unknown", c);
    }
}

void protocol_poll_events(void) {
    mevent_t e;
    while (motion_pop_event(&e)) {
        switch (e.type) {
            case EV_IDLE: reply("EV IDLE %lu", (unsigned long)e.arg); break;
            case EV_LIMIT: reply("EV LIMIT %u", e.joint); break;
            case EV_OVERSPEED: reply("EV OVERSPEED %u", e.joint); break;
            case EV_ESTOP: reply("EV ESTOP"); break;
            case EV_POWER: reply("EV POWER"); break;
            case EV_HOMED: reply("EV HOMED %u", e.joint); break;
            case EV_HOMEFAIL: reply("EV HOMEFAIL %u %lu", e.joint, (unsigned long)e.arg); break;
        }
    }
}

void protocol_feed(const char *buf, size_t n) {
    static char line[LINE_MAX];
    static size_t len;
    static bool overflow;
    for (size_t i = 0; i < n; i++) {
        char ch = buf[i];
        if (ch == '\n') {
            line[len] = 0;
            if (overflow) reply("ERR line too long");
            else protocol_handle_line(line);
            len = 0;
            overflow = false;
        } else if (len < LINE_MAX - 1) {
            line[len++] = ch;
        } else {
            overflow = true;
        }
    }
}
