// Host unit tests for the motion core + protocol (fake HAL). Build: make -C firmware test
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../core/motion.h"
#include "../core/protocol.h"

// ---------------- fake hardware ----------------
static uint32_t f_dir;
static int32_t phys[NJ];                // "real" motor position
static int32_t lim_at[NJ];              // limit active when phys <= lim_at (homing towards -)
static bool lim_enabled[NJ];
static bool f_power = true, f_enabled;
static uint64_t now_tick;
static uint64_t last_step_tick[NJ];
static uint32_t min_gap[NJ], max_gap[NJ];
static char outbuf[4096];
static uint32_t f_tmc[NJ][128];

void hal_set_dir(uint32_t m) { f_dir = m; }
void hal_step_pulse(uint32_t mask) {
    for (int j = 0; j < NJ; j++)
        if (mask & (1u << j)) {
            phys[j] += (f_dir >> j) & 1 ? 1 : -1;
            if (last_step_tick[j]) {
                uint32_t g = (uint32_t)(now_tick - last_step_tick[j]);
                if (g < min_gap[j]) min_gap[j] = g;
                if (g > max_gap[j]) max_gap[j] = g;
            }
            last_step_tick[j] = now_tick;
        }
}
uint32_t hal_read_limits(void) {
    uint32_t m = 0;
    for (int j = 0; j < NJ; j++)
        if (lim_enabled[j] && phys[j] <= lim_at[j]) m |= 1u << j;
    return m;
}
bool hal_motor_power_ok(void) { return f_power; }
void hal_enable(bool en) { f_enabled = en; }
int hal_tmc_write(int j, uint8_t reg, uint32_t v, uint8_t *s) { f_tmc[j][reg] = v; *s = 0; return 0; }
int hal_tmc_read(int j, uint8_t reg, uint32_t *v) { *v = f_tmc[j][reg]; return 0; }
void hal_write(const char *s) { strncat(outbuf, s, sizeof outbuf - strlen(outbuf) - 1); }

// ---------------- helpers ----------------
static int fails, checks;
#define CHECK(c, ...)                                     \
    do {                                                  \
        checks++;                                         \
        if (!(c)) {                                       \
            fails++;                                      \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while (0)

static void reset_all(void) {
    memset(phys, 0, sizeof phys);
    memset(lim_enabled, 0, sizeof lim_enabled);
    memset(last_step_tick, 0, sizeof last_step_tick);
    for (int j = 0; j < NJ; j++) min_gap[j] = UINT32_MAX, max_gap[j] = 0;
    f_power = true;
    now_tick = 1;
    outbuf[0] = 0;
    motion_init();
}
static void ticks(uint32_t n) {
    while (n--) {
        now_tick++;
        motion_tick();
    }
}
static segment_t seg(uint32_t id, uint32_t t, int a, int b, int c, int d, int e, int f) {
    return (segment_t){id, t, {a, b, c, d, e, f}};
}
static bool got_event(uint8_t type, int joint) {
    mevent_t e;
    bool found = false;
    while (motion_pop_event(&e))
        if (e.type == type && (joint < 0 || e.joint == joint)) found = true;
    return found;
}

// ---------------- tests ----------------
static void t_single_segment(void) {
    puts("single segment exact + evenly spaced");
    reset_all();
    segment_t s = seg(7, 500, 500, 250, 0, -100, 1, -500);
    CHECK(motion_push(&s) == E_OK, "push");
    ticks(500);
    int32_t want[NJ] = {500, 250, 0, -100, 1, -500};
    for (int j = 0; j < NJ; j++) {
        CHECK(motion_pos(j) == want[j], "j%d pos %d want %d", j, motion_pos(j), want[j]);
        CHECK(phys[j] == want[j], "j%d phys %d", j, phys[j]);
    }
    CHECK(min_gap[1] == 2 && max_gap[1] == 2, "j1 spacing %u..%u", min_gap[1], max_gap[1]);
    CHECK(min_gap[3] == 5 && max_gap[3] == 5, "j3 spacing %u..%u", min_gap[3], max_gap[3]);
    ticks(1);
    CHECK(motion_state() == ST_IDLE, "state %s", motion_state_name(motion_state()));
    CHECK(got_event(EV_IDLE, -1), "EV_IDLE");
}

static void t_stream_no_drift(void) {
    puts("1000 random back-to-back segments, no drift");
    reset_all();
    srand(42);
    int32_t tgt[NJ] = {0};
    uint32_t id = 0, pushed = 0;
    while (pushed < 1000) {
        while (motion_queue_free() && pushed < 1000) {
            segment_t s = {++id, 500, {0}};
            for (int j = 0; j < NJ; j++) {
                tgt[j] += (rand() % 1001) - 500;  // |delta| <= ticks
                s.target[j] = tgt[j];
            }
            CHECK(motion_push(&s) == E_OK, "push %u", id);
            pushed++;
        }
        ticks(500);
    }
    ticks(500 * QLEN + 2);
    for (int j = 0; j < NJ; j++) CHECK(phys[j] == tgt[j] && motion_pos(j) == tgt[j], "j%d drift", j);
    CHECK(min_gap[0] >= 1, "never 2 steps in one tick");
}

static void t_overspeed(void) {
    puts("overspeed segment -> FAULT");
    reset_all();
    segment_t s = seg(1, 500, 0, 0, 501, 0, 0, 0);
    motion_push(&s);
    ticks(2);
    CHECK(motion_state() == ST_FAULT, "state %s", motion_state_name(motion_state()));
    CHECK(got_event(EV_OVERSPEED, 2), "EV_OVERSPEED j2");
    CHECK(phys[2] == 0, "no motion");
    CHECK(motion_push(&s) == E_STATE, "push refused in FAULT");
    motion_request_reset();
    ticks(1);
    CHECK(motion_state() == ST_IDLE, "reset -> IDLE");
}

static void t_limit_fault(void) {
    puts("limit hit during motion -> FAULT, queue flushed");
    reset_all();
    lim_enabled[0] = true;
    lim_at[0] = -100;
    for (uint32_t i = 1; i <= 10; i++) {
        segment_t s = seg(i, 500, -(int)i * 50, 0, 0, 0, 0, 0);
        motion_push(&s);
    }
    ticks(5000);
    CHECK(motion_state() == ST_FAULT, "state %s", motion_state_name(motion_state()));
    CHECK(got_event(EV_LIMIT, 0), "EV_LIMIT j0");
    CHECK(phys[0] <= -100 && phys[0] > -110, "stopped near switch: %d", phys[0]);
    CHECK(motion_queue_free() == QLEN, "queue flushed");
}

static void t_homing(void) {
    puts("homing finds switch, backs off, zeroes position");
    reset_all();
    phys[1] = 3000;  // robot starts somewhere unknown
    lim_enabled[1] = true;
    lim_at[1] = 0;
    CHECK(motion_request_home(1, -1, 5000, 200, 20000) == E_OK, "home request");
    ticks(1);
    CHECK(motion_state() == ST_HOMING, "HOMING");
    ticks(50000 * 2);
    CHECK(motion_state() == ST_IDLE, "state %s", motion_state_name(motion_state()));
    CHECK(got_event(EV_HOMED, 1), "EV_HOMED");
    CHECK(motion_homed_mask() == 0x02, "homed mask 0x%x", motion_homed_mask());
    CHECK(motion_pos(1) == 0, "pos zero");
    // switch released at phys 1 (after debounce overshoot), then 200 extra
    CHECK(phys[1] >= 200 && phys[1] <= 210, "physical home %d", phys[1]);
    // repeatability: home again from another place
    int32_t first = phys[1];
    motion_request_setpos(1, 0);
    phys[1] += 1234;
    ticks(1);
    motion_request_home(1, -1, 5000, 200, 20000);
    ticks(100000);
    CHECK(phys[1] == first, "repeatable home %d vs %d", phys[1], first);
}

static void t_homing_fail(void) {
    puts("homing without switch -> HOMEFAIL");
    reset_all();
    motion_request_home(4, 1, 20000, 100, 1000);
    ticks(10000);
    CHECK(motion_state() == ST_FAULT, "state %s", motion_state_name(motion_state()));
    CHECK(got_event(EV_HOMEFAIL, 4), "EV_HOMEFAIL");
    CHECK(phys[4] <= 1002, "stopped after max travel: %d", phys[4]);
}

static void t_estop(void) {
    puts("E-stop: flush, disable, needs RESET and re-home");
    reset_all();
    lim_enabled[0] = true; lim_at[0] = -5;
    motion_request_home(0, -1, 10000, 10, 1000);
    ticks(5000);
    CHECK(motion_homed_mask() & 1, "homed");
    hal_enable(true);
    for (uint32_t i = 1; i <= 5; i++) {
        segment_t s = seg(i, 500, (int)i * 100, 0, 0, 0, 0, 0);
        motion_push(&s);
    }
    ticks(700);
    f_power = false;
    ticks(1);
    CHECK(motion_state() == ST_ESTOP, "ESTOP");
    CHECK(!f_enabled, "drivers disabled");
    CHECK(motion_homed_mask() == 0, "homing invalidated");
    CHECK(got_event(EV_ESTOP, -1), "EV_ESTOP");
    segment_t s = seg(99, 500, 0, 0, 0, 0, 0, 0);
    CHECK(motion_push(&s) == E_STATE, "push refused");
    motion_request_reset();
    ticks(1);
    CHECK(motion_state() == ST_ESTOP, "reset refused without power");
    outbuf[0] = 0;
    protocol_feed("RESET\n", 6);
    CHECK(strstr(outbuf, "ERR RESET power"), "protocol reports power: %s", outbuf);
    f_power = true;
    ticks(1);
    CHECK(got_event(EV_POWER, -1), "EV_POWER");
    motion_request_reset();
    ticks(1);
    CHECK(motion_state() == ST_IDLE && f_enabled, "reset -> IDLE + enabled");
}

static void t_queue_and_mailbox(void) {
    puts("queue full + mailbox busy");
    reset_all();
    segment_t s = seg(1, 50000, 0, 0, 0, 0, 0, 0);
    for (uint32_t i = 0; i < QLEN; i++) CHECK(motion_push(&s) == E_OK, "push %u", i);
    CHECK(motion_push(&s) == E_FULL, "full");
    CHECK(motion_request_stop() == E_OK, "stop");
    CHECK(motion_request_reset() == E_BUSY, "busy");
    ticks(1);
    CHECK(motion_queue_free() == QLEN, "stop flushed");
    CHECK(motion_request_home(0, 1, 0, 0, 0) == E_ARG, "rate 0 rejected");
}

static void t_protocol(void) {
    puts("protocol");
    reset_all();
    const char *in = "PING\nSEG 5 10000 1 2 3 4 5 6\nSEG 6 10001 0 0 0 0 0 0\nSEG 7 x\nTMCW 2 0x6C 0x13010000\n"
                     "TMCR 2 0x6c\nFOO\nHOME 9 1 100 1 1\nSTAT\n";
    protocol_feed(in, strlen(in));
    CHECK(strstr(outbuf, "OK PING parol-pico"), "ping");
    CHECK(strstr(outbuf, "OK SEG 5 127"), "seg ok");
    CHECK(strstr(outbuf, "ERR SEG 6 dt"), "seg dt not multiple of tick");
    CHECK(strstr(outbuf, "ERR SEG args"), "seg args");
    CHECK(strstr(outbuf, "OK TMCR 0x13010000"), "tmc roundtrip");
    CHECK(strstr(outbuf, "ERR FOO unknown"), "unknown");
    CHECK(strstr(outbuf, "ERR HOME arg"), "bad joint");
    CHECK(strstr(outbuf, "OK STAT IDLE homed=0x00"), "stat");
    outbuf[0] = 0;
    ticks(501);  // 500 ticks of motion + 1 tick that notices the queue is empty
    protocol_poll_events();
    CHECK(strstr(outbuf, "EV IDLE 5"), "event line: %s", outbuf);
    char longline[300];
    memset(longline, 'A', sizeof longline);
    longline[299] = '\n';
    outbuf[0] = 0;
    protocol_feed(longline, sizeof longline);
    CHECK(strstr(outbuf, "ERR line too long"), "overflow");
}

int main(void) {
    t_single_segment();
    t_stream_no_drift();
    t_overspeed();
    t_limit_fault();
    t_homing();
    t_homing_fail();
    t_estop();
    t_queue_and_mailbox();
    t_protocol();
    printf("\n%d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
