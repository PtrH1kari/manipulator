#include "motion.h"

#include <stdatomic.h>
#include <string.h>

#ifdef PICO_BUILD
#define RAMFUNC __attribute__((section(".time_critical.motion")))  // run tick from RAM, not flash
#else
#define RAMFUNC
#endif

// ---------------- shared state ----------------
// segment ring: head written by core 0 only, tail by core 1 only
static segment_t q[QLEN];
static _Atomic uint32_t q_head, q_tail;

// event ring: head written by core 1, tail by core 0
static mevent_t ev[EVLEN];
static _Atomic uint32_t ev_head, ev_tail;

// command mailbox core0 -> core1 (one slot). Fields are written first, then `cmd` (release).
enum { CMD_NONE = 0, CMD_STOP, CMD_HOME, CMD_SETPOS, CMD_RESET };
static struct {
    int j, dir;
    uint32_t rate, backoff, max_travel;
    int32_t value;
} mb;
static _Atomic uint32_t mb_cmd;

static _Atomic uint32_t st;          // mstate_t
static _Atomic uint32_t homed;       // bitmask
static _Atomic uint32_t limits_db;   // debounced limits
static _Atomic int32_t pos[NJ];      // written by core 1 only

// ---------------- tick-private state ----------------
static bool seg_active;
static uint32_t seg_id, last_id, ticks_total, ticks_left;
static uint32_t dabs[NJ], acc[NJ];
static uint32_t dir_mask = 0xFFFFFFFFu;   // force first hal_set_dir
static uint32_t moving_mask;
static uint8_t lim_cnt[NJ];
static bool power_was_ok;

static struct {
    int j, dir;  // dir +1 / -1
    int phase;   // 0 seek, 1 back off until released, 2 extra back-off steps
    uint32_t rate, backoff, max_travel, travelled, extra;
    uint64_t acc;
} hm;

// ---------------- helpers ----------------
static void RAMFUNC emit(uint8_t type, uint8_t joint, uint32_t arg) {
    uint32_t h = atomic_load_explicit(&ev_head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&ev_tail, memory_order_acquire);
    if (h - t >= EVLEN) return;  // full: drop (host still sees state via STAT)
    ev[h % EVLEN] = (mevent_t){type, joint, arg};
    atomic_store_explicit(&ev_head, h + 1, memory_order_release);
}

static void RAMFUNC flush_queue(void) {
    atomic_store_explicit(&q_tail, atomic_load_explicit(&q_head, memory_order_acquire),
                          memory_order_release);
    seg_active = false;
    moving_mask = 0;
}

static void RAMFUNC set_dir(uint32_t m) {
    if (m != dir_mask) {
        dir_mask = m;
        hal_set_dir(m);
    }
}

// homed is only ever written from the tick (core 1), so plain load+store is race-free and
// avoids read-modify-write atomics, which Cortex-M0+ can't do natively.
static void RAMFUNC clr_homed(uint32_t m) { atomic_store(&homed, atomic_load(&homed) & ~m); }

static void RAMFUNC set_state(mstate_t s) { atomic_store_explicit(&st, s, memory_order_release); }

static void RAMFUNC fault(uint8_t type, int j) {
    flush_queue();
    set_state(ST_FAULT);
    clr_homed(1u << j);  // position of that joint no longer trusted
    emit(type, (uint8_t)j, 0);
}

static uint32_t RAMFUNC debounce_limits(void) {
    uint32_t raw = hal_read_limits(), out = 0;
    for (int j = 0; j < NJ; j++) {
        if (raw & (1u << j)) {
            if (lim_cnt[j] < LIMIT_DEBOUNCE) lim_cnt[j]++;
        } else {
            lim_cnt[j] = 0;
        }
        if (lim_cnt[j] >= LIMIT_DEBOUNCE) out |= 1u << j;
    }
    atomic_store_explicit(&limits_db, out, memory_order_relaxed);
    return out;
}

static void RAMFUNC step_joint_mask(uint32_t mask) {
    if (!mask) return;
    hal_step_pulse(mask);
    for (int j = 0; j < NJ; j++)
        if (mask & (1u << j)) {
            int32_t p = atomic_load_explicit(&pos[j], memory_order_relaxed);
            atomic_store_explicit(&pos[j], p + ((dir_mask >> j) & 1u ? 1 : -1), memory_order_relaxed);
        }
}

// ---------------- mailbox ----------------
static void RAMFUNC handle_mailbox(void) {
    uint32_t c = atomic_load_explicit(&mb_cmd, memory_order_acquire);
    if (c == CMD_NONE) return;
    mstate_t s = (mstate_t)atomic_load_explicit(&st, memory_order_relaxed);
    switch (c) {
        case CMD_STOP:
            flush_queue();
            if (s == ST_RUN || s == ST_HOMING) {
                set_state(ST_IDLE);
                emit(EV_IDLE, 0, last_id);
            }
            break;
        case CMD_HOME:
            if (s == ST_IDLE) {
                hm.j = mb.j;
                hm.dir = mb.dir >= 0 ? 1 : -1;
                hm.phase = 0;
                hm.rate = mb.rate;
                hm.backoff = mb.backoff;
                hm.max_travel = mb.max_travel;
                hm.travelled = hm.extra = 0;
                hm.acc = 0;
                clr_homed(1u << hm.j);
                set_state(ST_HOMING);
            }
            break;
        case CMD_SETPOS:
            if (s == ST_IDLE) atomic_store_explicit(&pos[mb.j], mb.value, memory_order_relaxed);
            break;
        case CMD_RESET:
            if ((s == ST_FAULT || s == ST_ESTOP) && hal_motor_power_ok()) {
                flush_queue();
                hal_enable(true);
                set_state(ST_IDLE);
            }
            break;
    }
    atomic_store_explicit(&mb_cmd, CMD_NONE, memory_order_release);
}

// ---------------- homing ----------------
static void RAMFUNC homing_tick(uint32_t lim) {
    bool active = lim & (1u << hm.j);
    uint32_t rate = hm.phase == 0 ? hm.rate : (hm.rate / 4 ? hm.rate / 4 : 1);  // back off slower

    if (hm.phase == 0 && active) hm.phase = 1;
    if (hm.phase == 1 && !active) hm.phase = 2;
    if (hm.phase == 2 && hm.extra >= hm.backoff) {
        atomic_store_explicit(&pos[hm.j], 0, memory_order_relaxed);
        atomic_store(&homed, atomic_load(&homed) | (1u << hm.j));
        set_state(ST_IDLE);
        emit(EV_HOMED, (uint8_t)hm.j, 0);
        return;
    }
    if (hm.travelled > hm.max_travel) {
        set_state(ST_FAULT);
        emit(EV_HOMEFAIL, (uint8_t)hm.j, hm.travelled);
        return;
    }

    hm.acc += (uint64_t)rate * TICK_US;
    if (hm.acc < 1000000u) return;
    hm.acc -= 1000000u;

    int d = hm.phase == 0 ? hm.dir : -hm.dir;
    uint32_t m = dir_mask;
    m = d > 0 ? (m | (1u << hm.j)) : (m & ~(1u << hm.j));
    set_dir(m);
    step_joint_mask(1u << hm.j);
    hm.travelled++;
    if (hm.phase == 2) hm.extra++;
}

// ---------------- segment execution ----------------
static bool RAMFUNC load_segment(void) {
    uint32_t t = atomic_load_explicit(&q_tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&q_head, memory_order_acquire);
    if (t == h) return false;
    const segment_t *s = &q[t % QLEN];

    uint32_t m = 0;
    moving_mask = 0;
    for (int j = 0; j < NJ; j++) {
        int32_t d = s->target[j] - atomic_load_explicit(&pos[j], memory_order_relaxed);
        uint32_t a = d < 0 ? (uint32_t)(-d) : (uint32_t)d;
        if (a > s->ticks) {  // would need more than one step per tick
            atomic_store_explicit(&q_tail, t + 1, memory_order_release);
            fault(EV_OVERSPEED, j);
            return false;
        }
        dabs[j] = a;
        acc[j] = s->ticks / 2;  // centred Bresenham: steps evenly spread, exact total
        if (d >= 0) m |= 1u << j;
        if (a) moving_mask |= 1u << j;
    }
    set_dir(m);  // HAL guarantees DIR->STEP setup time
    ticks_total = ticks_left = s->ticks;
    seg_id = s->id;
    seg_active = true;
    atomic_store_explicit(&q_tail, t + 1, memory_order_release);
    return true;
}

static void RAMFUNC run_tick(uint32_t lim) {
    if (!seg_active && !load_segment()) {
        if (atomic_load_explicit(&st, memory_order_relaxed) == ST_RUN) {
            set_state(ST_IDLE);
            emit(EV_IDLE, 0, last_id);
        }
        return;
    }
    set_state(ST_RUN);

    uint32_t hit = lim & moving_mask;
    if (hit) {
        int j = 0;
        while (!(hit & (1u << j))) j++;
        fault(EV_LIMIT, j);
        return;
    }

    uint32_t mask = 0;
    for (int j = 0; j < NJ; j++) {
        acc[j] += dabs[j];
        if (acc[j] >= ticks_total) {
            acc[j] -= ticks_total;
            mask |= 1u << j;
        }
    }
    step_joint_mask(mask);
    if (--ticks_left == 0) {
        seg_active = false;
        last_id = seg_id;
    }
}

// ---------------- public: core 1 ----------------
void motion_init(void) {
    memset(q, 0, sizeof q);
    atomic_store(&q_head, 0);
    atomic_store(&q_tail, 0);
    atomic_store(&ev_head, 0);
    atomic_store(&ev_tail, 0);
    atomic_store(&mb_cmd, CMD_NONE);
    atomic_store(&homed, 0);
    atomic_store(&limits_db, 0);
    for (int j = 0; j < NJ; j++) atomic_store(&pos[j], 0);
    seg_active = false;
    dir_mask = 0xFFFFFFFFu;
    memset(lim_cnt, 0, sizeof lim_cnt);
    power_was_ok = hal_motor_power_ok();
    set_state(power_was_ok ? ST_IDLE : ST_ESTOP);
    hal_enable(false);  // drivers off until host sends EN 1
}

void RAMFUNC motion_tick(void) {
    bool pwr = hal_motor_power_ok();
    if (!pwr && power_was_ok) {
        flush_queue();
        hal_enable(false);
        atomic_store(&homed, 0);  // arm may have slumped: re-home required
        set_state(ST_ESTOP);
        emit(EV_ESTOP, 0, 0);
    } else if (pwr && !power_was_ok) {
        emit(EV_POWER, 0, 0);
    }
    power_was_ok = pwr;

    uint32_t lim = debounce_limits();
    handle_mailbox();

    switch ((mstate_t)atomic_load_explicit(&st, memory_order_relaxed)) {
        case ST_IDLE:
        case ST_RUN: run_tick(lim); break;
        case ST_HOMING: homing_tick(lim); break;
        default: flush_queue(); break;  // FAULT / ESTOP: discard anything pushed
    }
}

// ---------------- public: core 0 ----------------
int motion_push(const segment_t *s) {
    mstate_t m = motion_state();
    if (m == ST_FAULT || m == ST_ESTOP || m == ST_HOMING) return E_STATE;
    if (s->ticks == 0) return E_ARG;
    uint32_t h = atomic_load_explicit(&q_head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&q_tail, memory_order_acquire);
    if (h - t >= QLEN) return E_FULL;
    q[h % QLEN] = *s;
    atomic_store_explicit(&q_head, h + 1, memory_order_release);
    return E_OK;
}

uint32_t motion_queue_free(void) {
    return QLEN - (atomic_load(&q_head) - atomic_load(&q_tail));
}

static int post(uint32_t cmd) {
    if (atomic_load_explicit(&mb_cmd, memory_order_acquire) != CMD_NONE) return E_BUSY;
    atomic_store_explicit(&mb_cmd, cmd, memory_order_release);
    return E_OK;
}

int motion_request_stop(void) { return post(CMD_STOP); }
int motion_request_reset(void) { return post(CMD_RESET); }

int motion_request_home(int j, int dir, uint32_t rate, uint32_t backoff, uint32_t max_travel) {
    if (j < 0 || j >= NJ || rate == 0 || rate > 1000000u / TICK_US) return E_ARG;
    if (motion_state() != ST_IDLE || motion_queue_free() != QLEN) return E_STATE;
    if (atomic_load(&mb_cmd) != CMD_NONE) return E_BUSY;
    mb.j = j; mb.dir = dir; mb.rate = rate; mb.backoff = backoff; mb.max_travel = max_travel;
    return post(CMD_HOME);
}

int motion_request_setpos(int j, int32_t v) {
    if (j < 0 || j >= NJ) return E_ARG;
    if (motion_state() != ST_IDLE) return E_STATE;
    if (atomic_load(&mb_cmd) != CMD_NONE) return E_BUSY;
    mb.j = j; mb.value = v;
    return post(CMD_SETPOS);
}

bool motion_pop_event(mevent_t *e) {
    uint32_t t = atomic_load_explicit(&ev_tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&ev_head, memory_order_acquire);
    if (t == h) return false;
    *e = ev[t % EVLEN];
    atomic_store_explicit(&ev_tail, t + 1, memory_order_release);
    return true;
}

mstate_t motion_state(void) { return (mstate_t)atomic_load_explicit(&st, memory_order_acquire); }
uint32_t motion_homed_mask(void) { return atomic_load(&homed); }
uint32_t motion_limits(void) { return atomic_load(&limits_db); }
int32_t motion_pos(int j) { return atomic_load_explicit(&pos[j], memory_order_relaxed); }

const char *motion_state_name(mstate_t s) {
    static const char *n[] = {"IDLE", "RUN", "HOMING", "FAULT", "ESTOP"};
    return s <= ST_ESTOP ? n[s] : "?";
}
