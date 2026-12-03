// Real-time motion core.
//
// The Raspberry Pi plans the trajectory and streams it as short SEGMENTS:
//   "in dt microseconds, every joint must arrive at absolute step position target[j]".
// The tick (core 1, every TICK_US) executes segments back-to-back with a Bresenham DDA,
// so every segment ends EXACTLY on its target (no drift between joints).
// Core 0 (USB) and core 1 (tick) communicate only through lock-free single-producer/
// single-consumer rings and a one-slot command mailbox.
#pragma once
#include "hal.h"

#define TICK_US 20u               // 50 kHz tick -> max 50 000 steps/s per joint
#define QLEN 128u                 // segment queue (power of 2). 128 x 10 ms = 1.28 s buffer
#define EVLEN 32u
#define LIMIT_DEBOUNCE 5u         // ticks (100 us)

typedef enum { ST_IDLE = 0, ST_RUN, ST_HOMING, ST_FAULT, ST_ESTOP } mstate_t;

typedef enum {
    EV_IDLE = 1,     // queue drained, arg = id of last executed segment
    EV_LIMIT,        // limit hit during normal motion -> FAULT
    EV_OVERSPEED,    // segment needs >1 step per tick -> FAULT
    EV_ESTOP,        // motor power lost
    EV_POWER,        // motor power back (still need RESET)
    EV_HOMED,
    EV_HOMEFAIL,
} evtype_t;

typedef struct {
    uint32_t id;
    uint32_t ticks;
    int32_t target[NJ];
} segment_t;

typedef struct {
    uint8_t type;
    uint8_t joint;
    uint32_t arg;
} mevent_t;

// core 1
void motion_init(void);
void motion_tick(void);

// core 0 (all non-blocking; return 0 on success, <0 on error)
enum { E_OK = 0, E_FULL = -1, E_STATE = -2, E_BUSY = -3, E_ARG = -4 };
int motion_push(const segment_t *s);
uint32_t motion_queue_free(void);
int motion_request_stop(void);
int motion_request_home(int j, int dir, uint32_t rate_sps, uint32_t backoff, uint32_t max_travel);
int motion_request_setpos(int j, int32_t value);
int motion_request_reset(void);
bool motion_pop_event(mevent_t *e);

mstate_t motion_state(void);
uint32_t motion_homed_mask(void);
uint32_t motion_limits(void);
int32_t motion_pos(int j);
const char *motion_state_name(mstate_t s);
