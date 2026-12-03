// Hardware abstraction: implemented by firmware/pico/main.c (real board)
// and firmware/sim/sim.c (PC simulator). The motion core only talks to these.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define NJ 6  // number of joints

// --- called from the real-time tick (core 1) ---
void hal_set_dir(uint32_t pos_mask);   // bit j = 1 -> joint j moves in + direction. Must respect DIR setup time.
void hal_step_pulse(uint32_t mask);    // one STEP pulse on every joint in mask
uint32_t hal_read_limits(void);        // bit j = 1 -> limit/home sensor of joint j is active
bool hal_motor_power_ok(void);         // false -> E-stop pressed or 24 V missing
void hal_enable(bool en);              // driver ENABLE (true = drivers powered)

// --- called from core 0 ---
int hal_tmc_write(int j, uint8_t reg, uint32_t val, uint8_t *status);
int hal_tmc_read(int j, uint8_t reg, uint32_t *val);
void hal_write(const char *s);         // send text to the Raspberry Pi
