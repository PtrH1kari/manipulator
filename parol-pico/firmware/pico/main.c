// PAROL6 Pico motion controller.
//   core 0: USB serial <-> text protocol, TMC5160 configuration, watchdog, LED
//   core 1: motion_tick() every 20 us, paced by the 1 MHz system timer, running from RAM
#include <stdio.h>

#include "../core/motion.h"
#include "../core/protocol.h"
#include "hardware/gpio.h"
#include "hardware/watchdog.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pins.h"

void tmc_spi_init(void);

static uint32_t step_gpio_mask, dir_gpio_mask;

// ---------------- HAL used by the tick (must live in RAM) ----------------
void __not_in_flash_func(hal_set_dir)(uint32_t pos_mask) {
    uint32_t set = 0;
    for (int j = 0; j < NJ; j++)
        if (pos_mask & (1u << j)) set |= 1u << PIN_DIR[j];
    gpio_put_masked(dir_gpio_mask, set);
    busy_wait_at_least_cycles(50);  // DIR -> STEP setup time (TMC5160 needs 20 ns)
}

void __not_in_flash_func(hal_step_pulse)(uint32_t mask) {
    uint32_t m = 0;
    for (int j = 0; j < NJ; j++)
        if (mask & (1u << j)) m |= 1u << PIN_STEP[j];
    gpio_set_mask(m);
    busy_wait_at_least_cycles(150);  // ~1.2 us high time
    gpio_clr_mask(m);
}

uint32_t __not_in_flash_func(hal_read_limits)(void) {
    uint32_t all = gpio_get_all(), m = 0;
    for (int j = 0; j < NJ; j++)
        if (!(all & (1u << PIN_LIMIT[j]))) m |= 1u << j;  // active low
    return m;
}

bool __not_in_flash_func(hal_motor_power_ok)(void) { return !gpio_get(PIN_PWR_SENSE); }

void __not_in_flash_func(hal_enable)(bool en) { gpio_put(PIN_ENN, !en); }

void hal_write(const char *s) {
    fputs(s, stdout);
    fflush(stdout);
}

// ---------------- core 1 ----------------
static void __not_in_flash_func(core1_main)(void) {
    uint32_t next = time_us_32();
    for (;;) {
        next += TICK_US;
        while ((int32_t)(time_us_32() - next) < 0) tight_loop_contents();
        motion_tick();
    }
}

// ---------------- init ----------------
static void gpio_setup(void) {
    gpio_init(PIN_ENN);  // first thing: keep drivers disabled
    gpio_put(PIN_ENN, 1);
    gpio_set_dir(PIN_ENN, GPIO_OUT);

    for (int j = 0; j < NJ; j++) {
        gpio_init(PIN_STEP[j]);
        gpio_set_dir(PIN_STEP[j], GPIO_OUT);
        gpio_init(PIN_DIR[j]);
        gpio_set_dir(PIN_DIR[j], GPIO_OUT);
        step_gpio_mask |= 1u << PIN_STEP[j];
        dir_gpio_mask |= 1u << PIN_DIR[j];

        gpio_init(PIN_LIMIT[j]);
        gpio_set_dir(PIN_LIMIT[j], GPIO_IN);
        gpio_pull_up(PIN_LIMIT[j]);
    }
    gpio_init(PIN_PWR_SENSE);
    gpio_set_dir(PIN_PWR_SENSE, GPIO_IN);
    gpio_pull_up(PIN_PWR_SENSE);  // no opto current -> HIGH -> "no power" (fail-safe)

    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);
}

static void led_update(void) {
    uint32_t t = to_ms_since_boot(get_absolute_time());
    switch (motion_state()) {
        case ST_IDLE: gpio_put(PIN_LED, (t / 500) & 1); break;
        case ST_RUN:
        case ST_HOMING: gpio_put(PIN_LED, (t / 100) & 1); break;
        default: gpio_put(PIN_LED, 1); break;
    }
}

int main(void) {
    gpio_setup();
    stdio_init_all();
    tmc_spi_init();
    motion_init();
    multicore_launch_core1(core1_main);

    if (watchdog_caused_reboot()) hal_write("EV REBOOT watchdog\n");
    watchdog_enable(500, true);  // core 0 stuck for 0.5 s -> reboot (drivers off via ENN pull-up)

    char buf[64];
    for (;;) {
        size_t n = 0;
        int c;
        while (n < sizeof buf && (c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) buf[n++] = (char)c;
        if (n) protocol_feed(buf, n);
        protocol_poll_events();
        led_update();
        watchdog_update();
    }
}
