// Raspberry Pi Pico pin map (GP numbers). See README "Wiring".
#pragma once

// STEP / DIR per joint J1..J6 (index 0..5)
static const unsigned PIN_STEP[6] = {2, 4, 6, 8, 10, 12};
static const unsigned PIN_DIR[6]  = {3, 5, 7, 9, 11, 13};

#define PIN_ENN        14   // to all drivers' EN/DRV_ENN (active LOW). 10k pull-UP to 3V3 on the board!
#define PIN_PWR_SENSE  15   // opto output: LOW = 24 V motor power present (E-stop released)

// SPI0, TMC5160 drivers in a daisy chain (one shared CS):
// MOSI -> J1.SDI, J1.SDO -> J2.SDI, ... , J6.SDO -> MISO
#define PIN_MISO 16
#define PIN_CS   17
#define PIN_SCK  18
#define PIN_MOSI 19
#define TMC_SPI_HZ 1000000

// Home / limit inputs, active LOW (switch or opto pulls to GND), internal pull-ups on
static const unsigned PIN_LIMIT[6] = {20, 21, 22, 26, 27, 28};

#define PIN_LED 25          // on-board LED: slow blink IDLE, fast RUN/HOMING, solid FAULT/ESTOP
// GP0/GP1 left free (UART0 for debugging or gripper valve output)
