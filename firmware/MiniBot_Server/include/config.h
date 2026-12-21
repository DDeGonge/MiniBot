#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

#define SERIAL_BAUD_RATE 921600

// System config flags
// #define ENABLE_JOYSTICK_MODE
// #define ENABLE_DEBUG_PRINTS

// Random GPIO
#define STATUS_LED_WHITE_PIN 16
#define STATUS_LED_RED_PIN 4

// Timing parameters (milliseconds)
#define EMAG_FRAME_LEN_MS 300 // Total frame length
#define EMAG_COUNT 20         // Number of electromagnets in pattern
#define EMAG_FWD_ON_TIME_MS 6 // How long forward power is applied
#define EMAG_REV_ON_TIME_MS 6 // How long reverse power is applied

// Configuration math check
static_assert(EMAG_COUNT * (EMAG_FWD_ON_TIME_MS + EMAG_REV_ON_TIME_MS) <=
              EMAG_FRAME_LEN_MS,
          "EMAG slot time * EMAG_COUNT exceeds EMAG_FRAME_LEN_MS");

// Single electromagnet hold test (>253 from the Coordinator)
#define EMAG_TEST_MIN_MS 1     // Shortest allowed hold
#define EMAG_TEST_MAX_MS 5000  // Hard cap on the hold time: 5 s

// PosSync burst configuration
#define POS_SYNC_INITIAL_DELAY_MS 5  // Delay before first sync pulse
#define POS_SYNC_BURST_COUNT 30      // Number of sync pulses in burst
#define POS_SYNC_BURST_INTERVAL_MS 3 // Interval between burst pulses

// Bots only listen for ESP-NOW commands during a short window each period,
// anchored to the PosSync epoch (nextFrameStartUs). ESPNowTask grabs elevated
// priority just before the window opens so its broadcast can't be preempted.
#define ESPNOW_TASK_PRIORITY 3 // Normal task priority (see main.cpp)
#define ESPNOW_TASK_WINDOW_PRIORITY                                            \
  5                             // Elevated priority held during the TX window
#define CMD_WINDOW_PERIOD_MS 40 // Period between bot RX windows
#define CMD_WINDOW_LEN_MS 4     // Duration of each bot RX window
#define CMD_WINDOW_PRIORITY_LEAD_MS                                            \
  1 // How long before the window to raise priority

// Shared GPIO pin for electromagnet direction
const uint8_t EMAG_DIR_PIN = 32;

// Per-electromagnet config rows
// { enable pin, on IO expander, flip direction, xpos_mm, ypos_mm }
// Enable pins are native GPIO numbers; when the enable pin sits on the IO
// expander, Port A is 0-7 and Port B is 8-15. flip direction makes "forward"
// correct for how that electromagnet is mounted (the direction pin is shared).
const float EMAG_CONFIG[EMAG_COUNT][5] = {
    {8,  true,  true,  23.9f,  47.5f},   // 0
    {9,  true,  true,  -20.1f, 123.7f},  // 1
    {10, true,  true,  23.9f,  199.9f},  // 2
    {11, true,  false, -20.1f, 276.1f},  // 3
    {12, true,  false, 23.9f,  352.3f},  // 4
    {13, true,  true,  111.9f, 47.5f},   // 5
    {14, true,  true,  111.9f, 199.9f},  // 6
    {15, true,  true,  111.9f, 352.3f},  // 7
    {13, false, false, 155.9f, 123.7f},  // 8
    {12, false, false, 155.9f, 276.1f},  // 9
    {7,  true,  true,  287.9f, 47.5f},   // 10
    {6,  true,  false, 243.9f, 123.7f},  // 11
    {5,  true,  false,  287.9f, 199.9f}, // 12
    {4,  true,  false,  243.9f, 276.1f}, // 13
    {3,  true,  false,  287.9f, 352.3f}, // 14
    {2,  true,  false,  375.9f, 47.5f},  // 15
    {1,  true,  true,  419.9f, 123.7f},  // 16
    {0,  true,  false,  375.9f, 199.9f}, // 17
    {2,  false, false,  419.9f, 276.1f}, // 18
    {15, false, true,  375.9f, 352.3f}   // 19
};

// ============= Joystick Configuration =============
#ifdef ENABLE_JOYSTICK_MODE

#define JOYSTICK_TARGET_ID 0xFF // Broadcast ID for all robots

#define JOYSTICK_THROTTLE_PIN 1
#define JOYSTICK_STEERING_PIN 3

#define JOYSTICK_THROTTLE_CENTER 2190
#define JOYSTICK_STEERING_CENTER 2220

#define JOYSTICK_THROTTLE_INVERT -1
#define JOYSTICK_STEERING_INVERT 1

#define JOYSTICK_DEADZONE 50
#define JOYSTICK_MIN_TICK 50
#define JOYSTICK_MAX_TICK 4050

#define JOYSTICK_MAX_MOTOR_VELOCITY 127 // Max input value (int8)
#define JOYSTICK_STEERING_SCALE                                                \
  0.8 // sets upper limit for steering velocity as a fraction of max velocity

// Reduces steering authority with higher throttle
#define JOYSTICK_STEERING_INFLUENCE_FACTOR 0.70

#define JOYSTICK_UPDATE_INTERVAL_MS 100
#define JOYSTICK_WATCHDOG_INTERVAL_MS                                          \
  900 // Ensure the watchdog isn't tripped (1s timeout)

#endif // ENABLE_JOYSTICK_MODE

#ifdef ENABLE_DEBUG_PRINTS
#define DEBUG_PRINTLN(x) Serial.println(x)
#define DEBUG_PRINTF(fmt, ...) Serial.printf(fmt, ##__VA_ARGS__)
#else
#define DEBUG_PRINTLN(x)
#define DEBUG_PRINTF(fmt, ...)
#endif

#endif // CONFIG_H
