#include "ElectromagnetTask.h"
#include "MCP23S17.h"
#include <SPI.h>
#include <esp_timer.h>

// Task handle
TaskHandle_t emagTaskHandle = NULL;

// Control flags
volatile bool emagEnabled = false;
volatile int64_t nextFrameStartUs = 0;
static MCP23S17 ioExpander(5);
static Electromagnet EMAGNETS[EMAG_COUNT];
static unsigned int expanderOutputCache = 0;

Electromagnet::Electromagnet() {}
Electromagnet::Electromagnet(uint8_t en_pin_, bool on_io_expander_,
                             bool flip_direction_, uint8_t dir_pin_)
    : en_pin(en_pin_), dir_pin(dir_pin_), on_io_expander(on_io_expander_),
      flip_direction(flip_direction_) {}

void Electromagnet::init(uint8_t en_pin_, bool on_io_expander_,
                         bool flip_direction_, uint8_t dir_pin_) {
  this->en_pin = en_pin_;
  this->dir_pin = dir_pin_;
  this->on_io_expander = on_io_expander_;
  this->flip_direction = flip_direction_;
  this->enabled = false;
  this->forward = true;
}

void Electromagnet::set(bool enabled, bool forward) {
  setDirection(forward);
  enable(enabled);
}

void Electromagnet::enable(bool enabled_) {
  enabled = enabled_;
  if (on_io_expander) {
    // update cached output bit and write full word once
    if (enabled)
      expanderOutputCache |= (1u << en_pin);
    else  
      expanderOutputCache &= ~(1u << en_pin);
    ioExpander.write16(expanderOutputCache);
  } else {
    digitalWrite(en_pin, enabled ? HIGH : LOW);
  }
}

void Electromagnet::setDirection(bool forward_) {
  forward = forward_;
  // Direction pin is shared and assumed to be a GPIO; flip_direction comes from
  // this electromagnet's config row.
  digitalWrite(dir_pin, (forward ^ flip_direction) ? HIGH : LOW);
}

bool Electromagnet::isEnabled() const { return enabled; }

bool Electromagnet::isForward() const { return forward; }

// Initialize electromagnets
void initElectromagnets() {
  if (EMAG_COUNT * (EMAG_FWD_ON_TIME_MS + EMAG_REV_ON_TIME_MS) >
      EMAG_FRAME_LEN_MS) {
    Serial.println(
        "WARNING: Electromagnet on-time exceeds frame length! Adjust "
        "timing parameters.");
  }

  // Initialize IO expander as all output and shared direction pin
  SPI.begin();
  bool iosuccess = ioExpander.begin(); // uses the default MOSI MISO SCK pins for esp32
  if (!iosuccess) {
    Serial.println("ERROR configuring IO expander.");
    return;
  }
  ioExpander.reverse16ByteOrder(1);
  ioExpander.pinMode16(0x0000);
  ioExpander.write16(0x0000);
  pinMode(EMAG_DIR_PIN, OUTPUT);
  digitalWrite(EMAG_DIR_PIN, LOW);

  // Configure each electromagnet enable pin (either GPIO or expander)
  expanderOutputCache = 0;
  for (int i = 0; i < EMAG_COUNT; i++) {
    const uint8_t en_pin = EMAG_CONFIG[i][0];
    const bool on_expander = EMAG_CONFIG[i][1];
    const bool flip_direction = EMAG_CONFIG[i][2];

    if (!on_expander) {
      pinMode(en_pin, OUTPUT);
      digitalWrite(en_pin, LOW);
    }
    EMAGNETS[i].init(en_pin, on_expander, flip_direction, EMAG_DIR_PIN);
  }

  Serial.println("Electromagnets initialized");
}

bool setElectromagnet(uint8_t emag_i, bool enabled, bool forward) {
  if (emag_i >= EMAG_COUNT) {
    Serial.printf("Invalid electromagnet index: %d\n", emag_i);
    return false;
  }
  EMAGNETS[emag_i].set(enabled, forward);
  return true;
}

// ============================================================
// Single electromagnet hold test (>253 from the Coordinator)
//
// Owns one electromagnet for a fixed duration and suspends the repeating
// frame cycle so it cannot clear the tested pins mid-hold. Blocking: the
// caller is held for duration_ms plus the frame-tail guard.
// ============================================================
bool runElectromagnetTest(uint8_t emag_i, uint32_t duration_ms,
                          bool forward) {
  if (emag_i >= EMAG_COUNT) {
    Serial.printf("EMAGTEST: unknown index %d\n", emag_i);
    return false;
  }

  // Enforce the hardcoded 5 s cap regardless of what was requested
  if (duration_ms < EMAG_TEST_MIN_MS) {
    Serial.printf("EMAGTEST: duration below minimum, using %d ms\n",
                  EMAG_TEST_MIN_MS);
    duration_ms = EMAG_TEST_MIN_MS;
  }
  if (duration_ms > EMAG_TEST_MAX_MS) {
    Serial.printf("EMAGTEST: duration clamped to %d ms\n", EMAG_TEST_MAX_MS);
    duration_ms = EMAG_TEST_MAX_MS;
  }

  // Pause the frame cycle, then let a cycle that is mid-frame finish its
  // tail before this function takes pin ownership.
  const bool cycleWasEnabled = getElectromagnetEnabled();
  setElectromagnetEnabled(false);
  vTaskDelay(pdMS_TO_TICKS(EMAG_FWD_ON_TIME_MS + EMAG_REV_ON_TIME_MS + 10));

  EMAGNETS[emag_i].set(true, forward);
  for (uint32_t remaining = duration_ms; remaining > 0u;) {
    const uint32_t chunk = (remaining > 50u) ? 50u : remaining;
    vTaskDelay(pdMS_TO_TICKS(chunk));
    remaining -= chunk;
  }
  EMAGNETS[emag_i].set(false, forward);

  // Restore the cycle the operator had running
  if (cycleWasEnabled) {
    setElectromagnetEnabled(true);
  }
  return true;
}

// Set all electromagnets: disabled=[0,0], forward=[1,0], reverse=[0,1]
void setAllElectromagnets(bool enabled, bool forward) {
  // Set shared direction first. Per-electromagnet flip flags cannot all be
  // honoured on a single shared pin, so the bulk path writes the unflipped
  // mapping; the frame cycle drives each electromagnet individually through
  // setElectromagnet(), which applies its own flip.
  digitalWrite(EMAG_DIR_PIN, forward ? HIGH : LOW);

  // Build expander word and set GPIOs
  unsigned int expanderWord = 0;
  for (int i = 0; i < EMAG_COUNT; i++) {
    const uint8_t en_pin = EMAG_CONFIG[i][0];
    const bool on_expander = EMAG_CONFIG[i][1];

    if (on_expander) {
      if (enabled)
        expanderWord |= (1u << en_pin);
    } else {
      digitalWrite(en_pin, enabled ? HIGH : LOW);
    }
  }
  ioExpander.write16(expanderWord);
  expanderOutputCache = expanderWord;
}

// Enable/disable electromagnet cycling
void setElectromagnetEnabled(bool enabled) {
  emagEnabled = enabled;
  if (!enabled) {
    setAllElectromagnets(false);
  }
}

// Get current state
bool getElectromagnetEnabled() { return emagEnabled; }

// Returns microseconds until the start of the next emag frame
uint32_t getTimeToNextFrameUs() {
  const int64_t frameLenUs = (int64_t)EMAG_FRAME_LEN_MS * 1000LL;
  int64_t timeToNext = nextFrameStartUs - esp_timer_get_time();
  if (timeToNext <= 0)
    timeToNext += frameLenUs;
  return (uint32_t)timeToNext;
}

// Wait until an absolute esp_timer_get_time() target (µs).
// Uses vTaskDelay to yield when more than 2ms remain, then busy-waits the tail.
// Returns false if vTaskDelay ran long and targetUs was already passed on
// wakeup.
static bool waitUntilUs(int64_t targetUs) {
  int64_t sleepMs = (targetUs - esp_timer_get_time()) / 1000LL - 2;
  if (sleepMs > 0) {
    vTaskDelay(pdMS_TO_TICKS((uint32_t)sleepMs));
    if (esp_timer_get_time() >= targetUs) {
      return false;
    }
  }
  while (esp_timer_get_time() < targetUs) {
  }
  return true;
}

// FreeRTOS electromagnet task
void electromagnetTask(void *parameter) {
  Serial.println("Electromagnet Task started");

  const int64_t frameLenUs = (int64_t)EMAG_FRAME_LEN_MS * 1000LL;
  nextFrameStartUs = esp_timer_get_time();

  while (1) {
    nextFrameStartUs += frameLenUs;
    if (!waitUntilUs(nextFrameStartUs)) {
      Serial.println("Frame skipped: overrun at frame start");
      continue;
    }
    if (!emagEnabled) {
      continue;
    }

    // --- Frame start ---
    const int64_t fwdOnUs = (int64_t)EMAG_FWD_ON_TIME_MS * 1000LL;
    const int64_t revOnUs = (int64_t)EMAG_REV_ON_TIME_MS * 1000LL;
    int64_t interFrameTimeUs = nextFrameStartUs;

    // DEBUG LOOP
    // setAllElectromagnets(true, true);
    // vTaskDelay(pdMS_TO_TICKS((uint32_t)30));

    for (int i = 0; i < EMAG_COUNT && emagEnabled; i++) {
      // Forward ON
      setElectromagnet(i, true, true);
      interFrameTimeUs += fwdOnUs;
      if (!waitUntilUs(interFrameTimeUs)) {
        DEBUG_PRINTLN("WARNING: Timing overrun before reverse ON");
      }

      // Reverse ON
      setElectromagnet(i, true, false);
      interFrameTimeUs += revOnUs;
      if (!waitUntilUs(interFrameTimeUs)) {
        DEBUG_PRINTLN("WARNING: Timing overrun before OFF");
      }

      // OFF
      setElectromagnet(i, false);
    }

    // Ensure all emags are off at the end of the frame
    setAllElectromagnets(false);
  }
}
