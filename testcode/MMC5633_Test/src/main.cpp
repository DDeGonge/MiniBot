#include <Arduino.h>
#include "mmc5633.h"

#define SDA_PIN RX
#define SCL_PIN TX

static MMC5633NJL mag;

static int64_t period_shift = 5;

void setup() {
  Serial.begin(115200);
  delay(500);

  if (!mag.begin(SDA_PIN, SCL_PIN)) {
    Serial.println("MMC5633NJL init failed");
    while (true) {};
  }

  delay(10);

  if (!mag.runSelfTest()) {
    Serial.println("Magnetometer self-test failed");
    while (true) {};
  } else {
    Serial.println("Magnetometer self-test passed");
  }

  delay(10);

  mag.setNominalPeriodUs(1030);

  if (!mag.enableContinuousMode()) {
    Serial.println("Failed to enable continuous mode");
    while (true) {};
  }
}

uint32_t read_to_fail()
{
  uint32_t reads = 0;
  uint16_t fails = 0;
  uint32_t next_time = micros() + mag.getNominalPeriodUs();
  while ((fails < 3) && (reads < 1000)) {
    if (mag.readMeasurement()) {
      ++reads;
      fails = 0;
    }
    else {
      ++fails;
    }
    next_time += mag.getNominalPeriodUs();
    while (micros() < next_time) {};
  }
  return reads;
}

void loop() {
  for (uint16_t i = 1; i < 50; i++)
  {
    uint32_t total_reads = 0;
    mag.recoverDevice(i);
    for (int run = 0; run < 5; run++) {
      total_reads += read_to_fail();
      mag.recoverDevice(i);
    }

    Serial.printf("Recovery wait: %d us | Avg reads to fail: %.1f\n",
                  i, (float)total_reads / 5.0f);
  }
}
