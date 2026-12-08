#include "BLSTR.h"

// ---------- Vcc auto-measurement via internal 1.1V bandgap ----------
// analogRead() uses the 5V rail (AVCC) as its reference. Plugging in the
// charger (or swapping USB ports/cables) changes AVCC, which made the old
// fixed constants (ADC_REF_BUCK / ADC_REF_USB_SAFE) go stale.
//
// Instead we measure AVCC directly by reading the chip's internal 1.1V
// bandgap, then use that real value to convert the battery reading. This
// stays accurate regardless of buck vs USB power.
//
// One-time calibration: BANDGAP_MV defaults to 1100 (nominal). To calibrate,
// set BLSTR_DEBUG_VCC to 1, flash, and compare the printed Vcc against a
// multimeter on the 5V rail, then set:
//   BANDGAP_MV = 1100 * (multimeter_mV / printed_mV)
// and set BLSTR_DEBUG_VCC back to 0.
#define BLSTR_DEBUG_VCC 0

// Fallback for a config.h saved before BANDGAP_MV existed (it had the old
// ADC_REF_BUCK / ADC_REF_USB_SAFE constants instead).
#ifndef BANDGAP_MV
#define BANDGAP_MV 1100L
#endif

long readVccMillivolts() {
  // Select internal 1.1V bandgap channel with AVCC as reference,
  // then back-calculate the actual AVCC voltage.
  ADMUX = (1 << REFS0) | (1 << MUX3) | (1 << MUX2) | (1 << MUX1);
  delay(2);
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));
  long raw = ADCL;
  raw |= (long)ADCH << 8;
  return (BANDGAP_MV * 1023L) / raw;
}

float readBatteryVoltage() {
  long total = 0;

  // High impedance divider benefits from a dummy read + small settling delay.
  analogRead(V_SENS);
  delay(2);

  for (int i = 0; i < 20; i++) {
    total += analogRead(V_SENS);
    delay(2);
  }

  float raw = total / 20.0;
  float vcc = readVccMillivolts() / 1000.0;   // measured 5V rail, auto-tracking

#if BLSTR_DEBUG_VCC
  Serial.print(F("Vcc="));
  Serial.print(vcc, 3);
  Serial.println(F("V"));
#endif

  float pinVoltage = raw * vcc / 1023.0;
  return pinVoltage * BATTERY_DIVIDER_RATIO;
}

int batteryPercent(float voltage) {
  float percent = (voltage - BAT_EMPTY) * 100.0 / (BAT_FULL - BAT_EMPTY);
  percent = constrain(percent, 0, 100);
  return (int)(percent + 0.5);
}

void updateBatteryCache() {
  // A6 is connected to the pre-PMOS battery divider, so it can be measured
  // even in USB SAFE mode while HOLD_PIN is LOW and the main buck is off.
  // readBatteryVoltage() measures AVCC via the internal bandgap, so the
  // reading stays accurate whether powered by buck or USB/charger.
  unsigned long now = millis();
  if (now - lastBatteryMillis < BATTERY_UPDATE_MS) return;
  lastBatteryMillis = now;

  cachedBatteryVoltage = readBatteryVoltage();
  cachedBatteryPercent = batteryPercent(cachedBatteryVoltage);
}

