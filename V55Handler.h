#pragma once

// V55 Blynk remote hard-reset handler.
// This file is intentionally a .h rather than an .ino so the Arduino sketch
// preprocessor does not generate a conflicting prototype for BlynkWidgetWrite55.
// It is included only after the Blynk headers and diagnosticResetRequest() have
// been defined in the main .ino file.
//
// v3.9.212: V55 is an edge-armed command, not a level-triggered latch. A LOW
// must be observed before HIGH, and HIGH is ignored during the first 30 seconds
// after boot. This prevents a retained/replayed server value from creating a
// reset loop. The PC dashboard deliberately sends 0 -> 1 -> 0.

static bool v55ResetArmed = false;
static const uint32_t V55_RESET_BOOT_LOCKOUT_MS = 30000UL;

BLYNK_WRITE(V55)
{
  const int value = param.asInt();
  if (value == 0) {
    v55ResetArmed = true;
    Serial.println("[V55] remote reset armed by LOW");
    return;
  }

  if (value != 1) return;

  if (millis() < V55_RESET_BOOT_LOCKOUT_MS) {
    v55ResetArmed = false;
    Serial.printf("[V55] HIGH ignored during %lums boot lockout\n",
                  (unsigned long)V55_RESET_BOOT_LOCKOUT_MS);
    return;
  }

  if (!v55ResetArmed) {
    Serial.println("[V55] HIGH ignored: reset is not armed by a preceding LOW");
    return;
  }

  v55ResetArmed = false;
  Serial.println("[V55] REMOTE HARD RESET requested (armed LOW->HIGH edge)");
  Serial.flush();
  delay(10);
  diagnosticResetRequest("V55_REMOTE_RESET");
}
