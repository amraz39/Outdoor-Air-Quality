#pragma once

// V66 controls the opt-in end-to-end transport capture. Keep this handler in a
// header for the same Arduino auto-prototype/C-linkage reason as V55Handler.h.
// The Blynk server observes the control write before forwarding it here, so its
// RPi5 capture remains authoritative even if the ESP32 downlink is already bad.
BLYNK_WRITE(V66)
{
    const uint32_t now = millis();
    const bool requested = param.asInt() != 0;

    if (requested) {
        blynkTransportDiagnosticEnabled = true;
        blynkTransportDiagnosticEnabledAtMs = now;
        blynkTransportDiagnosticUntilMs = now + BLYNK_TRANSPORT_DIAGNOSTIC_MAX_MS;
        blynkTransportDiagnosticLastProbeMs = 0;
        blynkTransportDiagnosticProbeSequence = 0;
        Serial.printf("[TRANSPORT DIAG] V66 capture enabled for at most %lums; V68 probe interval=%lums\n",
                      (unsigned long)BLYNK_TRANSPORT_DIAGNOSTIC_MAX_MS,
                      (unsigned long)BLYNK_TRANSPORT_DIAGNOSTIC_PROBE_MS);
    } else {
        const uint32_t elapsed = blynkTransportDiagnosticEnabled
            ? (uint32_t)(now - blynkTransportDiagnosticEnabledAtMs) : 0UL;
        blynkTransportDiagnosticEnabled = false;
        blynkTransportDiagnosticUntilMs = 0;
        blynkTransportDiagnosticLastProbeMs = 0;
        Serial.printf("[TRANSPORT DIAG] V66 capture disabled after %lums; probes=%lu\n",
                      (unsigned long)elapsed,
                      (unsigned long)blynkTransportDiagnosticProbeSequence);
    }
}
