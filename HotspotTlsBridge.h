#pragma once

// TLS bridge for the hotspot Blynk client. Its listener binds only to the
// ESP32 loopback interface; no plaintext is sent over Wi-Fi.
#include <WiFiClientSecure.h>
#include <time.h>
#include <esp_heap_caps.h>
#include <mbedtls/x509_crt.h>
#include "certificates/blynk_root_ca.h"
#ifndef HOTSPOT_TLS_DIAGNOSTICS
#define HOTSPOT_TLS_DIAGNOSTICS false
#endif

// A diagnostic-only TCP connect carries no token or application data.
static bool hotspotTcpProbe(IPAddress ip, uint16_t port, int *errorOut) {
  *errorOut = 0;
  int fd = lwip_socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) { *errorOut = errno; return false; }
  const int flags = lwip_fcntl(fd, F_GETFL, 0);
  if (flags < 0 || lwip_fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    *errorOut = errno; lwip_close(fd); return false;
  }
  struct sockaddr_in address = {};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = (uint32_t)ip;
  const int result = lwip_connect(fd, (struct sockaddr *)&address, sizeof(address));
  bool success = result == 0;
  if (!success && (errno == EINPROGRESS || errno == EWOULDBLOCK)) {
    fd_set writeSet, errorSet;
    FD_ZERO(&writeSet); FD_ZERO(&errorSet);
    FD_SET(fd, &writeSet); FD_SET(fd, &errorSet);
    struct timeval timeout = { 2, 0 };
    const int ready = lwip_select(fd + 1, nullptr, &writeSet, &errorSet, &timeout);
    if (ready > 0) {
      int socketError = 0; socklen_t length = sizeof(socketError);
      if (lwip_getsockopt(fd, SOL_SOCKET, SO_ERROR, &socketError, &length) != 0)
        *errorOut = errno;
      else {
        *errorOut = socketError;
        success = socketError == 0 && FD_ISSET(fd, &writeSet);
      }
    } else *errorOut = ready == 0 ? ETIMEDOUT : errno;
  } else if (!success) *errorOut = errno;
  lwip_close(fd);
  return success;
}

static constexpr uint16_t HOTSPOT_BLYNK_LOOP_PORT = 18084;
static constexpr uint16_t HOTSPOT_TELEMETRY_LOOP_PORT = 18085;
static volatile bool wifiCurrentHotspot = false;
static volatile bool hotspotBlynkTlsReady = false;
static volatile uint32_t hotspotRemoteIp = 0;
static TaskHandle_t hotspotBlynkTask = nullptr;
static SemaphoreHandle_t hotspotHandshakeMutex = nullptr;
static char hotspotDiagnosticReport[1600];
static uint32_t hotspotClockStartMs = 0;

static bool hotspotClockReady() {
  return time(nullptr) >= 1704067200;
}

// Capture mbedTLS verification flags before the standard secure client frees
// its failed handshake context. Verification itself remains fully required.
class HotspotSecureClient : public WiFiClientSecure {
public:
  uint32_t verificationFlags = UINT32_MAX;
  void stop() override {
    if (sslclient && sslclient->last_error == MBEDTLS_ERR_X509_CERT_VERIFY_FAILED)
      verificationFlags = mbedtls_ssl_get_verify_result(&sslclient->ssl_ctx);
    WiFiClientSecure::stop();
  }
};

static void hotspotTlsBridge(void *arg) {
  const uint16_t localPort = (uint16_t)(uintptr_t)arg;
  uint32_t nextDnsReportMs = 0;
  for (;;) {
    if (!wifiCurrentHotspot || WiFi.status() != WL_CONNECTED || !hotspotClockReady()) {
      if (localPort == HOTSPOT_BLYNK_LOOP_PORT) hotspotBlynkTlsReady = false;
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    IPAddress resolved;
    if (!WiFi.hostByName(BLYNK_REMOTE_HOST, resolved)) {
      hotspotRemoteIp = 0;
      const uint32_t now = millis();
      if (!nextDnsReportMs || (int32_t)(now - nextDnsReportMs) >= 0) {
        nextDnsReportMs = now + 15000UL;
        if (HOTSPOT_TLS_DIAGNOSTICS) {
          char *report = hotspotDiagnosticReport;
          snprintf(report, 1600,
              "\n========== HOTSPOT TLS DIAGNOSTICS BEGIN ==========\n"
              "Stream: %s (local port %u)\n"
              "DNS: resolution failed for %s\n"
              "Wi-Fi: status=%d RSSI=%d local=%s gateway=%s\n"
              "UTC epoch=%lld embedded_CA_bytes=%u (TLS not attempted)\n"
              "Memory: free=%u largest=%u min_free=%u\n"
              "========== HOTSPOT TLS DIAGNOSTICS END ============\n",
              localPort == HOTSPOT_BLYNK_LOOP_PORT ? "Blynk" : "V61/V62 telemetry",
              (unsigned)localPort, BLYNK_REMOTE_HOST, (int)WiFi.status(), WiFi.RSSI(),
              WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(),
              (long long)time(nullptr), (unsigned)strlen(BLYNK_TRUSTED_ROOT_CA),
              (unsigned)ESP.getFreeHeap(),
              (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
              (unsigned)ESP.getMinFreeHeap());
          Serial.print(report);
        } else Serial.println("[HOTSPOT TLS] server name resolution failed");
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    nextDnsReportMs = 0;
    hotspotRemoteIp = (uint32_t)resolved;
    int listener = lwip_socket(AF_INET, SOCK_STREAM, 0);
    if (listener < 0) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    int enable = 1;
    lwip_setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable));
    struct sockaddr_in localAddress = {};
    localAddress.sin_family = AF_INET;
    localAddress.sin_port = htons(localPort);
    localAddress.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (lwip_bind(listener, (struct sockaddr *)&localAddress, sizeof(localAddress)) != 0 ||
        lwip_listen(listener, 1) != 0) {
      lwip_close(listener);
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    int flags = lwip_fcntl(listener, F_GETFL, 0);
    if (flags < 0 || lwip_fcntl(listener, F_SETFL, flags | O_NONBLOCK) < 0) {
      lwip_close(listener);
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    while (wifiCurrentHotspot && WiFi.status() == WL_CONNECTED) {
      const bool proactiveBlynk = localPort == HOTSPOT_BLYNK_LOOP_PORT;
      if (proactiveBlynk) hotspotBlynkTlsReady = false;
      WiFiClient local;
      if (!proactiveBlynk) {
        const int localFd = lwip_accept(listener, nullptr, nullptr);
        if (localFd < 0) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        local = WiFiClient(localFd);
        local.setTimeout(1000);
      }
      HotspotSecureClient remote;
      remote.setCACert(BLYNK_TRUSTED_ROOT_CA);
      remote.setTimeout(1000);
      remote.setHandshakeTimeout(5);
      bool verified = false;
      bool attempted = false;
      bool mutexAcquired = false;
      int socketErrno = 0;
      uint32_t heapBefore = 0, largestBefore = 0;
      const uint32_t startedMs = millis();
      if (xSemaphoreTake(hotspotHandshakeMutex, pdMS_TO_TICKS(8000)) == pdTRUE) {
        mutexAcquired = true;
        if (wifiCurrentHotspot && WiFi.status() == WL_CONNECTED) {
          attempted = true;
          heapBefore = ESP.getFreeHeap();
          largestBefore = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
          errno = 0;
          verified = remote.connect(BLYNK_REMOTE_HOST, BLYNK_REMOTE_PORT, 5000) == 1;
          socketErrno = errno;
        }
        xSemaphoreGive(hotspotHandshakeMutex);
      }
      if (!verified) {
        const uint32_t handshakeElapsedMs = millis() - startedMs;
        if (!HOTSPOT_TLS_DIAGNOSTICS) {
          Serial.printf("[HOTSPOT TLS] verified connection failed for local port %u\n", (unsigned)localPort);
          local.stop(); remote.stop(); vTaskDelay(pdMS_TO_TICKS(200));
          continue;
        }
        char tlsMessage[160] = {};
        const int tlsError = attempted ? remote.lastError(tlsMessage, sizeof(tlsMessage)) : 0;
        const uint32_t verifyFlags = remote.verificationFlags;
        char verifyInfo[220] = "unavailable";
        if (verifyFlags != UINT32_MAX) {
          if (verifyFlags == 0) snprintf(verifyInfo, sizeof(verifyInfo), "none");
          else {
            mbedtls_x509_crt_verify_info(verifyInfo, sizeof(verifyInfo), "", verifyFlags);
            for (char *p = verifyInfo; *p; ++p) if (*p == '\n' || *p == '\r') *p = ' ';
          }
        }
        int probeError = 0;
        const uint32_t probeStarted = millis();
        const bool tcpOk = hotspotTcpProbe(resolved, BLYNK_REMOTE_PORT, &probeError);
        const uint32_t probeElapsedMs = millis() - probeStarted;
        const time_t utc = time(nullptr);
        struct tm utcParts = {};
        gmtime_r(&utc, &utcParts);
        mbedtls_x509_crt root;
        mbedtls_x509_crt_init(&root);
        const int caResult = mbedtls_x509_crt_parse(&root,
            (const unsigned char *)BLYNK_TRUSTED_ROOT_CA, strlen(BLYNK_TRUSTED_ROOT_CA) + 1);
        char caSubject[160] = "unavailable";
        char caSecondSubject[160] = "none";
        unsigned caCount = 0;
        if (caResult == 0) {
          mbedtls_x509_dn_gets(caSubject, sizeof(caSubject), &root.subject);
          for (const mbedtls_x509_crt *item = &root; item && item->raw.len; item = item->next)
            ++caCount;
          if (root.next && root.next->raw.len)
            mbedtls_x509_dn_gets(caSecondSubject, sizeof(caSecondSubject), &root.next->subject);
        }
        char *report = hotspotDiagnosticReport;
        snprintf(report, 1600,
            "\n========== HOTSPOT TLS DIAGNOSTICS BEGIN ==========\n"
            "Stream: %s (local port %u)\n"
            "Wi-Fi: status=%d RSSI=%d local=%s gateway=%s\n"
            "UTC: %04d-%02d-%02dT%02d:%02d:%02dZ\n"
            "Cached DNS: %s:%u\n"
            "TLS attempt: mutex=%s attempted=%s elapsed=%lums errno=%d\n"
            "TLS error: %d (%s)\n"
            "Verification flags: 0x%08lx (%s)\n"
            "Embedded CA bundle: bytes=%u parse=%d roots=%u\n"
            "First CA: %s\n"
            "Second CA: %s\n"
            "First CA validity: %04d-%02d-%02d to %04d-%02d-%02d UTC\n"
            "TCP probe after failure: %s error=%d elapsed=%lums\n"
            "Memory: before=%u largest_before=%u after=%u largest_after=%u min_free=%u\n"
            "========== HOTSPOT TLS DIAGNOSTICS END ============\n",
            localPort == HOTSPOT_BLYNK_LOOP_PORT ? "Blynk" : "V61/V62 telemetry",
            (unsigned)localPort, (int)WiFi.status(), WiFi.RSSI(),
            WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(),
            utcParts.tm_year + 1900, utcParts.tm_mon + 1, utcParts.tm_mday,
            utcParts.tm_hour, utcParts.tm_min, utcParts.tm_sec,
            resolved.toString().c_str(), (unsigned)BLYNK_REMOTE_PORT,
            mutexAcquired ? "yes" : "no", attempted ? "yes" : "no",
            (unsigned long)handshakeElapsedMs, socketErrno,
            tlsError, attempted ? tlsMessage : "not attempted",
            (unsigned long)verifyFlags, verifyInfo,
            (unsigned)strlen(BLYNK_TRUSTED_ROOT_CA), caResult, caCount,
            caSubject, caSecondSubject, root.valid_from.year, root.valid_from.mon, root.valid_from.day,
            root.valid_to.year, root.valid_to.mon, root.valid_to.day,
            tcpOk ? "OK" : "FAILED", probeError, (unsigned long)probeElapsedMs,
            (unsigned)heapBefore, (unsigned)largestBefore, (unsigned)ESP.getFreeHeap(),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
            (unsigned)ESP.getMinFreeHeap());
        mbedtls_x509_crt_free(&root);
        Serial.print(report);
        local.stop();
        remote.stop();
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }
      if (HOTSPOT_TLS_DIAGNOSTICS) {
        const time_t utc = time(nullptr);
        struct tm utcParts = {};
        gmtime_r(&utc, &utcParts);
        char *report = hotspotDiagnosticReport;
        snprintf(report, 1600,
            "\n========== HOTSPOT TLS DIAGNOSTICS BEGIN ==========\n"
            "Stream: %s (local port %u)\n"
            "Result: VERIFIED - server hostname and trusted CA accepted\n"
            "Server: %s:%u  cached DNS: %s\n"
            "UTC: %04d-%02d-%02dT%02d:%02d:%02dZ  elapsed=%lums\n"
            "Memory: before=%u largest_before=%u after=%u largest_after=%u min_free=%u\n"
            "========== HOTSPOT TLS DIAGNOSTICS END ============\n",
            localPort == HOTSPOT_BLYNK_LOOP_PORT ? "Blynk" : "V61/V62 telemetry",
            (unsigned)localPort, BLYNK_REMOTE_HOST, (unsigned)BLYNK_REMOTE_PORT,
            resolved.toString().c_str(),
            utcParts.tm_year + 1900, utcParts.tm_mon + 1, utcParts.tm_mday,
            utcParts.tm_hour, utcParts.tm_min, utcParts.tm_sec,
            (unsigned long)(millis() - startedMs), (unsigned)heapBefore,
            (unsigned)largestBefore, (unsigned)ESP.getFreeHeap(),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
            (unsigned)ESP.getMinFreeHeap());
        Serial.print(report);
      } else {
        Serial.printf("[HOTSPOT TLS] verified connection established for local port %u\n",
                      (unsigned)localPort);
      }
      if (proactiveBlynk) {
        // The upstream TLS session is ready before the Blynk login timer
        // starts. No plaintext credentials leave this loopback listener.
        hotspotBlynkTlsReady = true;
        const uint32_t readyAt = millis();
        int localFd = -1;
        while (wifiCurrentHotspot && WiFi.status() == WL_CONNECTED &&
               remote.connected() && (uint32_t)(millis() - readyAt) < 15000UL) {
          localFd = lwip_accept(listener, nullptr, nullptr);
          if (localFd >= 0) break;
          vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (localFd < 0) {
          hotspotBlynkTlsReady = false;
          remote.stop();
          continue;
        }
        local = WiFiClient(localFd);
        local.setTimeout(1000);
      }
      uint8_t up[512], down[512];
      size_t upLength = 0, upSent = 0, downLength = 0, downSent = 0;
      while (wifiCurrentHotspot && WiFi.status() == WL_CONNECTED &&
             local.connected() && remote.connected()) {
        if (upSent == upLength && local.available() > 0) {
          int n = local.read(up, sizeof(up));
          upLength = n > 0 ? (size_t)n : 0; upSent = 0;
        }
        if (upSent < upLength) {
          size_t n = remote.write(up + upSent, upLength - upSent);
          if (!n) break;
          upSent += n;
        }
        if (downSent == downLength && remote.available() > 0) {
          int n = remote.read(down, sizeof(down));
          downLength = n > 0 ? (size_t)n : 0; downSent = 0;
        }
        if (downSent < downLength) {
          size_t n = local.write(down + downSent, downLength - downSent);
          if (!n) break;
          downSent += n;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
      }
      if (proactiveBlynk) hotspotBlynkTlsReady = false;
      remote.stop();
      local.stop();
    }
    if (localPort == HOTSPOT_BLYNK_LOOP_PORT) hotspotBlynkTlsReady = false;
    lwip_close(listener);
  }
}

static bool hotspotTlsStart() {
  if (!hotspotHandshakeMutex) hotspotHandshakeMutex = xSemaphoreCreateMutex();
  if (!hotspotHandshakeMutex) return false;
  if (!hotspotBlynkTask && xTaskCreatePinnedToCore(hotspotTlsBridge, "tls-blynk", 8192,
        (void *)(uintptr_t)HOTSPOT_BLYNK_LOOP_PORT, 1, &hotspotBlynkTask, 0) != pdPASS)
    return false;
  return true;
}

static const char *blynkEndpointHost() { return wifiCurrentHotspot ? "127.0.0.1" : BLYNK_SERVER; }
static uint16_t blynkEndpointPort() { return wifiCurrentHotspot ? HOTSPOT_BLYNK_LOOP_PORT : BLYNK_PORT; }
static const char *telemetryEndpointHost() { return wifiCurrentHotspot ? "127.0.0.1" : BLYNK_SERVER; }
static uint16_t telemetryEndpointPort() { return wifiCurrentHotspot ? HOTSPOT_TELEMETRY_LOOP_PORT : BLYNK_PORT; }
