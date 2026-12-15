#pragma once

#include "concurrency/Periodic.h"
#include "configuration.h"
#include <Arduino.h>
#include <functional>

#if HAS_WIFI && !defined(ARCH_PORTDUINO)
#include <WiFi.h>
#endif

#if HAS_ETHERNET && defined(ARCH_ESP32)
#include <ETH.h>
#endif // HAS_ETHERNET

extern bool needReconnect;
extern concurrency::Periodic *wifiReconnect;

/// @return true if wifi is now in use
bool initWifi();

void deinitWifi();

bool isWifiAvailable();

#if defined(ARCH_ESP32) && defined(WIFI_BT_FALLBACK_PROXY) && WIFI_BT_FALLBACK_PROXY
#if !(defined(WIFI_BT_FALLBACK_SECS) && (WIFI_BT_FALLBACK_SECS > 0))
#error "WIFI_BT_FALLBACK_PROXY needs the Wi-Fi -> Bluetooth fallback (WIFI_BT_FALLBACK_SECS > 0)"
#endif
/// Custom build: true on a Bluetooth fallback boot (the phone proxy carries MQTT then).
bool wifiBtFallbackOnBluetooth();
#endif

#if defined(ARCH_ESP32) && defined(WIFI_BT_FIRST) && WIFI_BT_FIRST
/// Custom build: true on a boot where Wi-Fi replaced Bluetooth (the radio's own MQTT link replaces the phone proxy).
bool wifiBtFirstOnWifi();
#endif

uint8_t getWifiDisconnectReason();

#if defined(USE_WS5500) || defined(USE_CH390D)
// Startup Ethernet
bool initEthernet();
#endif