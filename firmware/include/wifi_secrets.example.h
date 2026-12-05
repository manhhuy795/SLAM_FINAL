#pragma once
// Keep these credentials in the local-only wifi_secrets.h file.
static constexpr char WIFI_SSID[] = "YOUR_2_4_GHZ_WIFI";
static constexpr char WIFI_PASSWORD[] = "YOUR_WIFI_PASSWORD";
// Optional OTA fallback, and SHA-256 (lowercase hex) of a separate random OTA password.
#define OTA_WIFI_FALLBACK_SSID ""
#define OTA_WIFI_FALLBACK_PASSWORD ""
#define OTA_PASSWORD_SHA256 ""
