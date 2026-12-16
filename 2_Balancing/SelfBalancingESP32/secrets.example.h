// secrets.example.h - copy this file to secrets.h and fill in your own values.
// secrets.h is ignored by git, so your passwords stay on your PC.
#pragma once
// Main network
#define WIFI_SSID "your-wifi-name"
#define WIFI_PASS "your-wifi-password"
// Optional backup network, used when the main one is not around (leave out if not needed)
#define WIFI_SSID2 "second-wifi-name"
#define WIFI_PASS2 "second-wifi-password"
// Password for uploading firmware over Wi-Fi (OTA); Tools/OtaUpload.ps1 reads it from secrets.h.
#define OTA_PASS "choose-an-ota-password"
