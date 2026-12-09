// Copy this file to wifi_secrets.h (same folder) and fill it in.
// wifi_secrets.h is git-ignored, so the password stays on your computer.
#pragma once

// Option 1: the ESP32 makes its own network, always at 192.168.4.1.
// The password must be at least 8 characters ("" makes the network open).
#define WIFI_AP_SSID      "ZenGarden"
#define WIFI_AP_PASSWORD  "CHANGE_ME_8_CHARS"

// Option 2: join an existing 2.4 GHz network instead. Delete the two lines above and use:
// #define WIFI_SSID     "YOUR_WIFI_SSID"
// #define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"   // "" for an open network
