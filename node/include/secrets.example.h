// Copy to secrets.h and fill in (git-ignored). ChirpStack app "gate", device "gate-node"; keys in your password store.
#pragma once
#define LORAWAN_DEV_EUI  0x0000000000000000ULL
#define LORAWAN_JOIN_EUI 0x0000000000000000ULL
#define LORAWAN_APP_KEY  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, \
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
#define OTA_PASSWORD "change-me"   // unused since v9
#define AP_PASSWORD  "change-me-too"   // WPA2 for the fallback hotspot "gate-node" (8+ chars)
