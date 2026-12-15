// Copy to secrets.h and fill in. secrets.h is git-ignored.
// DevEUI + AppKey come from the ChirpStack device (app "gate", device "gate-opener"); see your password store.
// For LoRaWAN 1.0.x, ChirpStack stores this AppKey in the device's "Application key" (nwk_key) field.
#pragma once

#define LORAWAN_DEV_EUI  0x083AF2FFFE711A2CULL
#define LORAWAN_JOIN_EUI 0x0000000000000000ULL
#define LORAWAN_APP_KEY  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, \
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00

// The Pi's "Gate Opener" access point (your password store) and the OTA password (your password store, and
// /etc/gate-lpr/modem.env on the Pi for gate-modem flash-wifi).
#define WIFI_SSID    "Gate Opener"
#define WIFI_PSK     "change-me"
#define OTA_PASSWORD "change-me"
