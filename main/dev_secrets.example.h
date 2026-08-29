#pragma once

// Copy this file to dev_secrets.local.h for fixed-network development.
// Leave the SSID empty when a build must not attempt a Wi-Fi connection.
#define BOARD1_DEV_WIFI_SSID ""
#define BOARD1_DEV_WIFI_PASSWORD ""

// An ESP32 cannot reach a service on the computer through 127.0.0.1. Use the
// computer's LAN address here so the board can reach the local FastAPI server.
#define BOARD1_DEV_AGENT_HOST "192.168.1.20"
#define BOARD1_DEV_AGENT_PORT 8000

// Leave empty while the development backend has authentication disabled.
#define BOARD1_DEV_NODE_TOKEN ""
