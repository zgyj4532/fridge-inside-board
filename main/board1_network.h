#pragma once

#include "esp_err.h"

// Initializes NVS, TCP/IP and Wi-Fi without starting the radio.
esp_err_t Board1NetworkPrepare();

// Starts fixed-development Wi-Fi STA mode using dev_secrets.local.h.
esp_err_t Board1NetworkStart();

// Thread-safe status used by reporter/camera tasks.
bool Board1NetworkWifiOnline();
bool Board1NetworkAgentOnline();
