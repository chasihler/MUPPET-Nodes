#pragma once
#include <Arduino.h>
#include "Adafruit_BluefruitLE_UART.h"

// -------------------- Config --------------------
#define BLE_LOG_BUF_SIZE  96

// -------------------- Interface ----------------
void ble_log_init();
void ble_log_emit(const char *sys, const char *lvl, const char *msg);
