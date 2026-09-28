#include "ble_log.h"


#define BLUEFRUIT_UART_CTS_PIN         11   // Required for software serial!
#define BLUEFRUIT_UART_RTS_PIN         -1   // Optional, set to -1 if unused


// HARDWARE UART SETTINGS
// ----------------------------------------------------------------------------------------------
// The following macros declare the HW serial port you are using. Uncomment
// this line if you are connecting the BLE to Leonardo/Micro or Flora
// ----------------------------------------------------------------------------------------------
#ifdef Serial1    // this makes it not complain on compilation if there's no Serial1
  #define BLUEFRUIT_HWSERIAL_NAME      Serial1
#endif


// SHARED UART SETTINGS
// ----------------------------------------------------------------------------------------------
// The following sets the optional Mode pin, its recommended but not required
// ----------------------------------------------------------------------------------------------
#define BLUEFRUIT_UART_MODE_PIN        12    // Set to -1 if unused


// Bluefruit UART instance (hardware serial)
static Adafruit_BluefruitLE_UART ble(
  Serial1,
  BLUEFRUIT_UART_MODE_PIN,   // GPIO 12
  BLUEFRUIT_UART_CTS_PIN,    // GPIO 11
  BLUEFRUIT_UART_RTS_PIN     // GPIO 10
);

// -------------------- Helpers --------------------
static inline float uptime_s_tenths()
{
  return millis() / 1000.0f;
}

// -------------------- Init -----------------------
void ble_log_init()
{
  ble.begin(false);
  ble.echo(false);
  ble.verbose(false);
  ble.setMode(BLUEFRUIT_MODE_DATA);
}

// -------------------- Emit -----------------------
void ble_log_emit(const char *sys, const char *lvl, const char *msg)
{
  if (!ble.isConnected())
    return;

  char buf[BLE_LOG_BUF_SIZE];

  snprintf(
    buf,
    sizeof(buf),
    "[%4.1f][%s][%s] %s\n",
    uptime_s_tenths(),
    sys,
    lvl,
    msg
  );

  ble.print(buf);
}
