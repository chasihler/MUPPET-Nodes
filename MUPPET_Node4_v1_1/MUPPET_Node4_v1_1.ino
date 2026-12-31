#include <Arduino.h>
#include <string.h>
#include "rplidar_c1.h"
#include "lidar_scan_5deg.h"
#include <Adafruit_MCP2515.h>
#include "muppet_core.h"
#include "muppet_can.h"
#include "muppet_can_ids.h"
#include "muppet_version.h"

// -----------------------------------------------------------------------------
// Node-4 LiDAR
// -----------------------------------------------------------------------------

// -------------------- Debug switches --------------------
static constexpr bool DBG_SCAN = false;   // dump 5° scan bins
static constexpr bool DBG_NF   = true;   // dump near-field bitmap
static constexpr bool DBG_CAN  = true;   // log CAN TX frames

// -------------------- Status flags (byte 5) --------------------
#define NODE4_FLAG_LIDAR_RUNNING  (1 << 0)
#define NODE4_FLAG_NEAR_VALID     (1 << 1)

static bool lidar_enabled = false;


// -------------------- Globals --------------------
RPLidarC1 lidar;
LidarScanAggregator5deg agg;

static uint32_t lastHbMs = 0;
static uint8_t  hbScanId = 0;

// USB maintenance: one scan reply per SCAN? command.
static bool scanRequested = false;
static uint32_t scanRequestedMs = 0;
static constexpr uint32_t SCAN_REQUEST_TIMEOUT_MS = 2000;
static char usbCommand[16] = {};
static uint8_t usbCommandLen = 0;
static bool usbCommandOverflow = false;

static void serviceUsbCommands()
{
    // Limit input work each loop; never wait for serial input.
    for (uint8_t n=0; n<32 && Serial.available(); ++n) {
        const char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            if (!usbCommandOverflow) {
                usbCommand[usbCommandLen] = '\0';
                if (strcmp(usbCommand, "SCAN?") == 0) {
                    if (!lidar_enabled) Serial.println("[SCAN_ERROR] LiDAR not enabled");
                    else if (!scanRequested) {
                        scanRequested = true;
                        scanRequestedMs = millis();
                    }
                }
            }
            usbCommandLen = 0;
            usbCommandOverflow = false;
        } else if (!usbCommandOverflow) {
            if (usbCommandLen < sizeof(usbCommand)-1) usbCommand[usbCommandLen++] = c;
            else usbCommandOverflow = true;
        }
    }
}

Adafruit_MCP2515 CANbus(PIN_CAN_CS);

// -----------------------------------------------------------------------------
// Debug helper: CAN TX
// -----------------------------------------------------------------------------
static void dbgPrintCanTx(uint16_t id, const uint8_t *data, uint8_t len)
{
    if (!DBG_CAN) return;

    Serial.print("[CAN] TX 0x");
    Serial.print(id, HEX);
    Serial.print(" [");

    for (uint8_t i = 0; i < len; i++) {
        if (i) Serial.print(' ');
        if (data[i] < 16) Serial.print('0');
        Serial.print(data[i], HEX);
    }

    Serial.println("]");
}

static void lidarStart()
{
    lidar.start();
    lidar_enabled = true;
}

static void lidarStop()
{
    lidar.stop();
    lidar_enabled = false;
}


static void onCanFrame(uint16_t id, const uint8_t *data, uint8_t len)
{
    switch (id) {

    // ---------------------------------------------------------
    // HARD SAFETY
    // ---------------------------------------------------------
    case CAN_ESTOP_COMMAND:
        lidarStop();
        break;

    case CAN_ESTOP_CLEAR:
        lidarStop();
        delay(20);
        agg.reset();
        lidarStart();
        break;

    case CAN_ABORT_MISSION:
        lidarStop();
        break;

    case CAN_SYSTEM_RESET:
        lidarStop();
        delay(20);
        agg.reset();
        lidarStart();
        break;

    case CAN_NODE4_LIDAR_CTRL:
        if (len < 1) break;
        if (data[0] == 0x01) lidarStart();
        else if (data[0] == 0x00) lidarStop();
        break;

    default:
        break;
    }
}


// -----------------------------------------------------------------------------
// Setup
// -----------------------------------------------------------------------------
void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}

    Serial.println();
    //Serial.println("=== Node-4 RPLIDAR C1 ===");

    Serial.println(F("[Node4] Booting Node4 v1.1 USB scan request"));

  // CAN
  if (!muppet_can_begin(CANbus)) {
    Serial.println(F("[Node4] CAN init FAILED"));
  } else {
    Serial.println(F("[Node4] CAN init OK"));

        if (!lidar.begin(Serial1)) {
            Serial.println("LIDAR begin failed");
            while (1) delay(100);
        }

        lidarStart();

        Serial.println("LIDAR started @ 460800 baud");
        agg.reset();
    }
}

// -----------------------------------------------------------------------------
// Loop
// -----------------------------------------------------------------------------
void loop()
{
    serviceUsbCommands();
    uint16_t id = 0;
    uint8_t buf[8];
    const uint8_t len = muppet_can_receive(CANbus, id, buf, 8);
    if (len && id == CAN_NODE_QUERY && !CANbus.packetExtended() && !CANbus.packetRtr()) {
        uint8_t reply[8];
        if (MuppetVersion::respond(4, buf, len, reply))
            muppet_can_send(CANbus, CAN_NODE_REPLY, reply, sizeof reply);
    }
    // -------------------- LiDAR ingest --------------------
    lidar.poll(300);

    LidarRawPoint pt;
    while (lidar.getPoint(pt)) {
        agg.feedPoint(pt);
    }

    // -------------------- Debug: 5° scan dump --------------------
    if (DBG_SCAN || scanRequested) {
        LidarScan5deg scan;
        if (agg.getScan(scan)) {
            Serial.print(scanRequested ? "[SCAN_REPLY] " : "[SCAN] ");
            Serial.print(scan.scan_id);
            Serial.print(": ");
            for (int i = 0; i < 72; i++) {
                Serial.print(scan.bins[i].dist);
                Serial.print(' ');
            }
            Serial.println();
            scanRequested = false;
        }
    }
    if (scanRequested && millis() - scanRequestedMs >= SCAN_REQUEST_TIMEOUT_MS) {
        scanRequested = false;
        Serial.println("[SCAN_ERROR] No completed scan available");
    }

    // -------------------- 1 Hz Heartbeat + Near-field --------------------
    uint32_t now = millis();
    if (now - lastHbMs >= 1000) {
        lastHbMs = now;

        uint8_t payload[8] = {0};

        LidarNearField nf{};
        bool haveNear = agg.getNearField(nf);

        if (haveNear) {
            memcpy(&payload[0], nf.bits, 5);
            payload[5] |= NODE4_FLAG_NEAR_VALID;
        }

        //payload[5] |= NODE4_FLAG_LIDAR_RUNNING;
        if (lidar_enabled) {
            payload[5] |= NODE4_FLAG_LIDAR_RUNNING;
        }

        payload[6]  = hbScanId++;
        payload[7]  = 0x00;

        // Debug: near-field bitmap
        if (DBG_NF && haveNear) {
            Serial.print("[NEAR] ");
            for (int i = 0; i < 5; i++) {
                Serial.print("0x");
                if (nf.bits[i] < 16) Serial.print('0');
                Serial.print(nf.bits[i], HEX);
                Serial.print(' ');
            }
            Serial.println();
        }

        // Debug: CAN TX
        dbgPrintCanTx(
            CAN_NODE4_LIDAR_HEARTBEAT,
            payload,
            8
        );

        // Actual CAN send
        muppet_can_send(
            CANbus,
            CAN_NODE4_LIDAR_HEARTBEAT,
            payload,
            8
        );
    }
}
