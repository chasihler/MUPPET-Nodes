#pragma once
namespace SpinStartup {
using namespace GonzoSpin;
constexpr uint32_t retryMs = 5000;
enum Device : uint8_t { Mux, Orientation, Buzzer, Front, Side, Count };
constexpr uint32_t startMs[Count] = {500,750,1500,1750,2000};
static uint32_t started, lastAttempt[Count], lastTask;
static uint8_t stage;
static bool muxOK;
static uint32_t imuStarted;
static char history[16][104];
static unsigned saved, cursor;
static bool attached;

static void logEvent(const char* format, ...) {
  char line[sizeof history[0]];
  va_list args;
  va_start(args,format);
  vsnprintf(line,sizeof line,format,args);
  va_end(args);
  if (saved < 16) {
    snprintf(history[saved],sizeof history[0],"[boot +%lums] %.80s",
             (unsigned long)(millis()-started),line);
    ++saved;
  } else if (Serial) Serial.println(line);
}

// Drain one line per loop. Preserve boot events across serial reconnections.
static void replay() {
  if (!Serial) { attached=false; return; }
  if (!attached) { cursor=0; attached=true; }
  if (cursor < saved) Serial.println(history[cursor++]);
}

static void begin() {
  started = lastTask = millis();
  logEvent("Node2 Gonzo FW %u.%u.%u CAN=%s I2C=%lu Hz",
      unsigned(MuppetVersion::code>>12), unsigned(MuppetVersion::code>>8 & 15),
      unsigned(MuppetVersion::code & 255), CANbus.started?"OK":"FAIL",(unsigned long)busHz);
}

// Count observed Wire timeout flags. Several failures may coalesce into one flag.
static uint32_t timeoutFlags;
static void checkTimeout() {
  if (!Wire.getTimeoutFlag()) return;
  Wire.clearTimeoutFlag();
  ++timeoutFlags;
  logEvent("Wire timeout, recovery requested SDA=%d SCL=%d",
           digitalRead(PIN_WIRE0_SDA),digitalRead(PIN_WIRE0_SCL));
}

static void startImu() {
  const bool isolated=muxOK && SpinRange::isolate();
  // The upstream IMU can still operate if the mux is absent.
  imuOnline = imuSample = newTilt = newHeading = false;
  cal_system = cal_accel = cal_gyro = 0;
  imu.releaseSession();
  // Adafruit BusIO already probes once. Do not issue another empty transfer.
  const int sda=digitalRead(PIN_WIRE0_SDA), scl=digitalRead(PIN_WIRE0_SCL);
  const bool opened = imu.begin_I2C(bno085,&Wire);
  if (opened) {
    imu.wasReset();
    imuOnline = enableOrientation();
  }
  imuStarted = millis();
  logEvent("BNO085 0x%02X isolate=%d SDA=%d SCL=%d SH2=%d begin=%d reports=%d",
           bno085, isolated, sda, scl, imu.reachedSH2(), opened, imuOnline);
}

static void attempt(Device device) {
  switch (device) {
    case Mux:
      muxOK=SpinRange::isolate();
      logEvent("PCA9548A 0x%02X channels-off=%d",pca9548a,muxOK);
      break;
    case Orientation: startImu(); break;
    case Buzzer: {
      if (muxOK) SpinRange::isolate();
      buzzerOK=buzzer.begin(qwiicBuzzer,Wire);
      logEvent("Buzzer 0x%02X begin=%d",qwiicBuzzer,buzzerOK);
      break;
    }
    case Front: {
      if (!muxOK) { logEvent("Front deferred: mux unavailable"); break; }
      const uint16_t id=SpinRange::beginFront();
      logEvent("Front port=%u 0x29 ID=%04X begin=%d",frontVL53L4CD,id,tofOK);
      break;
    }
    case Side: {
      if (!muxOK) { logEvent("Side deferred: mux unavailable"); break; }
      const bool before=SpinRange::sideOK;
      const uint16_t id=SpinRange::checkSide();
      if (stage<Count || !before || !SpinRange::sideOK)
        logEvent("Side port=%u 0x29 ID=%04X detected=%d",unmountedVL53L1X,id,SpinRange::sideOK);
      break;
    }
    default: return;
  }
  Wire.setClock(busHz);
  lastTask = lastAttempt[device] = millis();
}

static void tick(uint32_t now) {
  replay();
  checkTimeout();
  // Keep the CAN loop running between stages. Driver calls themselves are synchronous.
  if (now-lastTask >= 100) {
    if (stage<Count) {
      if (now-started >= startMs[stage]) {
        attempt(static_cast<Device>(stage));
        ++stage;
      }
    } else if (!muxOK && now-lastAttempt[Mux]>=retryMs) attempt(Mux);
    else if ((!imuOnline || (!imuSample && now-imuStarted>=1500)) &&
             now-lastAttempt[Orientation]>=retryMs) attempt(Orientation);
    else if (now-lastAttempt[Buzzer]>=retryMs) {
      if (!buzzerOK || !buzzer.isConnected()) attempt(Buzzer);
      else lastAttempt[Buzzer]=now;
    }
    else if ((!tofOK || now-SpinRange::lastResult>=1500) &&
             now-lastAttempt[Front]>=retryMs) attempt(Front);
    else if (now-lastAttempt[Side]>=(SpinRange::sideOK ? 1000u : retryMs)) attempt(Side);
  }
  sensorMap = (imuOnline ? SM_IMU : 0) | (buzzerOK ? SM_BUZZER : 0) |
              (tofOK ? SM_TOF_FRONT : 0) | (SpinRange::sideOK ? SM_TOF_SIDE : 0);
}
}
