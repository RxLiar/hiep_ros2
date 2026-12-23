#include <Arduino.h>
#include <avr/wdt.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// AGV PLC FIRMWARE v0.6.0 - IOTPLC-A02 / ATmega2560
// Based on:
//   - 2026OCT19_AGV_PCB_Main_Specification.xlsx
//   - PINOUT PCB_IOTPLC-A02.xlsx
//   - mega2560_plc_IO_ver3.ino
//
// PROTOCOL v0.6.0 UPGRADES
// 1) CRC-8/SMBUS (poly 0x07, init 0x00) formatted as "*XX" on EVERY frame in
//    both directions (Robot <-> PLC). Corrupted frames are rejected with
//    NACK,0,CRC,BAD_CRC*XX and counted in LSTAT.
// 2) Master/Slave link, 115200 bps. From 0.6.1 the default port is RS232 on Serial1
//    (RXD=D19, TXD=D18); set AGV_LINK_PORT 2 for RS485 on Serial2 (RXD=D17, TXD=D16):
//    PLC transmits ONLY in response to Robot requests (DISCOVER, POLL, HB,
//    CV, LED, AUX, FORK, STOPALL). USB Serial (D0/D1) remains debug mirror.
// 3) Asymmetric hardware input debounce:
//    - Safety inputs (EMG, STOP, bumpers, fork limits) engage fast (5-10 ms)
//      and release slower (50 ms) to filter EMI without delaying safety stops.
//    - Conveyor sensors & START button use 25-30 ms symmetric debounce.
// 4) AVR Hardware Watchdog Timer (WDT, 1 s) resets the MCU cleanly if locked
//    up by EMI/brown-out; boot-safe MCUSR/wdt_disable() at top of setup().
// 5) Millis()-wraparound-safe fork deadtime state machine (no overflow after
//    49.7 days of continuous uptime).
// 6) STOPALL stops ALL 4 conveyors, fork outputs, AND auxiliary outputs, and
//    is always accepted regardless of link/sequence state.
//
// IMPORTANT HARDWARE NOTES
// - NPN/relay outputs are discrete outputs (NOT PWM). Four 5V logic PWM pins
//   are D10, D11, D44, D45 (conveyors) and D46 (fork). Never apply 24V to them.
// - Firmware interlocks are NOT a safety-rated E-stop. Hardwired safety relay
//   power cutoff remains mandatory.
// ============================================================================

// ---------------------------------------------------------------------------
// Communication configuration
// ---------------------------------------------------------------------------
// Chọn cổng nối với PC robot (bo IOTPLC-A02 có cả hai):
//   1 = RS232 trên Serial1 (RXD = D19, TXD = D18)  <- mặc định từ 0.6.1, đúng với cáp RS232 hiện dùng
//   2 = RS485 trên Serial2 (RXD = D17, TXD = D16)  <- cách nối của 0.6.0
// RS485 bán song công cần điều khiển chân DE/RE; firmware này KHÔNG điều khiển DE, nên RS485 chỉ chạy
// được nếu mạch RS485 trên bo tự chuyển chiều.
#ifndef AGV_LINK_PORT
#define AGV_LINK_PORT 1
#endif
#if AGV_LINK_PORT == 1
#define AGV_SERIAL Serial1                 // RS232: RXD D19, TXD D18
#define AGV_LINK_NAME "RS232=Serial1(D18/D19)"
#elif AGV_LINK_PORT == 2
#define AGV_SERIAL Serial2                 // RS485: RXD D17, TXD D16
#define AGV_LINK_NAME "RS485=Serial2(D16/D17)"
#else
#error "AGV_LINK_PORT phai la 1 (RS232) hoac 2 (RS485)"
#endif
constexpr uint32_t AGV_BAUD = 115200;
constexpr uint32_t USB_DEBUG_BAUD = 115200;

// Mirror PLC telemetry to the USB Serial Monitor without changing the
// robot link. 0.6.2: OFF by default (it blocked the main loop up to ~12 ms per
// cycle). Set to 1 only while debugging on the bench.
#ifndef USB_MONITOR_MIRROR
#define USB_MONITOR_MIRROR 0
#endif

constexpr char FW_VERSION[] = "0.7.0";

// ---------------------------------------------------------------------------
// Board input pin map (X terminals - IOTPLC-A02)
// X0..X15 are opto-isolated NPN inputs: COM = 24V, active MCU level = 0V.
// X0=A15, X1=A14, X2=A13, X3=A12, X4=A11, X5=A10, X6=A9, X7=A8,
// X8=A7, X9=A6, X10=A5, X11=A4, X12=D43, X13=D4, X14=D5, X15=D2.
// ---------------------------------------------------------------------------
constexpr uint8_t CONVEYOR_COUNT = 4;
constexpr uint8_t SENSOR_COUNT = 8;

// Two sensors per conveyor: A is the receive end, B is the opposite end.
const uint8_t SENSOR_A[CONVEYOR_COUNT] = {A15, A13, A11, A9};  // X0, X2, X4, X6
const uint8_t SENSOR_B[CONVEYOR_COUNT] = {A14, A12, A10, A8};  // X1, X3, X5, X7

// Safety / operator inputs.
constexpr uint8_t PIN_BUMPER_LEFT  = A7;  // X8
constexpr uint8_t PIN_BUMPER_RIGHT = A6;  // X9
constexpr uint8_t PIN_EMG          = A5;  // X10
constexpr uint8_t PIN_START        = A4;  // X11
constexpr uint8_t PIN_STOP         = 43;  // X12

// Optional fork limit inputs.
constexpr uint8_t PIN_FORK_TOP    = 4;    // X13
constexpr uint8_t PIN_FORK_BOTTOM = 5;    // X14

// ---------------------------------------------------------------------------
// 0.7.0 inputs (pin plan approved 2026-12-22, PLC_PINOUT_REVIEW.md)
// ---------------------------------------------------------------------------
// Charger contact: +24V on X20 (PNP 24V input, D9) when the robot is on the charger.
constexpr uint8_t PIN_CHARGE_CONTACT = 9;            // X20
constexpr bool CHARGE_CONTACT_ACTIVE_HIGH = false;   // opto ON pulls the MCU pin low -> CHECK ON THE BOARD
constexpr uint16_t CHARGE_DEBOUNCE_MS = 100;
// E-stop relay feedback on X13: auxiliary NC contact, closed (X13 = 0V) when the relay has dropped out.
// Conveyor vehicles only (X13 is the fork top limit). Off until the wire is fitted.
constexpr bool RELAY_FEEDBACK_ENABLED = false;
constexpr uint8_t PIN_RELAY_FEEDBACK = 4;            // X13
constexpr uint32_t RELAY_FEEDBACK_MAX_MS = 500;

// Every X terminal in order, only for the raw I/O report (XSTAT).
const uint8_t X_ALL[24] = {A15, A14, A13, A12, A11, A10, A9, A8, A7, A6, A5, A4, 43, 4, 5, 2,
                           3, 6, 7, 8, 9, 49, 48, 47};
const uint8_t Y_ALL[20] = {23, 38, 24, 25, 26, 27, 28, 29, 39, 30, 31, 32, 33, 34, 35, 36, 40, 41, 14, 15};

// PCB has isolated/conditioned X inputs -> INPUT (not INPUT_PULLUP).
constexpr uint8_t INPUT_PIN_MODE = INPUT;

// Input state polarity (Datasheet: active MCU-side input level is 0V).
constexpr bool SENSOR_ACTIVE_HIGH = false;
// Safety inputs assumed NC (healthy/closed -> LOW; pressed/open wire -> HIGH).
constexpr bool BUMPER_ACTIVE_HIGH = true;
constexpr bool EMG_ACTIVE_HIGH = true;
constexpr bool STOP_ACTIVE_HIGH = true;
// START assumed NO contact pulling X11 low.
constexpr bool START_ACTIVE_HIGH = false;
// Fork limits assumed NC opening at limit.
constexpr bool FORK_LIMIT_ACTIVE_HIGH = true;

// Debounce timings (ms).
constexpr uint16_t EMG_ENGAGE_DEBOUNCE_MS      = 5;
constexpr uint16_t SAFETY_ENGAGE_DEBOUNCE_MS   = 10;
constexpr uint16_t SAFETY_RELEASE_DEBOUNCE_MS  = 50;
constexpr uint16_t SENSOR_DEBOUNCE_MS          = 25;
constexpr uint16_t BUTTON_DEBOUNCE_MS          = 30;

// ---------------------------------------------------------------------------
// Board output pin map (Y terminals - IOTPLC-A02)
// NPN outputs: Y0=D23, Y1=D38, Y2=D24, Y3=D25, Y4=D26, Y5=D27,
//              Y6=D28, Y7=D29, Y8=D39, Y9=D30, Y10=D31, Y11=D32,
//              Y12=D33, Y13=D34, Y14=D35, Y15=D36.
// Relay outputs: Y16=D40, Y17=D41, Y18=D14, Y19=D15.
// ---------------------------------------------------------------------------
const uint8_t CONV_FWD[CONVEYOR_COUNT] = {23, 24, 26, 28};  // Y0, Y2, Y4, Y6
const uint8_t CONV_REV[CONVEYOR_COUNT] = {38, 25, 27, 29};  // Y1, Y3, Y5, Y7

// 5V logic hardware PWM pins for conveyor motor drivers.
const uint8_t CONV_PWM[CONVEYOR_COUNT] = {10, 11, 44, 45};

// Four signal lamps on relay outputs Y16..Y19.
constexpr uint8_t PIN_LIGHT_LEFT_1  = 40;  // Y16 (CM5)
constexpr uint8_t PIN_LIGHT_LEFT_2  = 41;  // Y17 (CM5)
constexpr uint8_t PIN_LIGHT_RIGHT_1 = 14;  // Y18 (CM6)
constexpr uint8_t PIN_LIGHT_RIGHT_2 = 15;  // Y19 (CM6)
const uint8_t LIGHT_PINS[4] = {
  PIN_LIGHT_LEFT_1,
  PIN_LIGHT_LEFT_2,
  PIN_LIGHT_RIGHT_1,
  PIN_LIGHT_RIGHT_2
};

// PIO outputs TR_REQ / BUSY / COMPT on Y8..Y10 (CM3). Disabled until the station PIO is wired.
constexpr bool AUX_ENABLED = false;
constexpr uint8_t AUX_COUNT = 3;
const uint8_t AUX_PINS[AUX_COUNT] = {39, 30, 31};  // Y8, Y9, Y10

// 0.7.0: horn has its own output and command, so it can never look like TR_REQ to a station.
constexpr uint8_t PIN_HORN = 32;                    // Y11 (CM3)
constexpr uint32_t HORN_MAX_MS = 5000;              // firmware switches it off by itself

// 0.7.0: flashing lamps driven locally on NPN outputs (relays would wear out).
constexpr uint8_t PIN_LAMP_LINK  = 35;              // Y14: slow flash = no host link
constexpr uint8_t PIN_LAMP_ALARM = 36;              // Y15: fast flash = E-stop / STOP / bumper / relay fault
constexpr uint32_t LAMP_LINK_HALF_MS = 500;
constexpr uint32_t LAMP_ALARM_HALF_MS = 250;

// Optional fork outputs: NPN Y12/Y13 + 5V PWM D46. Disabled by default.
constexpr bool FORK_ENABLED = false;
constexpr uint8_t PIN_FORK_UP   = 33;  // Y12 (CM4)
constexpr uint8_t PIN_FORK_DOWN = 34;  // Y13 (CM4)
constexpr uint8_t PIN_FORK_PWM  = 46;  // General IO, 5V logic PWM only
constexpr uint32_t FORK_CMD_TIMEOUT_MS = 400;
constexpr uint32_t FORK_DEADTIME_MS = 150;

// Datasheet: 0V MCU-side active control -> Active-LOW default.
constexpr bool NPN_OUTPUT_ACTIVE_HIGH = false;
constexpr bool RELAY_OUTPUT_ACTIVE_HIGH = false;

// ---------------------------------------------------------------------------
// Application configuration
// ---------------------------------------------------------------------------
const int8_t CONVEYOR_DIRECTION_SIGN[CONVEYOR_COUNT] = {1, 1, 1, 1};
constexpr bool BUMPER_STOPS_CONVEYORS = true;
constexpr uint32_t MAX_RUN_TIME_MS = 15000;  // Hard local safety limit
constexpr uint32_t CONV_DEADTIME_MS = 150;    // 0.7.0: pause before reversing a belt
constexpr uint32_t CARGO_CLEAR_MS = 2000;     // 0.7.0: both sensors empty this long at rest -> cargo removed by hand
constexpr uint32_t ID_PERIOD_MS = 1000;

// Bidirectional communications / watchdog.
// Robot Master sends POLL,<seq>*XX every 50 ms (20 Hz).
constexpr uint32_t COMM_TIMEOUT_MS = 800;   // 0.7.0: was 2000; POLL runs at 20 Hz
constexpr uint32_t USB_LOCAL_STATUS_PERIOD_MS = 100;
constexpr bool REQUIRE_HEARTBEAT_FOR_MOTION = true;

// ============================================================================
// Debounced digital input helper
// ============================================================================
struct DebouncedInput {
  uint8_t pin;
  bool activeHigh;
  uint16_t engageMs;
  uint16_t releaseMs;
  bool stable;
  bool lastRaw;
  uint32_t changedMs;

  void begin(uint8_t p, bool actHigh, uint16_t onMs, uint16_t offMs) {
    pin = p;
    activeHigh = actHigh;
    engageMs = onMs;
    releaseMs = offMs;
    pinMode(pin, INPUT_PIN_MODE);
    const bool r = readRaw();
    stable = r;
    lastRaw = r;
    changedMs = millis();
  }

  bool readRaw() const {
    const bool raw = (digitalRead(pin) == HIGH);
    return activeHigh ? raw : !raw;
  }

  void update(uint32_t now) {
    const bool r = readRaw();
    if (r != lastRaw) {
      lastRaw = r;
      changedMs = now;
    }
    if (r != stable) {
      const uint16_t needed = r ? engageMs : releaseMs;
      if ((now - changedMs) >= needed) {
        stable = r;
      }
    }
  }
};

// ============================================================================
// Runtime state
// ============================================================================
enum ConveyorMode : uint8_t {
  MODE_IDLE = 0,
  MODE_RECEIVE = 1,
  MODE_SEND = 2,
  MODE_FAULT = 3,
};

struct ConveyorRuntime {
  ConveyorMode mode;
  uint8_t speedPercent;
  uint32_t startedMs;
  uint32_t requestedDurationMs;
  bool cargoPresent;
  bool sendSawSensorA;
  bool fault;
  bool recvSawSensorA;    // cargo has entered during RECEIVE
  bool cargoSettled;      // cargo was seen by a sensor while the belt was at rest
  uint32_t emptySinceMs;  // 0 = a sensor is covered
  int8_t appliedDir;      // direction on the outputs now (0 = stopped)
  int8_t lastDir;         // last direction driven
  uint32_t stoppedMs;     // when the outputs last dropped
  int8_t pendingDir;      // direction waiting for the dead time
};

DebouncedInput dinSensorA[CONVEYOR_COUNT];
DebouncedInput dinSensorB[CONVEYOR_COUNT];
DebouncedInput dinBumperLeft;
DebouncedInput dinBumperRight;
DebouncedInput dinEmg;
DebouncedInput dinStart;
DebouncedInput dinStop;
DebouncedInput dinForkTop;
DebouncedInput dinForkBottom;
DebouncedInput dinCharge;
uint32_t hornUntilMs = 0;
bool hornOn = false;
bool relayFault = false;
uint32_t estopSinceMs = 0;

ConveyorRuntime conveyor[CONVEYOR_COUNT];
uint32_t statusSequence = 0;
uint8_t lightMask = 0;
uint8_t auxMask = 0;

bool commOnline = false;
bool haveLastCommandSeq = false;
uint32_t lastHeartbeatMs = 0;
uint32_t lastCommandSeq = 0;
char lastCommandFrame[128] = {0};
char lastCommandName[16] = {0};
bool currentFrameIsNew = false;
bool lastResponseReady = false;
bool lastResponseIsNack = false;
char lastResponseDetail[32] = {0};
uint32_t rxLineCount = 0;
uint32_t ackCount = 0;
uint32_t nackCount = 0;
uint32_t crcErrorCount = 0;

// Fork lift state (millis-wraparound-safe deadtime).
char forkDir = 'S';
uint8_t forkSpeed = 0;
uint32_t forkLastCmdMs = 0;
bool forkInDeadtime = false;
uint32_t forkDeadStartMs = 0;
uint8_t forkApplied = 0;  // 0 stop, 1 up, 2 down
uint8_t forkFault = 0;    // 1 both limits active, 2 safety chain active

// ============================================================================
// CRC-8/SMBUS (poly=0x07, init=0x00)
// ============================================================================
uint8_t crc8Compute(const char *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint8_t>(data[i]);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x80U) {
        crc = static_cast<uint8_t>((crc << 1) ^ 0x07U);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

// Verify trailing "*XX" CRC-8 and strip it in-place on success.
bool verifyAndStripCrc(char *line) {
  char *star = strrchr(line, '*');
  if (star == nullptr) return false;
  if (star[1] == '\0' || star[2] == '\0' || star[3] != '\0') return false;

  const int hi = hexNibble(star[1]);
  const int lo = hexNibble(star[2]);
  if (hi < 0 || lo < 0) return false;

  const uint8_t received = static_cast<uint8_t>((hi << 4) | lo);
  const size_t payloadLen = static_cast<size_t>(star - line);
  const uint8_t expected = crc8Compute(line, payloadLen);
  if (received != expected) return false;

  *star = '\0';
  return true;
}

void writeFramedTo(Print &out, const char *payload) {
  const uint8_t crc = crc8Compute(payload, strlen(payload));
  char suffix[6];
  snprintf(suffix, sizeof(suffix), "*%02X", crc);
  out.print(payload);
  out.println(suffix);
}

void sendProtocolLine(const char *payload) {
  writeFramedTo(AGV_SERIAL, payload);
#if USB_MONITOR_MIRROR
  Serial.print(F("[RS485 TX] "));
  writeFramedTo(Serial, payload);
#endif
}

// ============================================================================
// Hardware I/O helpers
// ============================================================================
void writeNpnOutput(uint8_t pin, bool on) {
  const bool levelHigh = (on == NPN_OUTPUT_ACTIVE_HIGH);
  digitalWrite(pin, levelHigh ? HIGH : LOW);
}

void writeRelayOutput(uint8_t pin, bool on) {
  const bool levelHigh = (on == RELAY_OUTPUT_ACTIVE_HIGH);
  digitalWrite(pin, levelHigh ? HIGH : LOW);
}

void configureNpnOutput(uint8_t pin) {
  // Preload inactive level BEFORE switching pin to OUTPUT (prevents power-on glitch).
  digitalWrite(pin, NPN_OUTPUT_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(pin, OUTPUT);
}

void configureRelayOutput(uint8_t pin) {
  digitalWrite(pin, RELAY_OUTPUT_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(pin, OUTPUT);
}

uint8_t speedPercentToPwm(uint8_t percent) {
  if (percent > 100U) percent = 100U;
  return static_cast<uint8_t>((static_cast<uint16_t>(percent) * 255U) / 100U);
}

void updateInputs() {
  const uint32_t now = millis();
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    dinSensorA[i].update(now);
    dinSensorB[i].update(now);
  }
  dinBumperLeft.update(now);
  dinBumperRight.update(now);
  dinEmg.update(now);
  dinStart.update(now);
  dinStop.update(now);
  dinForkTop.update(now);
  dinForkBottom.update(now);
  dinCharge.update(now);
}

inline bool sensorA(uint8_t index) { return dinSensorA[index].stable; }
inline bool sensorB(uint8_t index) { return dinSensorB[index].stable; }
inline bool bumperLeft()           { return dinBumperLeft.stable; }
inline bool bumperRight()          { return dinBumperRight.stable; }
inline bool emergencyActive()      { return dinEmg.stable; }
inline bool startPressed()         { return dinStart.stable; }
inline bool stopPressed()          { return dinStop.stable; }
inline bool forkTop()              { return dinForkTop.stable; }
inline bool chargeContact()        { return dinCharge.stable; }
inline bool forkBottom()           { return dinForkBottom.stable; }

bool generalSafetyStop() {
  return emergencyActive() || stopPressed() ||
         (BUMPER_STOPS_CONVEYORS && (bumperLeft() || bumperRight()));
}

// ============================================================================
// Conveyor outputs
// ============================================================================
void stopConveyorHardware(uint8_t index) {
  writeNpnOutput(CONV_FWD[index], false);
  writeNpnOutput(CONV_REV[index], false);
  analogWrite(CONV_PWM[index], 0);
  ConveyorRuntime &c = conveyor[index];
  c.pendingDir = 0;
  if (c.appliedDir != 0) {
    c.lastDir = c.appliedDir;
    c.appliedDir = 0;
    c.stoppedMs = millis();
  }
}

// Returns false while the belt is still in the reversing dead time (pendingDir keeps the request).
bool driveConveyorHardware(uint8_t index, int direction, uint8_t speedPercent) {
  ConveyorRuntime &c = conveyor[index];
  const int8_t dir = static_cast<int8_t>(CONVEYOR_DIRECTION_SIGN[index] < 0 ? -direction : direction);

  // Always drop both direction coils and PWM before asserting new direction.
  stopConveyorHardware(index);
  if (dir == 0) return true;
  if (c.lastDir != 0 && c.lastDir != dir && (millis() - c.stoppedMs) < CONV_DEADTIME_MS) {
    c.pendingDir = static_cast<int8_t>(direction);
    return false;
  }
  writeNpnOutput(dir > 0 ? CONV_FWD[index] : CONV_REV[index], true);
  analogWrite(CONV_PWM[index], speedPercentToPwm(speedPercent));
  c.appliedDir = dir;
  return true;
}

void setIdle(uint8_t index) {
  stopConveyorHardware(index);
  conveyor[index].mode = MODE_IDLE;
  conveyor[index].speedPercent = 0;
  conveyor[index].startedMs = 0;
  conveyor[index].requestedDurationMs = 0;
  conveyor[index].sendSawSensorA = false;
}

void stopAllConveyors() {
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    setIdle(i);
  }
}

bool startConveyor(uint8_t index, ConveyorMode mode, uint8_t speedPercent,
                   uint32_t durationMs) {
  if (index >= CONVEYOR_COUNT) return false;

  if (generalSafetyStop()) {
    setIdle(index);
    return false;
  }

  conveyor[index].fault = false;
  conveyor[index].mode = mode;
  conveyor[index].speedPercent = (speedPercent > 100U) ? 100U : speedPercent;
  conveyor[index].startedMs = millis();
  conveyor[index].requestedDurationMs = durationMs;
  conveyor[index].sendSawSensorA = false;
  conveyor[index].recvSawSensorA = false;
  conveyor[index].cargoSettled = false;

  if (conveyor[index].speedPercent == 0) {
    setIdle(index);
    return true;
  }

  if (mode == MODE_RECEIVE) {
    if (sensorB(index)) {
      conveyor[index].cargoPresent = true;
      setIdle(index);
      return false;
    }
    driveConveyorHardware(index, +1, conveyor[index].speedPercent);
    return true;
  } else if (mode == MODE_SEND) {
    driveConveyorHardware(index, -1, conveyor[index].speedPercent);
    return true;
  }

  setIdle(index);
  return false;
}

// ============================================================================
// Signal lights (Y16..Y19) & optional AUX outputs (Y8..Y11)
// ============================================================================
void applyLightMask(uint8_t mask) {
  lightMask = mask & 0x0F;
  for (uint8_t i = 0; i < 4; ++i) {
    writeRelayOutput(LIGHT_PINS[i], (lightMask & (1U << i)) != 0);
  }
}

void applyAuxMask(uint8_t mask) {
  auxMask = mask & 0x07;
  if (!AUX_ENABLED) return;
  for (uint8_t i = 0; i < AUX_COUNT; ++i) {
    writeNpnOutput(AUX_PINS[i], (auxMask & (1U << i)) != 0);
  }
}

void setHorn(uint32_t durationMs) {
  if (durationMs > HORN_MAX_MS) durationMs = HORN_MAX_MS;
  hornOn = durationMs > 0;
  hornUntilMs = millis() + durationMs;
  writeNpnOutput(PIN_HORN, hornOn);
}

// Horn time-out, E-stop relay feedback and the two flashing lamps.
void updateSignals() {
  const uint32_t now = millis();
  if (hornOn && static_cast<int32_t>(now - hornUntilMs) >= 0) setHorn(0);

  if (!emergencyActive()) {
    estopSinceMs = now;
    relayFault = false;
  } else if (RELAY_FEEDBACK_ENABLED && !FORK_ENABLED && (now - estopSinceMs) > RELAY_FEEDBACK_MAX_MS) {
    relayFault = digitalRead(PIN_RELAY_FEEDBACK) == HIGH;   // E-stop pressed but the relay has not dropped out
  }

  writeNpnOutput(PIN_LAMP_LINK, !commOnline && ((now / LAMP_LINK_HALF_MS) & 1U));
  writeNpnOutput(PIN_LAMP_ALARM, (generalSafetyStop() || relayFault) && ((now / LAMP_ALARM_HALF_MS) & 1U));
}

// ============================================================================
// Fork outputs and state machine (millis()-wraparound-safe)
// ============================================================================
void forkOutputs(uint8_t dir, uint8_t speed) {
  writeNpnOutput(PIN_FORK_UP, false);
  writeNpnOutput(PIN_FORK_DOWN, false);
  analogWrite(PIN_FORK_PWM, 0);

  if (dir == 1) writeNpnOutput(PIN_FORK_UP, true);
  if (dir == 2) writeNpnOutput(PIN_FORK_DOWN, true);
  if (dir != 0) analogWrite(PIN_FORK_PWM, speedPercentToPwm(speed));

  forkApplied = dir;
}

void stopForkImmediate(uint32_t now) {
  forkDir = 'S';
  forkSpeed = 0;
  if (FORK_ENABLED && forkApplied != 0) {
    forkOutputs(0, 0);
    forkInDeadtime = true;
    forkDeadStartMs = now;
  } else if (FORK_ENABLED) {
    forkOutputs(0, 0);
  }
}

void stopAllActuators() {
  stopAllConveyors();
  stopForkImmediate(millis());
  if (AUX_ENABLED) {
    applyAuxMask(0);
  }
  setHorn(0);
}

void updateFork() {
  if (!FORK_ENABLED) return;

  const uint32_t now = millis();
  if (forkInDeadtime && (now - forkDeadStartMs) >= FORK_DEADTIME_MS) {
    forkInDeadtime = false;
  }

  uint8_t want = 0;
  if (forkDir == 'U') want = 1;
  else if (forkDir == 'D') want = 2;

  const bool top = forkTop();
  const bool bottom = forkBottom();
  forkFault = (top && bottom) ? 1 : 0;

  if ((now - forkLastCmdMs) > FORK_CMD_TIMEOUT_MS) want = 0;

  if (generalSafetyStop()) {
    if (want != 0) forkFault = 2;
    want = 0;
    forkDir = 'S';
    forkSpeed = 0;
  }

  if (forkFault == 1) want = 0;
  if (want == 1 && top) want = 0;
  if (want == 2 && bottom) want = 0;

  if (want == 0) {
    if (forkApplied != 0) {
      forkOutputs(0, 0);
      forkInDeadtime = true;
      forkDeadStartMs = now;
    }
    return;
  }

  if (want != forkApplied) {
    if (forkApplied != 0) {
      forkOutputs(0, 0);
      forkInDeadtime = true;
      forkDeadStartMs = now;
      return;
    }
    if (forkInDeadtime) return;
    forkOutputs(want, forkSpeed);
    return;
  }

  analogWrite(PIN_FORK_PWM, speedPercentToPwm(forkSpeed));
}

void formatForkStatus(char *buf, size_t bufSize, uint32_t forkSeq) {
  // ADS1115 channel mapping for fork height is not yet assigned; -1 = unavailable.
  snprintf(buf, bufSize, "FSTAT,%lu,-1,%u,%u,%u,%u",
           (unsigned long)forkSeq,
           forkTop() ? 1U : 0U,
           forkBottom() ? 1U : 0U,
           forkApplied != 0 ? 1U : 0U,
           static_cast<unsigned int>(forkFault));
}

void publishForkStatus() {
  if (!FORK_ENABLED) return;
  static uint32_t forkSeq = 0;
  char line[64];
  formatForkStatus(line, sizeof(line), ++forkSeq);
  sendProtocolLine(line);
}

// ============================================================================
// Local conveyor state machine
// ============================================================================
void updateConveyors() {
  const uint32_t now = millis();

  if (generalSafetyStop()) {
    stopAllConveyors();
    return;
  }

  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    ConveyorRuntime &c = conveyor[i];

    if (sensorA(i) || sensorB(i)) {
      c.emptySinceMs = 0;
      if (c.mode == MODE_IDLE) {
        c.cargoPresent = true;
        c.cargoSettled = true;
      }
    } else if (c.emptySinceMs == 0) {
      c.emptySinceMs = (now != 0) ? now : 0xFFFFFFFFUL;   // 0 means "covered"; never a time in the future
    } else if (c.mode == MODE_IDLE && c.cargoSettled && (now - c.emptySinceMs) >= CARGO_CLEAR_MS) {
      // Cargo rested on a sensor and is gone: taken off by hand. Cargo stopped BETWEEN the sensors is never
      // "settled", so it is not forgotten here.
      c.cargoPresent = false;
      c.cargoSettled = false;
    }

    if (c.mode == MODE_IDLE || c.mode == MODE_FAULT) continue;

    if (c.pendingDir != 0) {
      if (driveConveyorHardware(i, c.pendingDir, c.speedPercent)) c.startedMs = now;
      else continue;
    }

    const uint32_t elapsed = now - c.startedMs;
    if (c.mode == MODE_RECEIVE && sensorA(i)) {
      c.recvSawSensorA = true;
      c.cargoPresent = true;
    }

    if (c.requestedDurationMs > 0 && elapsed >= c.requestedDurationMs) {
      // 0.7.0: cargo came in but never reached the far sensor -> it is stuck half way, report a fault.
      const bool stuck = c.mode == MODE_RECEIVE && c.recvSawSensorA && !sensorB(i);
      setIdle(i);
      if (stuck) {
        c.mode = MODE_FAULT;
        c.fault = true;
      }
      continue;
    }

    if (elapsed >= MAX_RUN_TIME_MS) {
      stopConveyorHardware(i);
      c.mode = MODE_FAULT;
      c.fault = true;
      c.speedPercent = 0;
      continue;
    }

    if (c.mode == MODE_RECEIVE) {
      if (sensorB(i)) {
        c.cargoPresent = true;
        setIdle(i);
      }
    } else if (c.mode == MODE_SEND) {
      if (sensorA(i)) c.sendSawSensorA = true;
      if (c.sendSawSensorA && !sensorA(i)) {
        c.cargoPresent = false;
        setIdle(i);
      }
    }
  }
}

// ============================================================================
// Serial protocol v0.6.0 (CRC-8 framed request/response RS485 mode)
// ============================================================================
void sendAck(uint32_t seq, const char *cmd, const char *detail) {
  char line[96];
  snprintf(line, sizeof(line), "ACK,%lu,%s,%s", (unsigned long)seq, cmd, detail);
  sendProtocolLine(line);
  ++ackCount;
  if (currentFrameIsNew && seq == lastCommandSeq &&
      strcmp(cmd, lastCommandName) == 0) {
    lastResponseReady = true;
    lastResponseIsNack = false;
    strncpy(lastResponseDetail, detail, sizeof(lastResponseDetail) - 1);
    lastResponseDetail[sizeof(lastResponseDetail) - 1] = '\0';
  }
}

void sendNack(uint32_t seq, const char *cmd, const char *reason) {
  char line[96];
  snprintf(line, sizeof(line), "NACK,%lu,%s,%s", (unsigned long)seq, cmd, reason);
  sendProtocolLine(line);
  ++nackCount;
  if (currentFrameIsNew && seq == lastCommandSeq &&
      strcmp(cmd, lastCommandName) == 0) {
    lastResponseReady = true;
    lastResponseIsNack = true;
    strncpy(lastResponseDetail, reason, sizeof(lastResponseDetail) - 1);
    lastResponseDetail[sizeof(lastResponseDetail) - 1] = '\0';
  }
}

void sendDuplicateResponse(uint32_t seq, const char *cmd) {
  if (lastResponseReady && seq == lastCommandSeq &&
      strcmp(cmd, lastCommandName) == 0 && lastResponseIsNack) {
    sendNack(seq, cmd, lastResponseDetail);
  } else {
    sendAck(seq, cmd, "DUPLICATE");
  }
}

bool parseU32(const char *text, uint32_t &value) {
  if (text == nullptr || *text == '\0' || *text == '-') return false;
  char *endPtr = nullptr;
  const unsigned long parsed = strtoul(text, &endPtr, 10);
  if (endPtr == text || *endPtr != '\0') return false;
  value = static_cast<uint32_t>(parsed);
  return true;
}

bool parseSmallInt(const char *text, int minValue, int maxValue, int &value) {
  uint32_t parsed = 0;
  if (!parseU32(text, parsed) || parsed < static_cast<uint32_t>(minValue) ||
      parsed > static_cast<uint32_t>(maxValue)) return false;
  value = static_cast<int>(parsed);
  return true;
}

bool checkSequence(uint32_t seq, const char *rawFrame, const char *cmd,
                   bool &isDuplicate) {
  isDuplicate = false;
  currentFrameIsNew = false;
  if (!haveLastCommandSeq) {
    lastCommandSeq = seq;
    strncpy(lastCommandFrame, rawFrame, sizeof(lastCommandFrame) - 1);
    lastCommandFrame[sizeof(lastCommandFrame) - 1] = '\0';
    strncpy(lastCommandName, cmd, sizeof(lastCommandName) - 1);
    lastCommandName[sizeof(lastCommandName) - 1] = '\0';
    haveLastCommandSeq = true;
    lastResponseReady = false;
    currentFrameIsNew = true;
    return true;
  }

  if (seq == lastCommandSeq) {
    if (strcmp(rawFrame, lastCommandFrame) == 0) {
      isDuplicate = true;
      return true;
    }
    return false;
  }

  if (static_cast<int32_t>(seq - lastCommandSeq) > 0) {
    lastCommandSeq = seq;
    strncpy(lastCommandFrame, rawFrame, sizeof(lastCommandFrame) - 1);
    lastCommandFrame[sizeof(lastCommandFrame) - 1] = '\0';
    strncpy(lastCommandName, cmd, sizeof(lastCommandName) - 1);
    lastCommandName[sizeof(lastCommandName) - 1] = '\0';
    lastResponseReady = false;
    currentFrameIsNew = true;
    return true;
  }
  return false;
}

uint8_t buildSensorMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    if (sensorA(i)) mask |= (1U << (i * 2));
    if (sensorB(i)) mask |= (1U << (i * 2 + 1));
  }
  return mask;
}

uint8_t buildCargoMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    if (conveyor[i].cargoPresent) mask |= (1U << i);
  }
  return mask;
}

uint8_t buildRunningMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    if (conveyor[i].mode == MODE_RECEIVE || conveyor[i].mode == MODE_SEND) {
      mask |= (1U << i);
    }
  }
  return mask;
}

uint8_t buildFaultMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    if (conveyor[i].fault || conveyor[i].mode == MODE_FAULT) {
      mask |= (1U << i);
    }
  }
  return mask;
}

void formatStatusLine(char *buf, size_t bufSize) {
  uint8_t bumperMask = 0;
  if (bumperLeft()) bumperMask |= 0x01;
  if (bumperRight()) bumperMask |= 0x02;

  snprintf(buf, bufSize,
           "PSTAT,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
           (unsigned long)statusSequence,
           (unsigned long)millis(),
           static_cast<unsigned int>(buildSensorMask()),
           static_cast<unsigned int>(bumperMask),
           emergencyActive() ? 1U : 0U,
           startPressed() ? 1U : 0U,
           stopPressed() ? 1U : 0U,
           static_cast<unsigned int>(buildCargoMask()),
           static_cast<unsigned int>(buildRunningMask()),
           static_cast<unsigned int>(buildFaultMask()),
           static_cast<unsigned int>(lightMask),
           static_cast<unsigned int>(conveyor[0].mode),
           static_cast<unsigned int>(conveyor[1].mode),
           static_cast<unsigned int>(conveyor[2].mode),
           static_cast<unsigned int>(conveyor[3].mode));
}

void publishStatusToRobotAndMonitor() {
  ++statusSequence;
  char line[120];
  formatStatusLine(line, sizeof(line));
  sendProtocolLine(line);
}

// 0.7.0: raw terminals. X bit = 1: input energised (MCU pin low). Y bit = 1: output on.
// flags: bit0 charger contact, bit1 E-stop relay fault, bit2 horn.
void publishRawIo() {
  uint32_t x = 0;
  for (uint8_t i = 0; i < 24; ++i) if (digitalRead(X_ALL[i]) == LOW) x |= (1UL << i);
  uint32_t y = 0;
  for (uint8_t i = 0; i < 20; ++i) {
    const bool activeHigh = i < 16 ? NPN_OUTPUT_ACTIVE_HIGH : RELAY_OUTPUT_ACTIVE_HIGH;
    if ((digitalRead(Y_ALL[i]) == HIGH) == activeHigh) y |= (1UL << i);
  }
  const uint8_t flags = (chargeContact() ? 1U : 0U) | (relayFault ? 2U : 0U) | (hornOn ? 4U : 0U);
  char line[48];
  snprintf(line, sizeof(line), "XSTAT,%lu,%06lX,%05lX,%u", (unsigned long)statusSequence,
           (unsigned long)x, (unsigned long)y, static_cast<unsigned int>(flags));
  sendProtocolLine(line);
}

void publishLocalUsbStatus() {
#if USB_MONITOR_MIRROR
  ++statusSequence;
  char line[120];
  formatStatusLine(line, sizeof(line));
  Serial.print(F("[LOCAL] "));
  writeFramedTo(Serial, line);
#endif
}

void publishLinkStatusToRobotAndMonitor() {
  const int32_t heartbeatAge = commOnline
      ? static_cast<int32_t>(millis() - lastHeartbeatMs)
      : -1;
  char line[104];
  snprintf(line, sizeof(line), "LSTAT,%lu,%u,%ld,%lu,%lu,%lu,%lu",
           (unsigned long)millis(),
           commOnline ? 1U : 0U,
           (long)heartbeatAge,
           (unsigned long)(haveLastCommandSeq ? lastCommandSeq : 0),
           (unsigned long)rxLineCount,
           (unsigned long)nackCount,
           (unsigned long)crcErrorCount);
  sendProtocolLine(line);
}

void publishIdentity() {
  char line[48];
  snprintf(line, sizeof(line), "ID,AGV_PLC_MEGA2560,%s", FW_VERSION);
  sendProtocolLine(line);
}

void setCommunicationOnline() {
  const bool wasOffline = !commOnline;
  commOnline = true;
  lastHeartbeatMs = millis();
  if (wasOffline) {
#if USB_MONITOR_MIRROR
    Serial.println(F("[LINK] ONLINE - heartbeat received"));
#endif
    char eventLine[48];
    snprintf(eventLine, sizeof(eventLine), "COMM,ONLINE,%lu",
             (unsigned long)millis());
    sendProtocolLine(eventLine);
  }
}

void handleLine(char *line) {
  ++rxLineCount;
  currentFrameIsNew = false;

#if USB_MONITOR_MIRROR
  Serial.print(F("[RS485 RX] "));
  Serial.println(line);
#endif

  // Validate and strip mandatory CRC-8 (*XX) before parsing fields.
  if (!verifyAndStripCrc(line)) {
    ++crcErrorCount;
    sendNack(0, "CRC", "BAD_CRC");
    return;
  }

  char originalFrame[128];
  strncpy(originalFrame, line, sizeof(originalFrame) - 1);
  originalFrame[sizeof(originalFrame) - 1] = '\0';

  char *fields[8] = {nullptr, nullptr, nullptr, nullptr,
                     nullptr, nullptr, nullptr, nullptr};
  uint8_t fieldCount = 0;
  char *savePtr = nullptr;
  char *token = strtok_r(line, ",", &savePtr);
  while (token != nullptr && fieldCount < 8) {
    fields[fieldCount++] = token;
    token = strtok_r(nullptr, ",", &savePtr);
  }

  if (fieldCount < 2 || fields[0] == nullptr) {
    sendNack(0, "UNKNOWN", "BAD_FORMAT");
    return;
  }

  const char *cmd = fields[0];
  uint32_t seq = 0;
  if (!parseU32(fields[1], seq)) {
    sendNack(0, cmd, "BAD_SEQUENCE");
    return;
  }

  // ------------------------- HEARTBEAT / POLL ------------------------------
  if (strcmp(cmd, "HB") == 0 || strcmp(cmd, "PING") == 0 ||
      strcmp(cmd, "POLL") == 0) {
    if (fieldCount != 2) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }

    bool duplicate = false;
    if (!checkSequence(seq, originalFrame, cmd, duplicate)) {
      sendNack(seq, cmd, "STALE_SEQUENCE");
      return;
    }

    setCommunicationOnline();
    if (duplicate) sendDuplicateResponse(seq, cmd);
    else sendAck(seq, cmd, "OK");

    if (strcmp(cmd, "POLL") == 0) {
      publishStatusToRobotAndMonitor();
      publishForkStatus();
      publishRawIo();
      publishLinkStatusToRobotAndMonitor();  // final POLL response line
    } else {
      publishLinkStatusToRobotAndMonitor();
    }
    return;
  }

  // ----------------------------- DISCOVER ----------------------------------
  if (strcmp(cmd, "DISCOVER") == 0) {
    if (fieldCount != 2) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }
    // Sent once by a host that has just (re)opened the port: forget the previous
    // host's sequence so its first POLL is not rejected as STALE_SEQUENCE.
    // Outputs and the heartbeat timer are left untouched.
    haveLastCommandSeq = false;
    lastCommandFrame[0] = '\0';
    lastCommandName[0] = '\0';
    lastResponseReady = false;
    sendAck(seq, cmd, "OK");
    publishIdentity();
    return;
  }

  // ----------------------------- STOPALL -----------------------------------
  // Always accepted (even when LINK_DOWN or stale sequence) and stops
  // conveyors + fork + auxiliary outputs immediately.
  if (strcmp(cmd, "STOPALL") == 0) {
    if (fieldCount != 2) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }
    bool duplicate = false;
    const bool sequenceAccepted = checkSequence(seq, originalFrame, cmd, duplicate);
    stopAllActuators();
    if (sequenceAccepted && duplicate) sendDuplicateResponse(seq, cmd);
    else sendAck(seq, cmd, "OK");
    return;
  }

  // All non-stop motion/output commands require a live heartbeat link.
  if (REQUIRE_HEARTBEAT_FOR_MOTION &&
      (!commOnline || (millis() - lastHeartbeatMs > COMM_TIMEOUT_MS))) {
    sendNack(seq, cmd, "LINK_DOWN");
    return;
  }

  // ------------------------------ CONVEYOR ---------------------------------
  if (strcmp(cmd, "CV") == 0) {
    if (fieldCount != 6) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }

    int conveyorId = 0;
    int speed = 0;
    uint32_t durationMs = 0;
    if (!parseSmallInt(fields[2], 1, CONVEYOR_COUNT, conveyorId)) {
      sendNack(seq, cmd, "BAD_CONVEYOR_ID");
      return;
    }
    if (strlen(fields[3]) != 1 ||
        (fields[3][0] != 'R' && fields[3][0] != 'S' && fields[3][0] != 'X')) {
      sendNack(seq, cmd, "BAD_MODE");
      return;
    }
    if (!parseSmallInt(fields[4], 0, 100, speed)) {
      sendNack(seq, cmd, "BAD_SPEED");
      return;
    }
    if (!parseU32(fields[5], durationMs)) {
      sendNack(seq, cmd, "BAD_DURATION");
      return;
    }

    bool duplicate = false;
    if (!checkSequence(seq, originalFrame, cmd, duplicate)) {
      sendNack(seq, cmd, "STALE_SEQUENCE");
      return;
    }
    if (duplicate) {
      sendDuplicateResponse(seq, cmd);
      return;
    }

    const uint8_t index = static_cast<uint8_t>(conveyorId - 1);
    if (fields[3][0] == 'X') {
      conveyor[index].fault = false;
      setIdle(index);
      sendAck(seq, cmd, "OK");
      return;
    }

    if (generalSafetyStop()) {
      sendNack(seq, cmd, "SAFETY_ACTIVE");
      return;
    }
    if (fields[3][0] == 'R' && sensorB(index)) {
      conveyor[index].cargoPresent = true;
      sendNack(seq, cmd, "DESTINATION_OCCUPIED");
      return;
    }

    const bool started = startConveyor(
        index, fields[3][0] == 'R' ? MODE_RECEIVE : MODE_SEND,
        static_cast<uint8_t>(speed), durationMs);
    if (started) sendAck(seq, cmd, "OK");
    else sendNack(seq, cmd, "START_INTERLOCKED");
    return;
  }

  // -------------------------------- LED ------------------------------------
  if (strcmp(cmd, "LED") == 0) {
    if (fieldCount != 3) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }
    int mask = 0;
    if (!parseSmallInt(fields[2], 0, 15, mask)) {
      sendNack(seq, cmd, "BAD_MASK");
      return;
    }
    bool duplicate = false;
    if (!checkSequence(seq, originalFrame, cmd, duplicate)) {
      sendNack(seq, cmd, "STALE_SEQUENCE");
      return;
    }
    if (!duplicate) applyLightMask(static_cast<uint8_t>(mask));
    if (duplicate) sendDuplicateResponse(seq, cmd);
    else sendAck(seq, cmd, "OK");
    return;
  }

  // -------------------------------- AUX ------------------------------------
  if (strcmp(cmd, "AUX") == 0) {
    if (fieldCount != 3) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }
    int mask = 0;
    if (!parseSmallInt(fields[2], 0, 15, mask)) {
      sendNack(seq, cmd, "BAD_MASK");
      return;
    }
    bool duplicate = false;
    if (!checkSequence(seq, originalFrame, cmd, duplicate)) {
      sendNack(seq, cmd, "STALE_SEQUENCE");
      return;
    }
    if (duplicate) {
      sendDuplicateResponse(seq, cmd);
      return;
    }
    if (!AUX_ENABLED) {
      sendNack(seq, cmd, "AUX_DISABLED");
      return;
    }
    applyAuxMask(static_cast<uint8_t>(mask));
    sendAck(seq, cmd, "OK");
    return;
  }

  // -------------------------------- HORN -----------------------------------
  // HORN,<seq>,<ms>: 0 = off, at most HORN_MAX_MS. Allowed during E-stop (it is a warning).
  if (strcmp(cmd, "HORN") == 0) {
    uint32_t ms = 0;
    if (fieldCount != 3 || !parseU32(fields[2], ms)) {
      sendNack(seq, cmd, fieldCount != 3 ? "BAD_FIELD_COUNT" : "BAD_DURATION");
      return;
    }
    bool duplicate = false;
    if (!checkSequence(seq, originalFrame, cmd, duplicate)) {
      sendNack(seq, cmd, "STALE_SEQUENCE");
      return;
    }
    if (duplicate) {
      sendDuplicateResponse(seq, cmd);
      return;
    }
    setHorn(ms);
    sendAck(seq, cmd, "OK");
    return;
  }

  // -------------------------------- FORK -----------------------------------
  if (strcmp(cmd, "FORK") == 0) {
    if (fieldCount != 4) {
      sendNack(seq, cmd, "BAD_FIELD_COUNT");
      return;
    }
    if (strlen(fields[2]) != 1 ||
        (fields[2][0] != 'U' && fields[2][0] != 'D' && fields[2][0] != 'S')) {
      sendNack(seq, cmd, "BAD_DIRECTION");
      return;
    }
    int speed = 0;
    if (!parseSmallInt(fields[3], 0, 100, speed)) {
      sendNack(seq, cmd, "BAD_SPEED");
      return;
    }
    bool duplicate = false;
    if (!checkSequence(seq, originalFrame, cmd, duplicate)) {
      sendNack(seq, cmd, "STALE_SEQUENCE");
      return;
    }
    if (duplicate) {
      sendDuplicateResponse(seq, cmd);
      return;
    }
    if (!FORK_ENABLED) {
      sendNack(seq, cmd, "FORK_DISABLED");
      return;
    }
    if (fields[2][0] == 'S') {
      stopForkImmediate(millis());
      sendAck(seq, cmd, "OK");
      return;
    }
    if (generalSafetyStop()) {
      sendNack(seq, cmd, "SAFETY_ACTIVE");
      return;
    }
    forkDir = fields[2][0];
    forkSpeed = static_cast<uint8_t>(speed);
    forkLastCmdMs = millis();
    sendAck(seq, cmd, "OK");
    return;
  }

  sendNack(seq, cmd, "UNKNOWN_COMMAND");
}

// Non-blocking line assembler for the AGV RS485 serial port.
void parseSerialInput() {
  static char buffer[128];
  static size_t len = 0;
  static bool overflow = false;

  while (AGV_SERIAL.available() > 0) {
    const int c = AGV_SERIAL.read();
    if (c < 0) break;

    if (c == '\n' || c == '\r') {
      if (len > 0 && !overflow) {
        buffer[len] = '\0';
        handleLine(buffer);
      } else if (overflow) {
#if USB_MONITOR_MIRROR
        Serial.println(F("[RS485 RX] ERROR: line too long; discarded"));
#endif
        sendNack(0, "UNKNOWN", "LINE_TOO_LONG");
      }
      len = 0;
      overflow = false;
      continue;
    }

    if (len < sizeof(buffer) - 1) {
      buffer[len++] = static_cast<char>(c);
    } else {
      overflow = true;
    }
  }
}

void updateCommunicationWatchdog() {
  if (commOnline && (millis() - lastHeartbeatMs > COMM_TIMEOUT_MS)) {
    commOnline = false;
    haveLastCommandSeq = false;
    lastCommandFrame[0] = '\0';
    lastCommandName[0] = '\0';
    lastResponseReady = false;
    currentFrameIsNew = false;
    stopAllActuators();
#if USB_MONITOR_MIRROR
    Serial.print(F("[LINK] LOST - heartbeat timeout, stopped at ms="));
    Serial.println(millis());
#endif
  }
}

// ============================================================================
// Setup / main loop
// ============================================================================
void setup() {
  // Always clear WDT reset flag and disable WDT first to avoid Mega2560 bootloops.
  MCUSR = 0;
  wdt_disable();

  Serial.begin(USB_DEBUG_BAUD);  // USB debug/programming port
  AGV_SERIAL.begin(AGV_BAUD);    // link to AGV/ROS bridge (AGV_LINK_PORT)

  // Preload all hardware outputs to safe inactive levels first. 0.7.0: ALL 20 Y terminals, also the unused ones.
  for (uint8_t i = 0; i < 20; ++i) {
    if (i < 16) configureNpnOutput(Y_ALL[i]);
    else configureRelayOutput(Y_ALL[i]);
  }
  for (uint8_t i = 0; i < 24; ++i) pinMode(X_ALL[i], INPUT_PIN_MODE);
  for (uint8_t i = 0; i < CONVEYOR_COUNT; ++i) {
    configureNpnOutput(CONV_FWD[i]);
    configureNpnOutput(CONV_REV[i]);

    pinMode(CONV_PWM[i], OUTPUT);
    analogWrite(CONV_PWM[i], 0);

    dinSensorA[i].begin(SENSOR_A[i], SENSOR_ACTIVE_HIGH, SENSOR_DEBOUNCE_MS, SENSOR_DEBOUNCE_MS);
    dinSensorB[i].begin(SENSOR_B[i], SENSOR_ACTIVE_HIGH, SENSOR_DEBOUNCE_MS, SENSOR_DEBOUNCE_MS);

    conveyor[i].mode = MODE_IDLE;
    conveyor[i].speedPercent = 0;
    conveyor[i].startedMs = 0;
    conveyor[i].requestedDurationMs = 0;
    conveyor[i].cargoPresent = false;
    conveyor[i].sendSawSensorA = false;
    conveyor[i].fault = false;
    conveyor[i].recvSawSensorA = false;
    conveyor[i].cargoSettled = false;
    conveyor[i].emptySinceMs = 0;
    conveyor[i].appliedDir = 0;
    conveyor[i].lastDir = 0;
    conveyor[i].stoppedMs = 0;
    conveyor[i].pendingDir = 0;

    stopConveyorHardware(i);
  }

  dinBumperLeft.begin(PIN_BUMPER_LEFT, BUMPER_ACTIVE_HIGH,
                      SAFETY_ENGAGE_DEBOUNCE_MS, SAFETY_RELEASE_DEBOUNCE_MS);
  dinBumperRight.begin(PIN_BUMPER_RIGHT, BUMPER_ACTIVE_HIGH,
                       SAFETY_ENGAGE_DEBOUNCE_MS, SAFETY_RELEASE_DEBOUNCE_MS);
  dinEmg.begin(PIN_EMG, EMG_ACTIVE_HIGH,
               EMG_ENGAGE_DEBOUNCE_MS, SAFETY_RELEASE_DEBOUNCE_MS);
  dinStart.begin(PIN_START, START_ACTIVE_HIGH,
                 BUTTON_DEBOUNCE_MS, BUTTON_DEBOUNCE_MS);
  dinStop.begin(PIN_STOP, STOP_ACTIVE_HIGH,
                SAFETY_ENGAGE_DEBOUNCE_MS, SAFETY_RELEASE_DEBOUNCE_MS);
  dinForkTop.begin(PIN_FORK_TOP, FORK_LIMIT_ACTIVE_HIGH,
                   SAFETY_ENGAGE_DEBOUNCE_MS, SAFETY_RELEASE_DEBOUNCE_MS);
  dinForkBottom.begin(PIN_FORK_BOTTOM, FORK_LIMIT_ACTIVE_HIGH,
                      SAFETY_ENGAGE_DEBOUNCE_MS, SAFETY_RELEASE_DEBOUNCE_MS);

  dinCharge.begin(PIN_CHARGE_CONTACT, CHARGE_CONTACT_ACTIVE_HIGH, CHARGE_DEBOUNCE_MS, CHARGE_DEBOUNCE_MS);

  for (uint8_t i = 0; i < 4; ++i) {
    configureRelayOutput(LIGHT_PINS[i]);
  }
  applyLightMask(0);

  if (AUX_ENABLED) {
    for (uint8_t i = 0; i < AUX_COUNT; ++i) {
      configureNpnOutput(AUX_PINS[i]);
    }
    applyAuxMask(0);
  }

  if (FORK_ENABLED) {
    configureNpnOutput(PIN_FORK_UP);
    configureNpnOutput(PIN_FORK_DOWN);
    pinMode(PIN_FORK_PWM, OUTPUT);
    analogWrite(PIN_FORK_PWM, 0);
    forkOutputs(0, 0);
  }

  delay(50);
  Serial.println(F("AGV PLC IOTPLC-A02 ready; " AGV_LINK_NAME ", fw=0.7.0, protocol=0.6.0, CRC8=ON, WDT=1s"));
#if USB_MONITOR_MIRROR
  Serial.println(F("[MONITOR] USB mirror enabled"));
  Serial.println(F("[LINK] WAITING_FOR_HEARTBEAT"));
  Serial.println(F("[PROTOCOL] Robot: POLL,<seq>*XX every 50 ms; watchdog = 800 ms"));
  char idLine[48];
  snprintf(idLine, sizeof(idLine), "ID,AGV_PLC_MEGA2560,%s", FW_VERSION);
  writeFramedTo(Serial, idLine);
#endif

  // Enable AVR hardware watchdog (1 second) once setup is complete.
  wdt_enable(WDTO_1S);
}

void loop() {
  wdt_reset();

  updateInputs();
  parseSerialInput();
  updateCommunicationWatchdog();
  updateConveyors();
  updateFork();
  updateSignals();

#if USB_MONITOR_MIRROR
  static uint32_t lastUsbStatusMs = 0;
  static uint32_t lastUsbIdMs = 0;
  const uint32_t now = millis();
  if (now - lastUsbStatusMs >= USB_LOCAL_STATUS_PERIOD_MS) {
    lastUsbStatusMs = now;
    publishLocalUsbStatus();
    if (FORK_ENABLED) {
      static uint32_t usbForkSeq = 0;
      char fLine[64];
      formatForkStatus(fLine, sizeof(fLine), ++usbForkSeq);
      Serial.print(F("[LOCAL] "));
      writeFramedTo(Serial, fLine);
    }
  }

  // Identity repeats on USB debug monitor only; on half-duplex RS485,
  // ID is returned ONLY in response to Robot DISCOVER,<seq>*XX.
  if (now - lastUsbIdMs >= ID_PERIOD_MS) {
    lastUsbIdMs = now;
    char idLine[48];
    snprintf(idLine, sizeof(idLine), "ID,AGV_PLC_MEGA2560,%s", FW_VERSION);
    writeFramedTo(Serial, idLine);
  }
#endif
}
