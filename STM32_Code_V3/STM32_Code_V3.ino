// 3DOF by Andrey Zhuravlev
// Timer-based-stepping and PID controls added by Laith Wattar

// V3 Changes:
// - Motion Smoothing/Buffer removed
// - Toggleable PID motion shaping added:
//   - STM32 PID is NOT true closed-loop; it uses estimated step-count position (no encoder connection)
//   - Servo drives run their own PID loops internally with encoder feedback (true closed-loop)
//   - STM32 shapes step/dir commands before servo; servo corrects any position errors
//   - Ki MUST stay at 0 (servo speed loop already has integral - avoid double integration. Adjust it at your own risk.)
//   - V3 Code requires usage of an updated shmotioncontroller file. This will unlock custom SimHub PID sliders in the Protocol Control Panel (click on output settings).
//   - These sliders can change the PID parameters via I2C, but motion must first be disabled in SimHub. Once edited, re-enable motion and test.

// e-mail: v.azhure@gmail.com
// original version from 2025-06-21
// modified version from 2026-03-01
// modified version from 2026-03-10 : struct STATE speedMMperSEC uint8_t -> uint16_t. Overal length of struct not changed because of alignment
// modified version from 2026-03-19 : added enum PID_FLAGS, struct PID_STATE, updated command set enum COMMAND
// stm32duino version
// modified version from 2026-03-20 : Fixed Homing interruption logic (Reset/Disable now aborts homing state machine)
// modified version from 2026-03-28 : Fixed setStepFrequency, startStepping. Canceling homeing if CMD_CLEAR ALARM appear
// modified version from 2026-04-12 Master code: removed text commands for SimHub. (Sketch uses 31348 bytes (47%) of program storage space)
// Slave: Sketch uses 34500 bytes (52%) of program storage space.
// modified version from 2026-12-07 review fixes:
//   [1] SFU1610 branch: homing pull-off increased to STEPS/2 = 500 steps 
//       (5 mm) — pull-off MUST equal SAFE_DIST so the
//       reference point (MAX_POS) matches the physical switch position exactly.
//   [2] Synchronized parking: slave PARKING/UNPARKING now use the per-axis slow speed
//       (iSlowPulseDelay). Master measures live slave positions before CMD_PARK and
//       sends proportional per-axis CMD_SET_SLOW_SPEED, so all legs reach MIN_POS
//       simultaneously -> no platform skew / no stalled drivers on a rigid mount.
//   [3] Pulse integrity: an aborted half-pulse (STEP left HIGH when stopping or
//       changing direction) was emitted to the drive but never counted -> position
//       drift vs the servo encoder. All forced STEP-low paths now count the pending
//       pulse in the direction it was emitted. Also setStepFrequency() skips
//       redundant ARR reloads.
//   [4] Robustness: limit switch debounce (~20 ms); homing pull-off retries (x3) with
//       ALARM if the switch stays active; 20 s hard timeout on every blocking wait
//       loop (previously a missed pulse = infinite loop); CMD_SET_SLOW_SPEED clamps
//       its argument (div-by-zero protection).

//!!!!!!!!!!!!!!!!!!!!!!!!!!!! WARNING !!!!!!!!!!!!!!!!!!!!!!!!!!!!
// NOTE: MAKE SURE TO EDIT LINES FOR BALLSCREW LENGTH CONFIGURATION!
// Also please double check:
// -LED_PIN
// -MM_PER_REV - distance in mm per revolution
// -MAX_REVOLUTIONS - total travel distance devided by MM_PER_REV
// -STEPS_PER_REVOLUTIONS - Steps per revolution, decreased from 2000 to 1000 to accomadate slower STM32s (verify ratio on your specific servo controller)
//!!!!!!!!!!!!!!!!!!!!!!!!!!!! WARNING !!!!!!!!!!!!!!!!!!!!!!!!!!!!

// NOTE: select fake STM32F103C8 or Generik STM32F103C series, CPU Speed 74Mhz, upload method STLink, Optimize Fast (-O1)
// https://www.stm32duino.com/
//
// append to Board Manager URLs:
// http://dan.drown.org/stm32duino/package_STM32duino_index.json
// https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
//
// Download and install ST-Link Utility https://www.st.com/en/development-tools/stsw-link004.html

// #define DEBUG
// Board: STM32F103C8T6 5 pcs (master + 4 slave)

#define I2C_SDA PB7
#define I2C_SCL PB6
#include <Wire_slave.h>
#include <stdio.h>
#include <bitset>
#include <math.h>
//#include <ctype.h>

// Uncomment this line if you using SF1610
#define SFU1610  // Used only in SLAVE devices

// Uncomment this line to flash MASTER device
// Comment this line to flash SLAVE devices
#define I2CMASTER

// Maximal number of linear actuators
#define MAX_LINEAR_ACTUATORS 4
// Number of linear actuators
#define LINEAR_ACTUATORS MAX_LINEAR_ACTUATORS

#define SLAVE_ADDR_FL 10  // Front / Front Left
#define SLAVE_ADDR_RL 11  // Rear Left
#define SLAVE_ADDR_RR 12  // Rear Right
#define SLAVE_ADDR_FR 13  // Front RIGHT

#define SLAVE_FIRST SLAVE_ADDR_FL
#define SLAVE_LAST (SLAVE_FIRST + LINEAR_ACTUATORS - 1)

void allPinsPulldown() {
  for (int pin = PA0; pin <= PC15; pin++) pinMode(pin, INPUT_PULLDOWN);
}

inline int WireRead(uint8_t* ptr, uint8_t len) {
  int cnt = Wire.available();
  len = len > cnt ? cnt : len;
  for (int t = 0; t < len; t++) {
    ptr[t] = Wire.read();
  }
  return len;
}

template<class T>
const T& clamp(const T& x, const T& a, const T& b) {
  if (x < a) {
    return a;
  } else if (b < x) {
    return b;
  } else
    return x;
}

#ifndef I2CMASTER
/////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Uncomment a single line with desired Address to flash SLAVE device
//#define SLAVE_ADDR SLAVE_ADDR_FL
//#define SLAVE_ADDR SLAVE_ADDR_RL
//#define SLAVE_ADDR SLAVE_ADDR_RR
#define SLAVE_ADDR SLAVE_ADDR_FR
#endif

#define SERIAL_BAUD_RATE 115200

// override Serial Port buffer size
#define SERIAL_TX_BUFFER_SIZE 512
#define SERIAL_RX_BUFFER_SIZE 512

#define LED_PIN PC13  //PB2  // PC13  // * Check your board. Some have PB2 or another (label near LED).

enum MODE : uint8_t { UNKNOWN,
                      CONNECTED,
                      DISABLED,
                      HOMEING,
                      PARKING,
                      READY,
                      ALARM,
                      PARKED,
                      UNPARKING
};

enum COMMAND : uint8_t { CMD_HOME,
                         CMD_MOVE,
                         CMD_SET_SPEED,
                         CMD_DISABLE,
                         CMD_ENABLE,
                         CMD_GET_STATE,
                         CMD_CLEAR_ALARM,
                         CMD_PARK,
                         SET_ALARM,
                         CMD_SET_SLOW_SPEED,
                         CMD_SET_ACCEL,
                         CMD_MOVE_SH,
                         CMD_SET_PID_KP,      // 0x0C
                         CMD_SET_PID_KI,      // 0x0D
                         CMD_SET_PID_KD,      // 0x0E
                         CMD_SET_PID_KS,      // 0x0F
                         CMD_SET_PID_ENABLE,  // 0x10
                         CMD_SET_PID_BLEND,   // 0x11
                         CMD_GET_PID_STATE,   // 0x12
                         CMD_STORE_PID,       // 0x13
                         CMD_RESTORE_PID      // 0x14
};

enum FLAGS : uint8_t { NONE = 0,
                       STATE_ON_LIMIT_SWITCH = 1,
                       STATE_HOMED = 1 << 1,
};

enum PID_FLAGS : uint8_t {
  PID_NONE = 0,
  PID_ENABLED = 1,
  PID_MASTER_SYNC = 1 << 1,
  PID_DIAG_ENABLED = 1 << 2,  // Diagnostics: set false after validation if SimHub parsing is affected.
};

#define PID_STATE_ID 255

#define HAS_FLAG(x, flag) (((x) & (flag)) == (flag))
#define SET_FLAG(x, flag) ((x) = static_cast<decltype(x)>((x) | (flag)))
#define CLEAR_FLAG(x, flag) ((x) = static_cast<decltype(x)>((x) & ~(flag)))
#define TOGGLE_FLAG(x, flag) ((x) = static_cast<decltype(x)>((x) ^ (flag)))

struct STATE {
  MODE mode;
  FLAGS flags;
  uint16_t speedMMperSEC;
  int32_t currentpos;
  int32_t targetpos;
  int32_t min;
  int32_t max;
};

const int STATE_LEN = sizeof(STATE);

struct PCCMD {
  uint8_t header = 0;
  uint8_t len;  // len
  COMMAND cmd;
  uint8_t reserved;
  int32_t data[MAX_LINEAR_ACTUATORS];
} pccmd;

// FOR SimHub
struct PCCMD_SH {
  uint8_t header = 0;
  uint8_t len;  // len
  COMMAND cmd;
  uint8_t reserved;
  uint16_t data[MAX_LINEAR_ACTUATORS];
  uint16_t data2[MAX_LINEAR_ACTUATORS];  // EMPTY
};

PCCMD_SH& pccmd_sh = *(PCCMD_SH*)&pccmd;

const int RAW_DATA_LEN = sizeof(PCCMD);

#ifdef I2CMASTER  // MASTER CODE below

#include <EEPROM.h>

#define ALARM_PIN PA4
#define SIGNAL_PIN PA5

// Synchronized parking: base speed (mm/s) for the leg with the longest remaining
// distance. Every other leg gets a proportional share (master measures live
// positions before CMD_PARK), so all legs reach MIN_POS at the same moment and
// the rigid platform cannot skew or stall a driver against the floor mount.
#define PARK_SYNC_SPEED_MM_SEC 10

struct PID_STATE {
  uint8_t version = 1;
  PID_FLAGS flags = PID_FLAGS::PID_NONE;
  uint16_t masterPidBlend = 100;  // [0..100]
  float masterPidKp = 15.0f;
  float masterPidKi = 0.0f;
  float masterPidKd = 0.02f;
  float masterPidKs = 0.30f;
} pid_state;

const int PID_STATE_LEN = sizeof(PID_STATE);

#define PID_EEPROM_MAGIC 0x5A  // Magic number for EEPROM
#define PID_EEPROM_ADDR 0      // EEPROM addr for PID

void savePidToEEPROM() {
  EEPROM.update(PID_EEPROM_ADDR, PID_EEPROM_MAGIC);

  uint8_t* ptr = (uint8_t*)&pid_state;
  for (int i = 0; i < PID_STATE_LEN; i++) {
    EEPROM.update(PID_EEPROM_ADDR + 1 + i, ptr[i]);
  }
}

bool loadPidFromEEPROM() {
  if (EEPROM.read(PID_EEPROM_ADDR) != PID_EEPROM_MAGIC) {
    return false;
  }

  uint8_t* ptr = (uint8_t*)&pid_state;
  for (int i = 0; i < PID_STATE_LEN; i++) {
    ptr[i] = EEPROM.read(PID_EEPROM_ADDR + 1 + i);
  }
  return true;
}

void UpdateMasterPidMirror(uint8_t cmd, uint32_t data) {
  switch (cmd) {
    case COMMAND::CMD_SET_PID_KP:
      pid_state.masterPidKp = clamp((float)data / 10.0f, 0.0f, 200.0f);
      break;
    case COMMAND::CMD_SET_PID_KI:
      pid_state.masterPidKi = clamp((float)data / 10.0f, 0.0f, 50.0f);
      break;
    case COMMAND::CMD_SET_PID_KD:
      pid_state.masterPidKd = clamp((float)data / 100.0f, 0.0f, 50.0f);
      break;
    case COMMAND::CMD_SET_PID_KS:
      pid_state.masterPidKs = clamp((float)data / 100.0f, 0.0f, 1.0f);
      break;
    case COMMAND::CMD_SET_PID_ENABLE:
      if (data != 0)
        SET_FLAG(pid_state.flags, PID_FLAGS::PID_ENABLED);
      else
        CLEAR_FLAG(pid_state.flags, PID_FLAGS::PID_ENABLED);
      break;
    case COMMAND::CMD_SET_PID_BLEND:
      pid_state.masterPidBlend = (uint16_t)data;
      break;
    default:
      break;
  }
}

bool TransmitCMD(uint8_t addr, uint8_t cmd, uint32_t data);

// Device states
STATE st[MAX_LINEAR_ACTUATORS];
bool arr_slaves[MAX_LINEAR_ACTUATORS];

#define SET_SLAVE_STATE(idx, x) arr_slaves[idx] = x
#define HAS_SLAVE(idx) arr_slaves[idx]

volatile bool bAlarm = false;
volatile bool estopLatched = false;
uint32_t lastAlarmBroadcastMs = 0;

// Alarm input event
void OnAlarm() {
  bAlarm = true;
  estopLatched = true;
}

void ActualizePID() {
  for (int t = 0; t < LINEAR_ACTUATORS; t++) {
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_ENABLE, 0);
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_KI, pid_state.masterPidKi * 10.0f);
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_KP, pid_state.masterPidKp * 10.0f);
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_KD, pid_state.masterPidKd * 100.0f);
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_KS, pid_state.masterPidKs * 100.0f);
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_BLEND, pid_state.masterPidBlend);
    TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_PID_ENABLE, HAS_FLAG(pid_state.flags, PID_FLAGS::PID_ENABLED) ? 1 : 0);
  }
}

#define RETRY_CNT 3

void setup() {
  loadPidFromEEPROM();
  allPinsPulldown();

  pinMode(LED_PIN, OUTPUT);
  pinMode(ALARM_PIN, INPUT_PULLDOWN);
  pinMode(SIGNAL_PIN, INPUT_PULLDOWN);
  digitalWrite(LED_PIN, HIGH);

  attachInterrupt(ALARM_PIN, OnAlarm, RISING);
  estopLatched = (digitalRead(ALARM_PIN) == HIGH);
  if (estopLatched) {
    bAlarm = true;
  }
  Wire.begin();
  // Wire.setClock(400000);  // Reverted due to connectivity issues: use default I2C clock
  delay(1000);
  int nFound = 0;
  for (int t = 0; t < RETRY_CNT; t++) {
    nFound = 0;
    // scanning slave devices
    for (int addr = SLAVE_FIRST; addr <= SLAVE_LAST; addr++) {
      Wire.beginTransmission(addr);
      uint8_t err = Wire.endTransmission();
      SET_SLAVE_STATE(addr - SLAVE_FIRST, err == 0);
      if (err == 0) nFound++;
    }
    if (nFound == MAX_LINEAR_ACTUATORS)
      break;
    delay(100);
  }

  digitalWrite(LED_PIN, nFound == 0 ? HIGH : LOW);

  ActualizePID();

  Serial.begin(SERIAL_BAUD_RATE);
  while (!Serial)
    ;  // wait connected

#ifdef DEBUG
  // I2C Devices scan
  Serial.println("Seeking slave devices");
  for (int addr = SLAVE_FIRST; addr <= SLAVE_LAST; addr++)
    for (int t = 0; t < RETRY_CNT; t++) {
      Wire.beginTransmission(addr);
      uint8_t err = Wire.endTransmission();
      if (err == 0) {
        Serial.print("Found Device: ");
        Serial.println(addr);
        break;
      } else if (err == 4) {
        Serial.print("Unknown error at address ");
        Serial.println(addr);
      }
      delay(500);
    }
  Serial.println("Seeking finished");
#endif
}

#define CMD_ID 0
// serial input buffer
uint8_t buf[RAW_DATA_LEN * 2];
int offset = 0;
volatile bool _bDataPresent = false;
unsigned long _lasttime;

void serialEvent() {
  int data_cnt = std::min(Serial.available(), RAW_DATA_LEN);
  if (data_cnt < 1)
    return;
  for (int t = 0; t < data_cnt; ++t) {
    int byte = Serial.read();
    if (offset > 0) {
      buf[offset++] = byte;
      if (offset == RAW_DATA_LEN) {
        memcpy(&pccmd, buf, RAW_DATA_LEN);
        _bDataPresent = true;
        _lasttime = millis();
        offset = 0;
      }
    } else {
      if (byte == CMD_ID) {
        if (Serial.peek() == RAW_DATA_LEN) {
          buf[offset++] = CMD_ID;
        }
      }
    }
  }
}

bool RequestSlaveState(uint8_t addr, uint8_t* ptr, uint8_t len) {
  if (HAS_SLAVE(addr - SLAVE_FIRST) && Wire.requestFrom(addr, len) == len && WireRead(ptr, len) == len) {
    return true;
  }
  return false;
}

bool TransmitCMD(uint8_t addr, uint8_t cmd, uint32_t data) {
  if (HAS_SLAVE(addr - SLAVE_FIRST)) {
    Wire.beginTransmission(addr);
    Wire.write(cmd);
    Wire.write((uint8_t*)&data, sizeof(uint32_t));
    return Wire.endTransmission() == 0;
  }
  return false;
}

void loop() {
  bool estopActive = (digitalRead(ALARM_PIN) == HIGH);
  if (estopActive) {
    estopLatched = true;
  }

  if (bAlarm || (estopActive && (millis() - lastAlarmBroadcastMs) > 100)) {
    for (int addr = SLAVE_FIRST; addr <= SLAVE_LAST; addr++)
      TransmitCMD(addr, COMMAND::SET_ALARM, 1);
    bAlarm = false;
    lastAlarmBroadcastMs = millis();
  }

  if (Serial.available())
    serialEvent();

  if (_bDataPresent) {
    digitalWrite(LED_PIN, LOW);  // Turn LED on
    switch (pccmd.cmd) {
      case COMMAND::CMD_HOME:
      case COMMAND::CMD_ENABLE:
      case COMMAND::SET_ALARM:
      case COMMAND::CMD_DISABLE:
        {
          // While E-stop is latched, block all motion/state-changing commands.
          if (estopLatched) {
            break;
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (pccmd.data[t] == 1)
              TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, 0);
          }
        }
        break;
      case COMMAND::CMD_CLEAR_ALARM:
        {
          // Require E-stop input release before allowing reset/clear.
          if (estopActive) {
            break;
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (pccmd.data[t] == 1)
              TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, 0);
          }
          estopLatched = false;
        }
        break;
      case COMMAND::CMD_MOVE_SH:
        {
          if (estopLatched) {
            break;
          }
          int32_t mappedTargets[LINEAR_ACTUATORS];
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            uint16_t val = pccmd_sh.data[t];
            val = (val >> 8) | (val << 8);
            mappedTargets[t] = map(val, 0, 65535, st[t].min, st[t].max);
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_MOVE, (uint32_t)mappedTargets[t]);
          }
        }
        break;
      case COMMAND::CMD_PARK:
        {
          if (estopLatched) {
            break;
          }
          // Synchronized parking: measure live positions, give each leg a slow
          // speed proportional to its remaining distance -> all legs arrive
          // at MIN_POS simultaneously. Requires per-axis pccmd.data[t] == 1.
          bool anyToPark = false;
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (pccmd.data[t] == 1) anyToPark = true;
          }
          if (!anyToPark) break;

          // st[] is only refreshed on CMD_GET_STATE — read fresh positions
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (pccmd.data[t] == 1 && !RequestSlaveState(SLAVE_FIRST + t, (uint8_t*)&st[t], STATE_LEN))
              st[t].mode = MODE::UNKNOWN;
          }

          int32_t dist[LINEAR_ACTUATORS];
          int32_t maxDist = 0;
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            dist[t] = 0;
            if (pccmd.data[t] == 1 && st[t].mode != MODE::UNKNOWN) {
              dist[t] = st[t].currentpos - st[t].min;  // distance to MIN_POS
              if (dist[t] < 0) dist[t] = 0;
              if (dist[t] > maxDist) maxDist = dist[t];
            }
          }

          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (pccmd.data[t] != 1) continue;
            uint32_t spd = PARK_SYNC_SPEED_MM_SEC;
            if (maxDist > 0 && dist[t] > 0) {
              spd = (uint32_t)((float)PARK_SYNC_SPEED_MM_SEC * (float)dist[t] / (float)maxDist);
              if (spd < 1) spd = 1;
            }
            TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_SET_SLOW_SPEED, spd);
            TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_PARK, 1);
          }
        }
        break;
      case COMMAND::CMD_SET_SPEED:
      case COMMAND::CMD_SET_SLOW_SPEED:
      case COMMAND::CMD_SET_ACCEL:
        {
          if (estopLatched) {
            break;
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++)
            TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, pccmd.data[t]);
        }
        break;
      case COMMAND::CMD_MOVE:
        {
          if (estopLatched) {
            break;
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_MOVE, pccmd.data[t]);
          }
        }
        break;
      case COMMAND::CMD_SET_PID_KP:
      case COMMAND::CMD_SET_PID_KI:
      case COMMAND::CMD_SET_PID_KD:
      case COMMAND::CMD_SET_PID_KS:
      case COMMAND::CMD_SET_PID_ENABLE:
      case COMMAND::CMD_SET_PID_BLEND:
        {
          if (estopLatched) {
            break;
          }
          UpdateMasterPidMirror(pccmd.cmd, (uint32_t)pccmd.data[0]);
          // PID tuning values are applied globally to all actuators.
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, pccmd.data[0]);
          }
        }
        break;
      case COMMAND::CMD_GET_PID_STATE:
        {
          Serial.write(PID_STATE_ID);
          Serial.write(PID_STATE_LEN);
          Serial.write((uint8_t*)&pid_state, PID_STATE_LEN);
        }
        break;
      case COMMAND::CMD_GET_STATE:
        {
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (!RequestSlaveState(SLAVE_FIRST + t, (uint8_t*)&st[t], STATE_LEN))
              st[t].mode = MODE::UNKNOWN;
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            Serial.write(SLAVE_FIRST + t);
            Serial.write(STATE_LEN);
            Serial.write((uint8_t*)&st[t], STATE_LEN);
          }
        }
        break;
      case COMMAND::CMD_RESTORE_PID:
        {
          if (loadPidFromEEPROM())
            ActualizePID();
        }
        break;
      case COMMAND::CMD_STORE_PID:
        {
          savePidToEEPROM();
        }
        break;
    }
    _bDataPresent = false;
    digitalWrite(LED_PIN, HIGH);  // Turn LED off
  }
}
#else  // SLAVE CODE below

volatile MODE mode;

const uint32_t dirPin = PA4;
const uint32_t stepPin = PA5;

const uint32_t STEP_PIN_BIT = stepPin - PA0;
const uint32_t DIR_PIN_BIT = dirPin - PA0;
const uint32_t limiterPinNO = PA6;
const uint8_t limiterPinNC = PA7;

#define ANALOG_INPUT_MAX 4095

volatile uint32_t accel = 25000;  // Acceleration limit in mm/s^2
#define STEPS_CONTROL_DIST STEPS_PER_REVOLUTIONS / 4

// Hard timeout for blocking wait loops (homing pull-off, centering, parking).
// At homing speed 10 mm/s 20 s covers 200 mm — a missed pulse can no longer hang the loop forever.
#define BLOCKING_WAIT_TIMEOUT_MS 20000UL

//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
//ADJUST VALUES BELOW BASED ON YOUR BALLSCREW SPECIFICATIONS

#ifdef SFU1610
const float MM_PER_REV = 10.0f;
const float MAX_REVOLUTIONS = 9.0f;  // 90 mm stroke (from stop to stop)
const int32_t STEPS_PER_REVOLUTIONS = 1000;  // command pulses per revolution 
const int32_t SAFE_DIST_IN_STEPS = STEPS_PER_REVOLUTIONS / 2;  // 5 mm: pull-off distance == safe distance, so MAX_POS matches the switch point exactly
#define MAX_SPEED_MM_SEC 400
#else
const float MM_PER_REV = 5.0f;
const float MAX_REVOLUTIONS = 18f;
const int32_t STEPS_PER_REVOLUTIONS = 2000;
const int32_t SAFE_DIST_IN_STEPS = STEPS_PER_REVOLUTIONS / 2;
#define MAX_SPEED_MM_SEC 120
#endif
//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

const int32_t RANGE = (int32_t)(MAX_REVOLUTIONS * STEPS_PER_REVOLUTIONS);
const int32_t MIN_POS = SAFE_DIST_IN_STEPS;
const int32_t MAX_POS = RANGE - SAFE_DIST_IN_STEPS;
const uint8_t HOME_DIRECTION = HIGH;

#define MIN_PULSE_DELAY 5
#define MIN_REVERSE_DELAY 6

#define MMPERSEC2DELAY(mmps) 1000000 / (STEPS_PER_REVOLUTIONS * mmps / MM_PER_REV)

#define MIN_SPEED_MM_SEC 10
#define SLOW_SPEED_MM_SEC 10
#define DEFAULT_SPEED_MM_SEC 90

#ifndef MAX
#define MAX(a, b) (a > b ? a : b)
#endif

#ifndef MIN
#define MIN(a, b) (a < b ? a : b)
#endif

const int HOMEING_PULSE_DELAY = MAX(MIN_PULSE_DELAY, (int)MMPERSEC2DELAY(MIN_SPEED_MM_SEC) - MIN_PULSE_DELAY);
const int FAST_PULSE_DELAY = MAX(MIN_PULSE_DELAY, (int)MMPERSEC2DELAY(DEFAULT_SPEED_MM_SEC) - MIN_PULSE_DELAY);
const int SLOW_PULSE_DELAY = MAX(FAST_PULSE_DELAY * 2, (int)MMPERSEC2DELAY(SLOW_SPEED_MM_SEC) - MIN_PULSE_DELAY);

volatile int iFastPulseDelay = FAST_PULSE_DELAY;
volatile int iSlowPulseDelay = SLOW_PULSE_DELAY;
int iFastPulseDelayMM = MAX_SPEED_MM_SEC;

volatile int32_t targetPos = (MIN_POS + MAX_POS) / 2;
volatile uint8_t limitSwitchState = HIGH;
volatile bool bHomed = false;
volatile int32_t currentPos = 0;
volatile uint8_t currentDir = LOW;

volatile bool LimitChanged = true;

// Debounce for the limit switch: the ISR only records the event; the main
// loop accepts the new level after the bounce window has passed.
#define LIMIT_DEBOUNCE_MS 20
volatile uint8_t pendingLimitState = HIGH;
volatile uint32_t limitEventMs = 0;

// Unparking: stores CMD_MOVE target while returning from parked position
volatile int32_t pendingMoveTarget = 0;
volatile bool hasPendingMove = false;

// ========== TIMER-BASED STEPPING VARIABLES ==========
HardwareTimer stepTimer(2);  // Timer 2 for Roger Clark core
volatile bool steppingEnabled = false;
volatile bool stepPinState = false;
volatile uint32_t currentFrequency = 1000;
volatile uint32_t accelStepCount = 0;
// ====================================================

// ========== PID CONTROL VARIABLES ==========
struct PIDController {
  float Kp = 1.5f;
  float Ki = 0.0f;
  float Kd = 0.02f;
  float Ks = 0.50f;

  float integralLimit = 400.0f;
  float maxFreq = 40000.0f;
  float minFreq = 100.0f;

  float integral = 0.0f;
  float prevError = 0.0f;
  float derivativeFilter = 0.0f;

  uint32_t lastUpdateTime = 0;
} pid;

volatile int32_t maxAccelSteps = (int32_t)(25000.0f * STEPS_PER_REVOLUTIONS / MM_PER_REV);
volatile bool pidControlEnabled = false;
float pidBlend = 0.35f;
float limitedFrequencyHz = 0.0f;
uint32_t frequencyLimiterLastMs = 0;

const float PID_KP_MIN = 0.0f;
const float PID_KP_MAX = 200.0f;
const float PID_KI_MIN = 0.0f;
const float PID_KI_MAX = 50.0f;
const float PID_KD_MIN = 0.0f;
const float PID_KD_MAX = 50.0f;
const float PID_KS_MIN = 0.0f;
const float PID_KS_MAX = 1.0f;

float computePID(int32_t currentPosition, int32_t targetPosition, uint32_t currentTime) {
  float dt = (currentTime - pid.lastUpdateTime) / 1000.0f;
  if (dt <= 0.0f || dt > 0.5f) {
    dt = 0.001f;
  }
  pid.lastUpdateTime = currentTime;

  float error = (float)(targetPosition - currentPosition);
  float proportional = pid.Kp * error;

  if (fabs(error) < 800.0f) {
    pid.integral += error * dt;
    pid.integral = clamp(pid.integral, -pid.integralLimit, pid.integralLimit);
  } else {
    pid.integral *= 0.9f;
  }
  float integral = pid.Ki * pid.integral;

  float derivative = (error - pid.prevError) / dt;
  pid.derivativeFilter = pid.Ks * pid.derivativeFilter + (1.0f - pid.Ks) * derivative;
  float derivativeTerm = pid.Kd * pid.derivativeFilter;
  pid.prevError = error;

  float output = proportional + integral + derivativeTerm;
  output *= pidBlend;

  float freq = fabs(output);
  if (freq < pid.minFreq && fabs(error) < 2.0f) {
    return 0.0f;
  }

  if (freq < pid.minFreq) freq = pid.minFreq;
  if (freq > pid.maxFreq) freq = pid.maxFreq;
  return freq;
}

void resetPID() {
  pid.integral = 0.0f;
  pid.prevError = (float)(targetPos - currentPos);
  pid.derivativeFilter = 0.0f;
  pid.lastUpdateTime = millis();
}

uint32_t ApplyFrequencyAccelLimit(uint32_t desiredFreqHz) {
  uint32_t nowMs = millis();
  if (frequencyLimiterLastMs == 0) {
    frequencyLimiterLastMs = nowMs;
    limitedFrequencyHz = (float)desiredFreqHz;
    return desiredFreqHz;
  }

  float dt = (nowMs - frequencyLimiterLastMs) / 1000.0f;
  if (dt <= 0.0f || dt > 0.5f) {
    dt = 0.001f;
  }
  frequencyLimiterLastMs = nowMs;

  float maxDelta = (float)maxAccelSteps * dt;
  float delta = (float)desiredFreqHz - limitedFrequencyHz;

  if (fabs(delta) > maxDelta) {
    limitedFrequencyHz += (delta > 0.0f) ? maxDelta : -maxDelta;
  } else {
    limitedFrequencyHz = (float)desiredFreqHz;
  }

  if (limitedFrequencyHz < 0.0f) limitedFrequencyHz = 0.0f;
  if (limitedFrequencyHz > 40000.0f) limitedFrequencyHz = 40000.0f;
  return (uint32_t)(limitedFrequencyHz + 0.5f);
}
// ====================================================

// Convert mm/sec to step frequency (Hz)
inline uint32_t mmPerSecToFreq(uint32_t mmPerSec) {
  return (uint32_t)((float)STEPS_PER_REVOLUTIONS * (float)mmPerSec / MM_PER_REV);
}

// Convert delay (us) to frequency (Hz)
inline uint32_t delayToFreq(uint32_t delayUs) {
  if (delayUs < MIN_PULSE_DELAY) delayUs = MIN_PULSE_DELAY;
  return 1000000 / (delayUs + MIN_PULSE_DELAY);
}

// Count a half-emitted step pulse: the drive has already seen the rising edge
// and WILL step, so the firmware must count it too, in the direction it was
// emitted. Prevents position drift vs the servo encoder on abrupt stops.
inline void countPendingPulse() {
  if (!stepPinState) return;
  if (currentDir == HIGH) {
    currentPos++;
  } else {
    currentPos--;
  }
  stepPinState = false;
}

// ========== TIMER ISR - GENERATES STEP PULSES ==========
void timerISR() {
  if (!steppingEnabled || currentPos == targetPos) {
    countPendingPulse();  // FIX: the aborted half-pulse was emitted to the drive
    steppingEnabled = false;
    GPIOA->regs->BSRR = (1 << (STEP_PIN_BIT + 16));
    return;
  }

  if (limitSwitchState == HIGH && currentDir == HOME_DIRECTION) {
    countPendingPulse();  // FIX: the aborted half-pulse was emitted to the drive
    steppingEnabled = false;
    GPIOA->regs->BSRR = (1 << (STEP_PIN_BIT + 16));
    return;
  }

  if (!stepPinState) {
    GPIOA->regs->BSRR = (1 << STEP_PIN_BIT);
    stepPinState = true;
  } else {
    GPIOA->regs->BSRR = (1 << (STEP_PIN_BIT + 16));
    stepPinState = false;

    if (currentDir == HIGH) {
      currentPos++;
    } else {
      currentPos--;
    }
    accelStepCount++;
  }
}

// ========== INITIALIZE TIMER ==========
void initStepTimer() {
  stepTimer.pause();
  // Prescaler 1 => Timer Clock = 72MHz
  stepTimer.setPrescaleFactor(1);

  // Set a safe default overflow (approx 1100Hz timer freq -> 550Hz step freq)
  stepTimer.setOverflow(65535);

  stepTimer.setMode(TIMER_CH1, TIMER_OUTPUT_COMPARE);
  stepTimer.attachInterrupt(TIMER_CH1, timerISR);
  stepTimer.refresh();
  stepTimer.resume();
}

// ========== SET STEP FREQUENCY ==========
void setStepFrequency(uint32_t freqHz) {
  // FIX: Clamp frequency to safe limits for 16-bit timer @ 72MHz
  // Min freq: 72MHz / 65535 / 2 ≈ 550 Hz.
  // Setting limit to 600 Hz for safety margin.
  if (freqHz < 600) freqHz = 600;
  if (freqHz > 40000) freqHz = 40000;

  // FIX: skip redundant ARR reloads — re-writing the period every loop iteration
  // (READY calls this with a ramping frequency) is wasteful and each reload
  // is a potential timing glitch if it lands mid-period.
  if (freqHz == currentFrequency) {
    return;
  }

  currentFrequency = freqHz;

  // Timer frequency must be double the step frequency for toggle logic
  uint32_t timerFreq = freqHz * 2;

  // Calculate period in clock ticks
  // Timer Clock is 72MHz (72MHz / 1 Prescaler)
  uint32_t overflow = 72000000UL / timerFreq;

  // FIX: ARR register must be (period - 1) because counter starts at 0
  // Check for underflow just in case
  if (overflow > 1) {
    stepTimer.setOverflow(overflow - 1);
  } else {
    stepTimer.setOverflow(1);  // Minimum safe value
  }
}

// ========== START STEPPING ==========
void startStepping(uint8_t dir) {
  if (currentDir != dir) {
    // Direction change - add delay
    steppingEnabled = false;
    countPendingPulse();  // FIX: the aborted half-pulse was emitted in the OLD direction
    GPIOA->regs->BSRR = (1 << (STEP_PIN_BIT + 16));  // Ensure STEP is LOW
    delayMicroseconds(MIN_REVERSE_DELAY);

    // Set direction pin using direct GPIO
    if (dir == HIGH) {
      GPIOA->regs->BSRR = (1 << DIR_PIN_BIT);
    } else {
      GPIOA->regs->BSRR = (1 << (DIR_PIN_BIT + 16));
    }

    currentDir = dir;
    accelStepCount = 0;
  }

  stepPinState = false;  // Always start with LOW state
  steppingEnabled = true;
}

// ========== STOP STEPPING ==========
void stopStepping() {
  countPendingPulse();  // FIX: the aborted half-pulse was emitted to the drive
  steppingEnabled = false;
  GPIOA->regs->BSRR = (1 << (STEP_PIN_BIT + 16));
  limitedFrequencyHz = 0.0f;
  frequencyLimiterLastMs = millis();
}

// Limit switch event: record only, debounce in the main loop
void OnLimitSwitch() {
  pendingLimitState = digitalRead(limiterPinNO);
  limitEventMs = millis();
  LimitChanged = true;
}

void receiveEvent(int size) {
  uint8_t cmd;
  uint32_t data;
  if (size >= 5 && Wire.readBytes(&cmd, 1) == 1 && Wire.readBytes((uint8_t*)&data, sizeof(uint32_t)) == sizeof(uint32_t)) {
    // While in ALARM, only allow clear alarm or reassert alarm commands.
    if (mode == MODE::ALARM && cmd != COMMAND::CMD_CLEAR_ALARM && cmd != COMMAND::SET_ALARM) {
      return;
    }
    switch (cmd) {
      case COMMAND::CMD_HOME:
        // Ignore repeated HOME when already homed and ready (but allow from PARKED).
        if (mode == MODE::READY && bHomed) {
          break;
        }
        if (mode != MODE::HOMEING) {
          hasPendingMove = false;
          pendingMoveTarget = 0;
          stopStepping();  // Ensure clear state
          setStepFrequency(delayToFreq(HOMEING_PULSE_DELAY));
          accelStepCount = 0;

          // Force homing direction output now.
          if (HOME_DIRECTION == HIGH) {
            GPIOA->regs->BSRR = (1 << DIR_PIN_BIT);
          } else {
            GPIOA->regs->BSRR = (1 << (DIR_PIN_BIT + 16));
          }
          currentDir = HOME_DIRECTION;

          currentPos = 0;
          targetPos = RANGE * 1.2;
          bHomed = false;
          mode = MODE::HOMEING;
          resetPID();
        }
        break;
      case COMMAND::CMD_PARK:
        if (bHomed) {
          mode = MODE::PARKING;
          resetPID();
        }
        break;
      case COMMAND::CMD_MOVE:
        if (bHomed && mode == MODE::READY) {
          targetPos = clamp((int32_t)data, (int32_t)MIN_POS, (int32_t)MAX_POS);
        } else if (bHomed && (mode == MODE::PARKED || mode == MODE::UNPARKING)) {
          // Store target and start unparking to center at parking speed
          pendingMoveTarget = clamp((int32_t)data, (int32_t)MIN_POS, (int32_t)MAX_POS);
          hasPendingMove = true;
          if (mode == MODE::PARKED) {
            mode = MODE::UNPARKING;
            resetPID();
          }
        }
        break;
      case COMMAND::CMD_CLEAR_ALARM:
      case COMMAND::CMD_ENABLE:
        {
          // FIX: Stop any motion immediately
          stopStepping();
          LimitChanged = true;
          resetPID();
          hasPendingMove = false;
          pendingMoveTarget = 0;

          // FIX: If we were homing, we are no longer homed
          if (mode == MODE::HOMEING) {
            bHomed = false;
          }

          if (bHomed)
            mode = MODE::READY;
          else
            mode = MODE::CONNECTED;
        }
        break;
      case COMMAND::CMD_DISABLE:
        // FIX: If homing, reset homed flag
        if (mode == MODE::HOMEING) bHomed = false;

        hasPendingMove = false;
        pendingMoveTarget = 0;
        mode = MODE::DISABLED;
        stopStepping();
        break;
      case COMMAND::CMD_SET_SPEED:
        iFastPulseDelayMM = data = clamp((int)data, MIN_SPEED_MM_SEC, MAX_SPEED_MM_SEC);
        iFastPulseDelay = MAX(MIN_PULSE_DELAY, (int)MMPERSEC2DELAY(data) - MIN_PULSE_DELAY);
        pid.maxFreq = (float)mmPerSecToFreq(data);
        break;
      case COMMAND::CMD_SET_SLOW_SPEED:
        // FIX: clamp to >= 1 mm/s — MMPERSEC2DELAY(0) is a division by zero
        data = clamp(data, (uint32_t)1, (uint32_t)MAX_SPEED_MM_SEC);
        iSlowPulseDelay = MAX(iFastPulseDelay, (int)MMPERSEC2DELAY(data) - MIN_PULSE_DELAY);
        break;
      case COMMAND::CMD_SET_ACCEL:
        accel = data;
        maxAccelSteps = (int32_t)((float)accel * STEPS_PER_REVOLUTIONS / MM_PER_REV);
        break;
      case COMMAND::CMD_SET_PID_KP:
        pid.Kp = clamp((float)data / 10.0f, PID_KP_MIN, PID_KP_MAX);
        resetPID();
        break;
      case COMMAND::CMD_SET_PID_KI:
        pid.Ki = clamp((float)data / 10.0f, PID_KI_MIN, PID_KI_MAX);
        resetPID();
        break;
      case COMMAND::CMD_SET_PID_KD:
        pid.Kd = clamp((float)data / 100.0f, PID_KD_MIN, PID_KD_MAX);
        resetPID();
        break;
      case COMMAND::CMD_SET_PID_KS:
        pid.Ks = clamp((float)data / 100.0f, PID_KS_MIN, PID_KS_MAX);
        resetPID();
        break;
      case COMMAND::CMD_SET_PID_ENABLE:
        pidControlEnabled = (data != 0);
        stopStepping();
        resetPID();
        break;
      case COMMAND::CMD_SET_PID_BLEND:
        pidBlend = clamp((float)data / 100.0f, 0.0f, 1.0f);
        resetPID();
        break;
      case COMMAND::SET_ALARM:
        bHomed = false;
        hasPendingMove = false;
        pendingMoveTarget = 0;
        mode = MODE::ALARM;
        stopStepping();
        resetPID();
        break;
    }
  }
}
void requestEvent() {
  if (mode == MODE::UNKNOWN)
    mode = MODE::CONNECTED;
  STATE state = { mode, (FLAGS)((limitSwitchState == HIGH ? FLAGS::STATE_ON_LIMIT_SWITCH : 0) | (bHomed ? FLAGS::STATE_HOMED : 0)), (uint16_t)iFastPulseDelayMM, currentPos, targetPos, MIN_POS, MAX_POS };
  Wire.write((uint8_t*)&state, STATE_LEN);
}

// Initialization
void setup() {
  allPinsPulldown();

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(limiterPinNO, INPUT_PULLDOWN);
  pinMode(limiterPinNC, INPUT_PULLDOWN);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin, LOW);

  targetPos = (MIN_POS + MAX_POS) / 2;

  limitSwitchState = digitalRead(limiterPinNO);
  pendingLimitState = limitSwitchState;

  attachInterrupt(limiterPinNO, OnLimitSwitch, CHANGE);

  initStepTimer();
  resetPID();

  Wire.begin(SLAVE_ADDR);
  Wire.onReceive(receiveEvent);
  Wire.onRequest(requestEvent);

  mode = MODE::UNKNOWN;
  LimitChanged = true;
  currentPos = 0;
}

// Main function
void loop() {
  // Debounced limit switch handling: accept the new level only after the
  // bounce window has passed (subsequent edges re-arm the window)
  if (LimitChanged && (millis() - limitEventMs >= LIMIT_DEBOUNCE_MS)) {
    LimitChanged = false;
    limitSwitchState = digitalRead(limiterPinNO);
    digitalWrite(LED_PIN, !limitSwitchState);
  }

  switch (mode) {
    case MODE::HOMEING:
      {
        if (limitSwitchState == HIGH)  // SITTING ON SWITCH
        {
          stopStepping();

          if (HOME_DIRECTION == HIGH) {
            targetPos = currentPos - SAFE_DIST_IN_STEPS;
          } else {
            targetPos = currentPos + SAFE_DIST_IN_STEPS;
          }

          uint32_t homeFreq = delayToFreq(HOMEING_PULSE_DELAY);
          setStepFrequency(homeFreq);

          // Back off the switch; retry a few times in case of contact bounce
          // or a sticky switch. Give up with ALARM if it never releases.
          for (uint8_t attempt = 0; attempt < 3 && limitSwitchState == HIGH; attempt++) {
            startStepping(!HOME_DIRECTION);

            uint32_t waitStart = millis();
            if (HOME_DIRECTION == HIGH) {
              while (currentPos > targetPos) {
                if (mode != MODE::HOMEING || !steppingEnabled) break;
                if (millis() - waitStart > BLOCKING_WAIT_TIMEOUT_MS) {
                  mode = MODE::ALARM;
                  bHomed = false;
                  break;
                }
                delay(1);
              }
            } else {
              while (currentPos < targetPos) {
                if (mode != MODE::HOMEING || !steppingEnabled) break;
                if (millis() - waitStart > BLOCKING_WAIT_TIMEOUT_MS) {
                  mode = MODE::ALARM;
                  bHomed = false;
                  break;
                }
                delay(1);
              }
            }

            stopStepping();

            // Abort if the mode changed (e.g. CMD_DISABLE / E-stop)
            if (mode != MODE::HOMEING) {
              break;
            }

            limitSwitchState = digitalRead(limiterPinNO);

            if (limitSwitchState != HIGH) {
              break;  // switch released
            }

            // Pull off a bit more on the next attempt
            targetPos = (HOME_DIRECTION == HIGH) ? currentPos - SAFE_DIST_IN_STEPS : currentPos + SAFE_DIST_IN_STEPS;
            delay(LIMIT_DEBOUNCE_MS);
          }

          // Abort if the mode changed during pull-off
          if (mode != MODE::HOMEING) {
            stopStepping();
            break;
          }

          // Switch never released — do not trust the reference point
          if (limitSwitchState == HIGH) {
            mode = MODE::ALARM;
            bHomed = false;
            stopStepping();
            break;
          }

          currentPos = MAX_POS;
          targetPos = (MIN_POS + MAX_POS) / 2;

          setStepFrequency(homeFreq);
          uint8_t centerDir = (targetPos > currentPos) ? HIGH : LOW;
          startStepping(centerDir);

          uint32_t centerStart = millis();
          while (targetPos != currentPos) {
            if (mode != MODE::HOMEING || !steppingEnabled) break;
            if (millis() - centerStart > BLOCKING_WAIT_TIMEOUT_MS) {
              mode = MODE::ALARM;
              bHomed = false;
              break;
            }
            delay(1);
          }

          // Abort if the mode changed
          if (mode != MODE::HOMEING) {
            stopStepping();
            break;
          }

          stopStepping();
          resetPID();
          mode = MODE::READY;
          bHomed = true;
          break;
        }

        digitalWrite(LED_PIN, (millis() % 500) > 250 ? HIGH : LOW);

        if (abs(currentPos) >= RANGE * 1.2)  // SWITCH NOT FOUND
        {
          mode = MODE::ALARM;
          bHomed = false;
          stopStepping();
          break;
        }

        if (!steppingEnabled) {
          if (mode != MODE::HOMEING) {
            stopStepping();
            break;
          }

          uint32_t homeFreq = delayToFreq(HOMEING_PULSE_DELAY);
          setStepFrequency(homeFreq);
          startStepping(HOME_DIRECTION);
        }
      }
      break;

    case MODE::PARKING:
      {
        stopStepping();
        targetPos = MIN_POS;

        // FIX: use the per-axis slow speed (master sets proportional speeds for
        // synchronized parking). Previously all axes parked at homing speed
        // regardless of remaining distance -> platform skew on a rigid mount.
        uint32_t parkFreq = delayToFreq(iSlowPulseDelay);
        setStepFrequency(parkFreq);

        uint8_t dir = (targetPos > currentPos) ? HIGH : LOW;
        startStepping(dir);

        uint32_t parkStart = millis();
        while (targetPos != currentPos) {
          if (mode == MODE::ALARM || !steppingEnabled) break;
          if (millis() - parkStart > BLOCKING_WAIT_TIMEOUT_MS) {
            mode = MODE::ALARM;
            bHomed = false;
            stopStepping();
            break;
          }
          delay(1);
        }
        if (mode == MODE::ALARM || targetPos != currentPos) {
          mode = MODE::ALARM;
          bHomed = false;
          stopStepping();
          break;
        }

        stopStepping();
        resetPID();
        hasPendingMove = false;
        mode = MODE::PARKED;
      }
      break;

    case MODE::UNPARKING:
      {
        int32_t centerPos = (MIN_POS + MAX_POS) / 2;
        targetPos = centerPos;

        // FIX: per-axis slow speed (see PARKING)
        uint32_t unparkFreq = delayToFreq(iSlowPulseDelay);
        setStepFrequency(unparkFreq);

        uint8_t dir = (targetPos > currentPos) ? HIGH : LOW;
        startStepping(dir);

        uint32_t unparkStart = millis();
        while (targetPos != currentPos) {
          if (mode == MODE::ALARM || !steppingEnabled) break;
          if (millis() - unparkStart > BLOCKING_WAIT_TIMEOUT_MS) {
            mode = MODE::ALARM;
            bHomed = false;
            stopStepping();
            break;
          }
          delay(1);
        }

        // Abort if mode changed during unparking
        if (mode != MODE::UNPARKING) {
          stopStepping();
          break;
        }

        stopStepping();
        resetPID();
        mode = MODE::READY;

        // Apply pending CMD_MOVE target if stored during unparking
        if (hasPendingMove) {
          targetPos = pendingMoveTarget;
          hasPendingMove = false;
          pendingMoveTarget = 0;
        }
      }
      break;

    case MODE::READY:
      {
        int32_t error = targetPos - currentPos;

        if (abs(error) > 2) {
          uint8_t dir = (error > 0) ? HIGH : LOW;
          uint32_t desiredFreqHz = 0;

          if (pidControlEnabled) {
            uint32_t now = millis();
            float freq = computePID(currentPos, targetPos, now);
            desiredFreqHz = (uint32_t)freq;
          } else {
            long dist = constrain(abs(error), 0, STEPS_CONTROL_DIST);
            uint32_t minFreq = delayToFreq(iSlowPulseDelay);
            uint32_t maxFreq = delayToFreq(iFastPulseDelay);
            desiredFreqHz = map(dist, 0, STEPS_CONTROL_DIST, minFreq, maxFreq);
          }

          uint32_t freqHz = ApplyFrequencyAccelLimit(desiredFreqHz);

          if (freqHz > 0) {
            setStepFrequency(freqHz);
            if (!steppingEnabled) {
              if (pidControlEnabled) resetPID();
              startStepping(dir);
            } else if (currentDir != dir) {
              stopStepping();
              delayMicroseconds(100);
              if (pidControlEnabled) resetPID();
              startStepping(dir);
            }
          } else {
            stopStepping();
          }
        } else {
          stopStepping();
          if (pidControlEnabled) {
            pid.integral *= 0.95f;
          }
        }
      }
      break;

    case MODE::PARKED:
      stopStepping();
      break;

    case MODE::ALARM:
      digitalWrite(LED_PIN, (millis() % 250) > 125 ? HIGH : LOW);
      stopStepping();
      break;

    case MODE::DISABLED:
      stopStepping();
      break;

    default:
      break;
  }
}
#endif
