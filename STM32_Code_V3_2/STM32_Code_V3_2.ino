// WARNING VIBE CODED REVISITED CODE BELOW
// AI USED: chat.z.ai GLM 5.4 / 5.3-FLASH
//
// 3DOF / 4-actuator Motion Controller (5 STM32F103C board version)
//
// V3: SimHub protocol via serial (PC <-> MASTER) and I2C (MASTER <-> up to 4 SLAVES).
// Requires the "STM32F1xx/GD32F1xx boards (Roger's core)" Arduino package
// (http://dan.drown.org/stm32duino/package_STM32duino_index.json),
// board "Generic STM32F103C series", CPU 72 MHz, Optimize Fast (-O1).
//
// 2026-12-07 Cleanup for a SFU1610 actuator (10 mm/rev), 8.0 revolutions
// (90 mm stop-to-stop), 1000 steps/rev. Main changes vs the previous V3:
//
// 1. Pulse engine reworked (STEP/DIR integrity):
//    - STEP pin and the position counter are written ONLY from the timer ISR.
//      A pulse that is already high is always completed and counted, even if a
//      stop was requested in between. Previously stopStepping()/startStepping()
//      forced the pin low and skipped the count, so the driver counted one step
//      more than the firmware on every stop/reversal that hit a pulse - the
//      error accumulated as drift on oscillating (racing) motion.
//    - DIR is changed only when no pulse is in flight, and the first pulse
//      after a DIR change waits DIR_SETUP_US; startStepping() is non-blocking
//      and returns false when it has to retry on the next loop pass.
// 2. Homing reworked into a non-blocking state machine:
//    - debounced limit switch (20 ms) - EMI glitches can no longer fake the
//      reference; the raw level is still used inside the ISR for an immediate
//      stop while moving toward the switch;
//    - the back-off from the switch is verified: if the switch does not release
//      within the timeout, ALARM is raised instead of silently keeping a bogus
//      reference;
//    - seek is bounded: RANGE + 1 mm and a timeout, so a missing switch can
//      push the actuator into the hard stop by no more than ~1 mm (was
//      RANGE * 1.2 = 16 mm on an 90 mm actuator);
//    - after the reference is found the axis reports STATE_HOME_REF_FOUND and
//      waits for the coordinated "go" (CMD_MOVE) from the master before
//      moving to center; without a coordinating master it falls back to
//      autonomous centering after HOME_WAIT_GO_MS.
// 3. Synchronized parking / unparking / homing centering for rigid platforms:
//    - CMD_PARK now carries the longest remaining travel (in steps) computed
//      by the MASTER from freshly read slave states; every slave runs the same
//      time-referenced S-profile (smooth cosine ramp) and all axes arrive at
//      the bottom simultaneously. Legacy payload (data == 1 from an old master)
//      falls back to the previous constant-speed park.
//    - unparking and homing centering use the same profile with identical
//      durations on all boards (same compiled constants), so they are
//      synchronized as well. Note: boards must run on their HSE crystal
//      (standard "Blue Pill" wiring) - HSI would drift up to 1% between boards.
// 4. Speed limits are derived, not assumed:
//    - MAX_STEP_FREQ_HZ = min(controller 16-bit-timer/ISR limit, driver max
//      step frequency, 1/(2 * driver min pulse width));
//    - the effective max speed = min(MAX_SPEED_MM_SEC, MAX_STEP_FREQ_HZ *
//      MM_PER_REV / STEPS_PER_REV); CMD_SET_SPEED and the PID clamp to it and
//      STATE.speedMMperSEC reports the real value (was initialized to 400
//      mm/s while the actual speed was 90 mm/s until CMD_SET_SPEED arrived);
//    - CMD_SET_SLOW_SPEED is clamped (no more division by zero on data = 0).
// 5. Fixes / robustness:
//    - PARKING abort no longer overwrites a mode just set via I2C with ALARM;
//    - a debounced limit switch while READY/PARKED (homed) raises ALARM -
//      that combination means the position reference is lost;
//    - homing reference now also works with HOME_DIRECTION == LOW
//      (previous code always assigned MAX_POS);
//    - dead code removed (accelStepCount, unused limiterPinNC kept for wiring
//      notes only), constants consolidated in one place.
//
// Slave config for THIS build: see ACTUATOR CONFIGURATION below (10 mm/rev,
// 1000 steps/rev, 9.0 revolutions = 90 mm, limit switch at the top of travel).
//
// Board roles: uncomment #define I2CMASTER to flash the MASTER board.
// Comment it to flash a SLAVE board and uncomment exactly one SLAVE_ADDR line.
// Flashing each board changes only those defines, nothing else.

// NOTE: stm32duino, Generic STM32F103C series, CPU 72 MHz, STLink upload, -O1
// https://www.stm32duino.com/
// Board manager URLs:
// http://dan.drown.org/stm32duino/package_STM32duino_index.json
// https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
//
// Download and install ST-Link Utility https://www.st.com/en/development-tools/stsw-link004.html

// #define DEBUG
// Boards: STM32F103C8T6, one master + up to 4 slaves

#define I2C_SDA PB7
#define I2C_SCL PB6
#include <Wire_slave.h>
#include <string.h>
#include <math.h>
#include <algorithm>

//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!! WARNING !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// 1. The ACTUATOR CONFIGURATION block inside the SLAVE section must match
//    your hardware: MM_PER_REV, STEPS_PER_REV, MAX_REVOLUTIONS (FULL travel
//    from mechanical stop to stop!), SAFE_DIST_MM, speeds, DRIVER_* limits.
// 2. The limit switch must trigger at (or within SAFE_DIST_MM below) the very
//    top of the mechanical travel, otherwise MIN_POS would end up beyond the
//    lower mechanical stop and parking would press into it.
// 3. LED_PIN: check your board (PC13 on "Blue Pill" / PB2 on USB TypeC versino).
//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

// comment line below "//#define I2CMASTER" to build a SLAVE
//#define I2CMASTER

#ifndef I2CMASTER
// Uncomment a single line with the desired address to flash a SLAVE device
//#define SLAVE_ADDR SLAVE_ADDR_FL
//#define SLAVE_ADDR SLAVE_ADDR_RL
//#define SLAVE_ADDR SLAVE_ADDR_RR
#define SLAVE_ADDR SLAVE_ADDR_FR
#endif
#define LED_PIN PB2 //PC13  // * Check your board. Some have PB2 or another (label near LED).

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

#define SERIAL_BAUD_RATE 115200

// override Serial Port buffer size
#define SERIAL_TX_BUFFER_SIZE 512
#define SERIAL_RX_BUFFER_SIZE 512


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
                       STATE_HOME_REF_FOUND = 1 << 2,  // homing reference captured, waiting for center "go"
};

enum PID_FLAGS : uint8_t {
  PID_NONE = 0,
  PID_ENABLED = 1,
  PID_MASTER_SYNC = 1 << 1,
  PID_DIAG_ENABLED = 1 << 2,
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

// ======================= MASTER BEHAVIOUR SWITCHES =======================
// Synchronized parking: on CMD_PARK the master reads fresh slave states,
// computes the longest remaining travel (steps) and sends it to every slave;
// all slaves then run the same time-based profile and arrive together.
#define SYNC_PARKING 1

// Coordinated homing: axes that are already homed are first parked
// synchronously (they start homing from the same position, so a rigid
// platform is not skewed during the seek), and after the seek all axes move
// to center together. Set to 0 for the legacy independent homing.
#define SYNC_HOME 1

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
bool RequestSlaveState(uint8_t addr, uint8_t* ptr, uint8_t len);
void readSlaveStates();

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

// Reads the states of all present slaves into st[] (blocking, ~2 ms per slave
// at 100 kHz). Failed reads are marked with MODE::UNKNOWN; the previous
// (possibly stale) content of st[t] is kept otherwise.
void readSlaveStates() {
  for (int t = 0; t < LINEAR_ACTUATORS; t++) {
    if (!RequestSlaveState(SLAVE_FIRST + t, (uint8_t*)&st[t], STATE_LEN))
      st[t].mode = MODE::UNKNOWN;
  }
}

// ===================== COORDINATED HOMING SEQUENCER =====================
// States: IDLE -> PREPARK (sync park of all selected homed axes) -> SEEK
// (axes search their switches; axes that found the reference wait) -> after
// every selected axis has the reference (or failed), the master sends the
// CMD_MOVE "go" to the waiting ones so they move to center together.
// While a sequence is active, motion commands from the PC are suppressed for
// the involved axes; any state-changing command cancels the sequence.
enum HomeSeqState : uint8_t { SEQ_IDLE, SEQ_PREPARK, SEQ_WAITREF, SEQ_CENTERING };
HomeSeqState homeSeq = SEQ_IDLE;
uint32_t homeSeqPhaseMs = 0;  // when the current phase started
uint32_t homeSeqPollMs = 0;   // last slave poll
uint32_t homeSeqMask = 0;     // bit t set = axis t participates

#define SEQ_POLL_MS 50
#define SEQ_PREPARK_TIMEOUT_MS 30000
#define SEQ_WAITREF_TIMEOUT_MS 45000
#define SEQ_CENTERING_TIMEOUT_MS 20000

void cancelHomeSeq() {
  homeSeq = SEQ_IDLE;
  homeSeqMask = 0;
}

// starts (or restarts) the coordinated homing sequence for the selected axes
void beginHomeSequence() {
  cancelHomeSeq();
  for (int t = 0; t < LINEAR_ACTUATORS; t++) {
    if (HAS_SLAVE(t)) homeSeqMask |= (1u << t);
  }
  if (homeSeqMask == 0) return;

  readSlaveStates();

  // Can we synchronize? Every involved axis must be homed and parked/idle.
  bool canSync = true;
  for (int t = 0; t < LINEAR_ACTUATORS; t++) {
    if (!(homeSeqMask & (1u << t))) continue;
    if (st[t].mode == MODE::UNKNOWN || !HAS_FLAG(st[t].flags, FLAGS::STATE_HOMED) ||
        (st[t].mode != MODE::READY && st[t].mode != MODE::PARKED && st[t].mode != MODE::DISABLED)) {
      canSync = false;
      break;
    }
  }

  if (canSync && SYNC_PARKING) {
    // Phase 1: park synchronously (CMD_PARK payload = longest remaining travel)
    int32_t refDist = 0;
    for (int t = 0; t < LINEAR_ACTUATORS; t++) {
      if (!(homeSeqMask & (1u << t))) continue;
      int32_t d = (st[t].mode == MODE::UNKNOWN) ? (st[t].max - st[t].min)
                                                : (st[t].currentpos - st[t].min);
      if (d < 0) d = 0;
      if (d > refDist) refDist = d;
    }
    for (int t = 0; t < LINEAR_ACTUATORS; t++) {
      if (homeSeqMask & (1u << t))
        TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_PARK, (uint32_t)refDist);
    }
    homeSeq = SEQ_PREPARK;
    homeSeqPhaseMs = millis();
  } else {
    // Phase 1 skipped: seek right away (first homing after power-up)
    for (int t = 0; t < LINEAR_ACTUATORS; t++) {
      if (homeSeqMask & (1u << t))
        TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_HOME, 0);
    }
    homeSeq = SEQ_WAITREF;
    homeSeqPhaseMs = millis();
  }
}

// sends the CMD_MOVE "go" to every selected axis that is waiting with a found
// reference; also called when the sequence has to give up on an axis
void releaseWaitingAxes() {
  for (int t = 0; t < LINEAR_ACTUATORS; t++) {
    if (!(homeSeqMask & (1u << t))) continue;
    if (!HAS_SLAVE(t)) continue;
    if (st[t].mode == MODE::HOMEING && HAS_FLAG(st[t].flags, FLAGS::STATE_HOME_REF_FOUND)) {
      int32_t center = ((int64_t)st[t].min + (int64_t)st[t].max) / 2;
      TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_MOVE, (uint32_t)center);
    }
  }
  // keep suppressing motion commands until every involved axis is READY:
  // otherwise a running CMD_MOVE stream would pull the axes out of the
  // synchronized centering one by one and skew a rigid platform
  homeSeq = SEQ_CENTERING;
  homeSeqPhaseMs = millis();
}

void serviceHomeSequence() {
  if (homeSeq == SEQ_IDLE) return;
  if (estopLatched) {  // E-stop takes priority over the sequence
    cancelHomeSeq();
    return;
  }
  uint32_t now = millis();
  if ((now - homeSeqPollMs) < SEQ_POLL_MS) return;
  homeSeqPollMs = now;

  readSlaveStates();

  if (homeSeq == SEQ_PREPARK) {
    bool allParked = true;
    bool anyAlarm = false;
    for (int t = 0; t < LINEAR_ACTUATORS; t++) {
      if (!(homeSeqMask & (1u << t)) || !HAS_SLAVE(t)) continue;
      if (st[t].mode == MODE::ALARM) { anyAlarm = true; continue; }
      if (st[t].mode != MODE::PARKED) allParked = false;
    }
    if (allParked || anyAlarm || ((now - homeSeqPhaseMs) > SEQ_PREPARK_TIMEOUT_MS)) {
      // start the seek; if an axis alarmed, it will ignore CMD_HOME (safe)
      for (int t = 0; t < LINEAR_ACTUATORS; t++) {
        if (homeSeqMask & (1u << t))
          TransmitCMD(SLAVE_FIRST + t, COMMAND::CMD_HOME, 0);
      }
      homeSeq = SEQ_WAITREF;
      homeSeqPhaseMs = millis();
    }
  } else if (homeSeq == SEQ_WAITREF) {
    bool allDone = true;
    for (int t = 0; t < LINEAR_ACTUATORS; t++) {
      if (!(homeSeqMask & (1u << t)) || !HAS_SLAVE(t)) continue;
      if (st[t].mode == MODE::READY) continue;                                   // already centered
      if (st[t].mode == MODE::ALARM || st[t].mode == MODE::UNKNOWN) continue;    // give up on it
      if (st[t].mode == MODE::HOMEING && HAS_FLAG(st[t].flags, FLAGS::STATE_HOME_REF_FOUND)) continue;
      allDone = false;
    }
    if (allDone || ((now - homeSeqPhaseMs) > SEQ_WAITREF_TIMEOUT_MS)) {
      releaseWaitingAxes();
    }
  } else if (homeSeq == SEQ_CENTERING) {
    bool allDone = true;
    for (int t = 0; t < LINEAR_ACTUATORS; t++) {
      if (!(homeSeqMask & (1u << t)) || !HAS_SLAVE(t)) continue;
      if (st[t].mode == MODE::READY || st[t].mode == MODE::ALARM || st[t].mode == MODE::UNKNOWN) continue;
      allDone = false;
    }
    if (allDone || ((now - homeSeqPhaseMs) > SEQ_CENTERING_TIMEOUT_MS)) {
      cancelHomeSeq();
    }
  }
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
    cancelHomeSeq();  // a latched E-stop aborts any homing coordination
  }

  serviceHomeSequence();

  if (Serial.available())
    serialEvent();

  if (_bDataPresent) {
    digitalWrite(LED_PIN, LOW);  // Turn LED on
    switch (pccmd.cmd) {
      case COMMAND::CMD_HOME:
        {
          if (estopLatched) {
            break;
          }
#if SYNC_HOME
          beginHomeSequence();
#else
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (pccmd.data[t] == 1)
              TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, 0);
          }
#endif
        }
        break;
      case COMMAND::CMD_ENABLE:
      case COMMAND::SET_ALARM:
      case COMMAND::CMD_DISABLE:
        {
          // While E-stop is latched, block all motion/state-changing commands.
          if (estopLatched) {
            break;
          }
          cancelHomeSeq();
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
          cancelHomeSeq();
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
#if SYNC_HOME
          if (homeSeq != SEQ_IDLE) {
            // do not poke axes that are homing: it would de-synchronize the
            // platform (the slaves would leave their waiting position)
            break;
          }
#endif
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
          cancelHomeSeq();
#if SYNC_PARKING
          // Fresh positions -> longest remaining travel -> every slave gets
          // the same reference and runs a time-based profile; all axes arrive
          // at the bottom together (no platform skew).
          readSlaveStates();
          int32_t refDist = 0;
          for (int t = 0; t < LINEAR_ACTUATORS; t++) {
            if (!(pccmd.data[t] == 1)) continue;
            if (st[t].mode == MODE::UNKNOWN || !HAS_FLAG(st[t].flags, FLAGS::STATE_HOMED)) continue;
            int32_t d = (st[t].mode == MODE::UNKNOWN) ? (st[t].max - st[t].min)
                                                      : (st[t].currentpos - st[t].min);
            if (d < 0) d = 0;
            if (d > refDist) refDist = d;
          }
          for (int t = 0; t < LINEAR_ACTUATORS; t++)
            TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, (uint32_t)refDist);
#else
          for (int t = 0; t < LINEAR_ACTUATORS; t++)
            TransmitCMD(SLAVE_FIRST + t, pccmd.cmd, pccmd.data[t]);
#endif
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
#if SYNC_HOME
            if (homeSeq != SEQ_IDLE && (homeSeqMask & (1u << t))) {
              continue;  // axis is homing; drop the motion command for it
            }
#endif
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
          readSlaveStates();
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

// ===================== ACTUATOR CONFIGURATION =====================
// Edit these values for your hardware. They define the whole coordinate
// system, speeds and limits of a SLAVE board.
//   MM_PER_REV      - ball screw lead in mm per motor revolution (SFU1610: 10)
//   STEPS_PER_REV   - step pulses per motor revolution (driver microstepping)
//   MAX_REVOLUTIONS - FULL mechanical travel from stop to stop, revolutions
//                     (9.0 * 10 mm = 90 mm). The limit switch must trigger at
//                     (or within SAFE_DIST_MM below) the top of this travel.
const float MM_PER_REV = 10.0f;       // SFU1610
const int32_t STEPS_PER_REV = 1000;   // steps per revolution
const float MAX_REVOLUTIONS = 9.0f;   // 90 mm from stop to stop

// Speeds in mm/s. The effective maximum is clamped to MAX_STEP_FREQ_HZ (see
// below): reportedSpeed = min(MAX_SPEED_MM_SEC, what the step rate allows).
#define MAX_SPEED_MM_SEC 400        // requested maximum (SimHub CMD_SET_SPEED cap)
#define DEFAULT_SPEED_MM_SEC 90     // used until the PC sends CMD_SET_SPEED
#define MIN_SPEED_MM_SEC 10         // homing seek / parking fleet speed / lower clamp
#define SLOW_SPEED_MM_SEC 10        // default "slow" speed (CMD_SET_SLOW_SPEED)

// Safety margin kept from the limit switch after homing; also the margin of
// the lower soft limit (MIN_POS) above the lower mechanical stop. If the
// switch triggers lower than the top of travel, increase SAFE_DIST_MM!
#define SAFE_DIST_MM 2.5f

// ---- Step-rate limits: the effective max speed is the smallest of these ----
#define CONTROLLER_MAX_STEP_FREQ_HZ 40000UL  // 16-bit timer @ 72 MHz + ISR load;
                                             // STEP pulse width = 1/(2*f) = 12.5 us
#define DRIVER_MAX_STEP_FREQ_HZ 40000UL      // max STEP input frequency of YOUR driver
#define DRIVER_MIN_PULSE_US 2.5f             // min STEP pulse width of YOUR driver

// Minimum continuous step frequency: 72 MHz / 65536 / 2 ~= 549 Hz.
#define MIN_STEP_FREQ_HZ 600UL

// Direction setup time between a DIR change and the first STEP pulse.
#define DIR_SETUP_US 20
// Limit switch debounce time (also the time to confirm "switch released").
#define LIMIT_DEBOUNCE_MS 20
// Wiring: NO switch between limiterPinNO and 3.3 V, pin pulled down
// (pressed = HIGH). For a fail-safe NC switch to GND with pull-up set 1.
#define LIMIT_SWITCH_NC 0
// After finding the switch reference, wait this long for the coordinated
// CMD_MOVE "go" from the master before centering autonomously.
#define HOME_WAIT_GO_MS 10000UL
// Acceleration limit in mm/s^2 (CMD_SET_ACCEL can change it at runtime).
#define DEFAULT_ACCEL_MM_SEC2 25000

#if LIMIT_SWITCH_NC
#define LIMIT_ACTIVE_LEVEL LOW
#define LIMIT_INIT_MODE INPUT_PULLUP
#else
#define LIMIT_ACTIVE_LEVEL HIGH
#define LIMIT_INIT_MODE INPUT_PULLDOWN
#endif

// ---------------------------- derived values ----------------------------
const float STEPS_PER_MM = (float)STEPS_PER_REV / MM_PER_REV;
#define STEPS_CONTROL_DIST (STEPS_PER_REV / 4)  // speed-map zone near the target (steps)

const int32_t RANGE = (int32_t)(MAX_REVOLUTIONS * (float)STEPS_PER_REV);
const int32_t SAFE_DIST_IN_STEPS = (int32_t)(SAFE_DIST_MM * STEPS_PER_MM + 0.5f);
const int32_t MIN_POS = SAFE_DIST_IN_STEPS;
const int32_t MAX_POS = RANGE - SAFE_DIST_IN_STEPS;
const int32_t CENTER_POS = (MIN_POS + MAX_POS) / 2;
const uint8_t HOME_DIRECTION = HIGH;  // increase coordinate = extend rod = raise cockpit

const uint32_t PULSE_FREQ_LIMIT_HZ = (uint32_t)(500000.0f / DRIVER_MIN_PULSE_US);  // 1/(2*f) >= min pulse
const uint32_t MAX_STEP_FREQ_HZ =
    ((CONTROLLER_MAX_STEP_FREQ_HZ < DRIVER_MAX_STEP_FREQ_HZ) ? CONTROLLER_MAX_STEP_FREQ_HZ : DRIVER_MAX_STEP_FREQ_HZ) <
            PULSE_FREQ_LIMIT_HZ
        ? ((CONTROLLER_MAX_STEP_FREQ_HZ < DRIVER_MAX_STEP_FREQ_HZ) ? CONTROLLER_MAX_STEP_FREQ_HZ : DRIVER_MAX_STEP_FREQ_HZ)
        : PULSE_FREQ_LIMIT_HZ;
const float MAX_SPEED_LIMIT_MM_SEC = (float)MAX_STEP_FREQ_HZ * MM_PER_REV / (float)STEPS_PER_REV;
const float EFFECTIVE_MAX_SPEED_MM_SEC =
    ((float)MAX_SPEED_MM_SEC < MAX_SPEED_LIMIT_MM_SEC) ? (float)MAX_SPEED_MM_SEC : MAX_SPEED_LIMIT_MM_SEC;

// ------------------------------ conversion ------------------------------
inline uint32_t speedToFreqHz(float mmPerSec) {
  if (mmPerSec <= 0.0f) return 0;
  return (uint32_t)((float)STEPS_PER_REV * mmPerSec / MM_PER_REV + 0.5f);
}
inline float freqToSpeedMmSec(uint32_t freqHz) {
  return (float)freqHz * MM_PER_REV / (float)STEPS_PER_REV;
}

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

// ------------------------------ slave pins ------------------------------
const uint32_t dirPin = PA4;
const uint32_t stepPin = PA5;

const uint32_t STEP_PIN_BIT = stepPin - PA0;
const uint32_t DIR_PIN_BIT = dirPin - PA0;
const uint32_t limiterPinNO = PA6;  // second (NC) switch input is not implemented;
                                    // see LIMIT_SWITCH_NC for NC wiring of this pin

// ------------------------------ slave state -----------------------------
volatile MODE mode;

volatile int32_t currentPos = 0;             // written by the timer ISR and by homing (reference)
volatile int32_t targetPos = CENTER_POS;     // written by loop code only
volatile uint8_t currentDir = LOW;           // written by startStepping (loop) and setup
volatile bool steppingEnabled = false;       // set by loop code, cleared also by the ISR
volatile bool stepPinState = false;          // STEP level; written ONLY by the timer ISR
volatile uint32_t currentFrequency = 0;
volatile uint8_t limitRaw = 0;               // 1 = pressed (raw, EXTI + polled)
volatile bool bHomed = false;
volatile bool homeRefFound = false;          // homing reference captured (reported via flag)
volatile int32_t accel = DEFAULT_ACCEL_MM_SEC2;
volatile int32_t maxAccelSteps = (int32_t)((float)DEFAULT_ACCEL_MM_SEC2 * STEPS_PER_MM);
float limitedFrequencyHz = 0.0f;             // frequency accel-limiter state (loop-context)
uint32_t frequencyLimiterLastMs = 0;

// requests set by the I2C ISR, consumed by loop()
volatile bool homeRequested = false;
volatile bool parkRequested = false;
volatile int32_t parkRefDistSteps = 0;  // CMD_PARK payload: longest fleet travel, 0/1 = legacy
volatile bool unparkRequested = false;
volatile int32_t pendingMoveTarget = 0;
volatile bool hasPendingMove = false;

// loop-context only
bool limitDebounced = false;      // debounced "switch pressed"
uint8_t limitLastRaw = 0;
uint32_t limitLastChangeMs = 0;
uint32_t dirChangedAtUs = 0;

// speed settings (clamped, reported to the PC in STATE.speedMMperSEC).
// Initialized to the default speed so the reported value always matches the
// engine until CMD_SET_SPEED / CMD_SET_SLOW_SPEED arrive.
uint16_t maxSpeedMMperSEC = DEFAULT_SPEED_MM_SEC;
uint32_t maxSpeedFreqHz = speedToFreqHz(DEFAULT_SPEED_MM_SEC);
uint16_t slowSpeedMMperSEC = SLOW_SPEED_MM_SEC;
uint32_t slowSpeedFreqHz = speedToFreqHz(SLOW_SPEED_MM_SEC);

// ==================== TIMER-BASED STEP GENERATION ====================
HardwareTimer stepTimer(2);  // Timer 2, Roger Clark core

inline void stepPinHigh() { GPIOA->regs->BSRR = (1u << STEP_PIN_BIT); }
inline void stepPinLow() { GPIOA->regs->BSRR = (1u << (STEP_PIN_BIT + 16)); }

// The ISR is the ONLY writer of the STEP pin and of currentPos.
// Every emitted pulse is completed and counted: if a stop or a mode change
// happens while the pin is high, the pulse is finished first, so the number
// of pulses the driver sees always equals the number of counted steps.
void timerISR() {
  if (stepPinState) {
    // finish the pulse started on the previous tick; the driver has already
    // seen its rising edge, so the step must be counted in any case
    stepPinLow();
    stepPinState = false;
    if (currentDir == HIGH)
      currentPos++;
    else
      currentPos--;
    return;
  }

  if (!steppingEnabled) return;

  if (currentPos == targetPos) {
    steppingEnabled = false;
    return;
  }

  if (limitRaw && currentDir == HOME_DIRECTION) {
    // pressing the switch while moving toward it: stop immediately
    steppingEnabled = false;
    return;
  }

  stepPinHigh();
  stepPinState = true;
}

void initStepTimer() {
  stepTimer.pause();
  // Prescaler 1 => Timer Clock = 72MHz
  stepTimer.setPrescaleFactor(1);
  // Safe default overflow (~1100 Hz timer -> ~550 Hz step rate)
  stepTimer.setOverflow(65535);
  stepTimer.setMode(TIMER_CH1, TIMER_OUTPUT_COMPARE);
  stepTimer.attachInterrupt(TIMER_CH1, timerISR);
  stepTimer.refresh();
  stepTimer.resume();
}

void setStepFrequency(uint32_t freqHz) {
  if (freqHz < MIN_STEP_FREQ_HZ) freqHz = MIN_STEP_FREQ_HZ;
  if (freqHz > MAX_STEP_FREQ_HZ) freqHz = MAX_STEP_FREQ_HZ;
  currentFrequency = freqHz;

  // The ISR toggles the pin, so the timer runs at twice the step rate.
  uint32_t timerFreq = freqHz * 2;
  uint32_t ticks = F_CPU / timerFreq;
  if (ticks > 65535) ticks = 65535;
  if (ticks < 2) ticks = 2;
  stepTimer.setOverflow((uint16_t)(ticks - 1));
}

// Non-blocking start: returns false when it must be retried on the next loop
// pass (a pulse is still being completed, or the DIR setup time has not
// elapsed yet). The loop code calls it every pass until it returns true.
bool startStepping(uint8_t dir) {
  if (stepPinState) return false;  // ISR is completing a pulse

  uint32_t now = micros();
  if (currentDir != dir) {
    if (dir == HIGH)
      GPIOA->regs->BSRR = (1u << DIR_PIN_BIT);
    else
      GPIOA->regs->BSRR = (1u << (DIR_PIN_BIT + 16));
    currentDir = dir;
    dirChangedAtUs = now;
    return false;  // let the driver latch the new direction first
  }
  if (now - dirChangedAtUs < DIR_SETUP_US) return false;

  steppingEnabled = true;
  return true;
}

// Requests a stop. The ISR finishes any pulse in flight and leaves the pin
// low, so no pulse is ever truncated (and none is lost in the count).
void stopStepping() {
  steppingEnabled = false;
  limitedFrequencyHz = 0.0f;
  frequencyLimiterLastMs = millis();
}

// ======================== LIMIT SWITCH INPUT ========================
void OnLimitSwitch() {
  limitRaw = (digitalRead(limiterPinNO) == LIMIT_ACTIVE_LEVEL) ? 1 : 0;
}

// Called every loop pass (~0.1 ms): refreshes the raw level (for the ISR and
// the flag) and the debounced level (for homing and the reference checks).
void pollLimitSwitch() {
  limitRaw = (digitalRead(limiterPinNO) == LIMIT_ACTIVE_LEVEL) ? 1 : 0;
  uint32_t now = millis();
  if (limitRaw != limitLastRaw) {
    limitLastRaw = limitRaw;
    limitLastChangeMs = now;
  }
  bool pressed = (limitRaw != 0);
  if (pressed != limitDebounced && (now - limitLastChangeMs) >= LIMIT_DEBOUNCE_MS) {
    limitDebounced = pressed;
  }
}

// ===================== SYNCHRONIZED MOVE PROFILE =====================
// All axes follow the same position-vs-time curve: pos(t) = start + dist *
// s(t/T). With sCurve the shape is a cosine ramp (zero velocity and
// acceleration at both ends, peak speed = PI/2 * average). T is derived from
// a fleet-wide reference distance, so every axis arrives at the same moment.
struct MoveProfile {
  bool active;
  bool sCurve;
  int32_t startPos;
  int32_t endPos;
  uint32_t startMs;
  uint32_t durationMs;
} prof;

// refDistSteps > 0: duration = refDist / cruiseFreq (the fleet duration).
// refDistSteps == 0: duration from this axis' own distance (constant speed).
// Returns true when no motion was needed (already at endPos).
bool beginProfileMove(int32_t endPos, int32_t refDistSteps, uint32_t cruiseFreqHz, bool sCurve) {
  int32_t dist = endPos - currentPos;
  if (dist == 0) {
    prof.active = false;
    return true;
  }
  int32_t absDist = (dist < 0) ? -dist : dist;
  uint64_t travelForTime = (refDistSteps > 0) ? (uint64_t)refDistSteps : (uint64_t)absDist;
  uint32_t durationMs = (uint32_t)(travelForTime * 1000ULL / (cruiseFreqHz ? cruiseFreqHz : 1));
  if (durationMs == 0) durationMs = 1;

  prof.active = true;
  prof.sCurve = sCurve;
  prof.startPos = currentPos;
  prof.endPos = endPos;
  prof.startMs = millis();
  prof.durationMs = durationMs;

  if (sCurve) {
    // peak of the cosine profile = PI/2 * average; add headroom so the step
    // engine can always keep up with the setpoint
    uint32_t avgFreq = (uint32_t)((uint64_t)absDist * 1000ULL / durationMs);
    uint32_t peakFreq = (uint32_t)((float)avgFreq * 1.5708f * 1.3f) + 1;
    if (peakFreq < MIN_STEP_FREQ_HZ) peakFreq = MIN_STEP_FREQ_HZ;
    if (peakFreq > MAX_STEP_FREQ_HZ) peakFreq = MAX_STEP_FREQ_HZ;
    setStepFrequency(peakFreq);
  } else {
    setStepFrequency(cruiseFreqHz);
  }
  return false;
}

// Drives targetPos along the profile and starts/steps the engine.
// Returns true when the profile has finished and the position is reached.
bool serviceProfile() {
  if (!prof.active) return true;

  uint32_t elapsed = millis() - prof.startMs;
  float tau = (prof.durationMs == 0) ? 1.0f : (float)elapsed / (float)prof.durationMs;
  if (tau > 1.0f) tau = 1.0f;
  float s = prof.sCurve ? (0.5f * (1.0f - cosf(PI * tau))) : tau;
  float fpos = (float)(prof.endPos - prof.startPos) * s;
  targetPos = prof.startPos + (int32_t)(fpos + ((fpos >= 0.0f) ? 0.5f : -0.5f));

  int32_t err = targetPos - currentPos;
  if (err != 0 && !steppingEnabled) {
    startStepping((err > 0) ? HIGH : LOW);  // may return false and retry next pass
  }

  if (tau >= 1.0f && currentPos == targetPos) {
    prof.active = false;
    return true;
  }
  return false;
}

// ======================== PID MOTION SHAPING ========================
// Optional "shaping" PID (no encoder): shapes step/dir commands before the
// servo drive; the servo's own loop corrects any position error.
// NOTE: Ki MUST stay 0 (the servo speed loop already integrates).
struct PIDController {
  float Kp = 1.5f;
  float Ki = 0.0f;
  float Kd = 0.02f;
  float Ks = 0.50f;

  float integralLimit = 400.0f;
  float maxFreq = (float)speedToFreqHz(DEFAULT_SPEED_MM_SEC);
  float minFreq = 100.0f;

  float integral = 0.0f;
  float prevError = 0.0f;
  float derivativeFilter = 0.0f;

  uint32_t lastUpdateTime = 0;
} pid;

volatile bool pidControlEnabled = false;
float pidBlend = 0.35f;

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
  if (freq > (float)MAX_STEP_FREQ_HZ) freq = (float)MAX_STEP_FREQ_HZ;
  return freq;
}

void resetPID() {
  pid.integral = 0.0f;
  pid.prevError = (float)(targetPos - currentPos);
  pid.derivativeFilter = 0.0f;
  pid.lastUpdateTime = millis();
}

// Limits the commanded frequency change to maxAccelSteps (steps/s^2).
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
  if (limitedFrequencyHz > (float)MAX_STEP_FREQ_HZ) limitedFrequencyHz = (float)MAX_STEP_FREQ_HZ;
  return (uint32_t)(limitedFrequencyHz + 0.5f);
}

// ============================ HOMING ============================
enum HomingPhase : uint8_t { HOME_IDLE, HOME_SEEK, HOME_BACKOFF, HOME_CLEAR, HOME_WAIT, HOME_CENTER };
HomingPhase homePhase = HOME_IDLE;
uint32_t homePhaseMs = 0;
int32_t homeBackoffTarget = 0;
int32_t homeCenterTarget = 0;
uint32_t homeFreqHz = speedToFreqHz(MIN_SPEED_MM_SEC);  // homing seek/back-off/center speed

// Seek bound: from an unknown start position the switch is at most a full
// travel away (MAX_REVOLUTIONS must equal the stop-to-stop travel). A missing
// or failed switch can therefore push the actuator into the hard stop by no
// more than HOME_SEEK_MARGIN_MM before the alarm stops it.
#define HOME_SEEK_MARGIN_MM 1.0f
const int32_t HOME_SEEK_LIMIT_STEPS = RANGE + (int32_t)(HOME_SEEK_MARGIN_MM * STEPS_PER_MM + 0.5f);
const uint32_t HOME_SEEK_TIMEOUT_MS =
    (uint32_t)(((float)HOME_SEEK_LIMIT_STEPS / (float)homeFreqHz) * 1000.0f * 1.5f) + 1000UL;
const uint32_t HOME_BACKOFF_TIMEOUT_MS =
    (uint32_t)(((float)SAFE_DIST_IN_STEPS / (float)homeFreqHz) * 1000.0f * 3.0f) + 500UL;
const uint32_t HOME_CLEAR_TIMEOUT_MS = 1000UL;
const uint32_t HOME_CENTER_TIMEOUT_MS =
    (uint32_t)(((float)RANGE / (float)homeFreqHz) * 1000.0f * 2.0f) + 2000UL;

void raiseAlarm() {
  stopStepping();
  bHomed = false;
  homeRefFound = false;
  homePhase = HOME_IDLE;
  prof.active = false;
  homeRequested = false;
  parkRequested = false;
  unparkRequested = false;
  hasPendingMove = false;
  pendingMoveTarget = 0;
  resetPID();
  mode = MODE::ALARM;
}

// Called from loop() (never from the I2C ISR): a pulse may still be in
// flight, in that case the request is kept and retried on the next pass.
void startHoming() {
  if (stepPinState) return;
  stopStepping();
  homeRequested = false;
  bHomed = false;
  homeRefFound = false;
  hasPendingMove = false;
  pendingMoveTarget = 0;
  currentPos = 0;
  // seek target beyond the mechanical range: the switch (checked in the ISR
  // and in this state machine) must stop the seek, or the seek limit does
  targetPos = (HOME_DIRECTION == HIGH) ? (HOME_SEEK_LIMIT_STEPS + 1) : -(HOME_SEEK_LIMIT_STEPS + 1);
  setStepFrequency(homeFreqHz);
  homePhase = HOME_SEEK;
  homePhaseMs = millis();
  mode = MODE::HOMEING;
  resetPID();
}

void serviceHoming() {
  uint32_t now = millis();
  switch (homePhase) {
    case HOME_SEEK: {
      if (currentPos > HOME_SEEK_LIMIT_STEPS || currentPos < -HOME_SEEK_LIMIT_STEPS ||
          (now - homePhaseMs) > HOME_SEEK_TIMEOUT_MS) {
        // switch not found (missing / miswired / wrong MAX_REVOLUTIONS)
        raiseAlarm();
        break;
      }
      if (limitDebounced) {
        // confirmed on the switch: stop and back off
        stopStepping();
        homeBackoffTarget = (HOME_DIRECTION == HIGH) ? currentPos - SAFE_DIST_IN_STEPS
                                                     : currentPos + SAFE_DIST_IN_STEPS;
        homePhase = HOME_BACKOFF;
        homePhaseMs = now;
        break;
      }
      if (!steppingEnabled) {
        setStepFrequency(homeFreqHz);
        startStepping(HOME_DIRECTION);  // retries next pass while DIR setup / pulse pending
      }
      break;
    }

    case HOME_BACKOFF: {
      targetPos = homeBackoffTarget;
      int32_t err = targetPos - currentPos;
      if (err != 0 && !steppingEnabled) {
        startStepping((err > 0) ? HIGH : LOW);
      }
      if (currentPos == targetPos) {
        stopStepping();
        homePhase = HOME_CLEAR;
        homePhaseMs = now;
        break;
      }
      if ((now - homePhaseMs) > HOME_BACKOFF_TIMEOUT_MS) {
        raiseAlarm();
      }
      break;
    }

    case HOME_CLEAR: {
      // The switch must have released; only then is the reference valid.
      // (A stuck switch / broken wiring would otherwise fake the position.)
      if (!limitDebounced) {
        if (!stepPinState) {  // no pulse in flight: safe to set the reference
          currentPos = (HOME_DIRECTION == HIGH) ? MAX_POS : MIN_POS;
          homeRefFound = true;
          homeCenterTarget = CENTER_POS;
          homePhase = HOME_WAIT;
          homePhaseMs = now;
        }
        break;
      }
      if ((now - homePhaseMs) > HOME_CLEAR_TIMEOUT_MS) {
        raiseAlarm();  // switch does not release within the back-off margin
      }
      break;
    }

    case HOME_WAIT: {
      // hold the retreat position; move to center on the coordinated "go"
      // (CMD_MOVE from the master) or after the fallback timeout
      if (hasPendingMove) {
        homeCenterTarget = pendingMoveTarget;
        hasPendingMove = false;
        pendingMoveTarget = 0;
      } else if ((now - homePhaseMs) > HOME_WAIT_GO_MS) {
        homeCenterTarget = CENTER_POS;
      } else {
        break;
      }
      int32_t d = homeCenterTarget - MAX_POS;
      if (d < 0) d = -d;
      // same duration on every board (same compiled constants) => axes that
      // start together arrive together
      beginProfileMove(homeCenterTarget, d, homeFreqHz, true);
      homePhase = HOME_CENTER;
      homePhaseMs = now;
      break;
    }

    case HOME_CENTER: {
      if (serviceProfile()) {
        stopStepping();
        resetPID();
        bHomed = true;
        homeRefFound = false;
        homePhase = HOME_IDLE;
        mode = MODE::READY;
        break;
      }
      if ((now - homePhaseMs) > HOME_CENTER_TIMEOUT_MS) {
        raiseAlarm();
      }
      break;
    }

    default:
      homePhase = HOME_IDLE;
      break;
  }
}

// ==================== PARKING / UNPARKING ====================
void startParking() {
  if (stepPinState) return;  // retry on the next pass
  stopStepping();
  parkRequested = false;
  prof.active = false;
  homePhase = HOME_IDLE;
  hasPendingMove = false;
  pendingMoveTarget = 0;
  resetPID();
  mode = MODE::PARKING;
}

void serviceParking() {
  if (!prof.active) {
    // refDistSteps from the master (longest fleet travel) synchronizes the
    // axes; 0 or the legacy payload (1) => own-distance constant-speed move
    int32_t ref = parkRefDistSteps;
    if (ref <= 1) ref = 0;
    if (beginProfileMove(MIN_POS, ref, speedToFreqHz(MIN_SPEED_MM_SEC), (ref > 0))) {
      // already at MIN_POS
      stopStepping();
      resetPID();
      mode = MODE::PARKED;
    }
    return;
  }
  if (serviceProfile()) {
    stopStepping();
    resetPID();
    hasPendingMove = false;
    pendingMoveTarget = 0;
    mode = MODE::PARKED;
  }
}

void startUnparking() {
  unparkRequested = false;
  prof.active = false;
  resetPID();
  mode = MODE::UNPARKING;
  // every board computes the same duration from the same constants, so axes
  // that were parked together also leave together
  beginProfileMove(CENTER_POS, CENTER_POS - MIN_POS, speedToFreqHz(MIN_SPEED_MM_SEC), true);
}

void serviceUnparking() {
  if (serviceProfile()) {
    stopStepping();
    resetPID();
    mode = MODE::READY;
    if (hasPendingMove) {
      targetPos = pendingMoveTarget;
      hasPendingMove = false;
      pendingMoveTarget = 0;
    }
  }
}

// ============================== READY ==============================
void serviceReady() {
  if (hasPendingMove) {
    targetPos = pendingMoveTarget;
    hasPendingMove = false;
    pendingMoveTarget = 0;
  }

  int32_t error = targetPos - currentPos;

  if (abs(error) > 2) {
    uint8_t dir = (error > 0) ? HIGH : LOW;
    uint32_t desiredFreqHz = 0;

    if (pidControlEnabled) {
      desiredFreqHz = (uint32_t)computePID(currentPos, targetPos, millis());
    } else {
      long dist = constrain(abs(error), 0L, (long)STEPS_CONTROL_DIST);
      desiredFreqHz = map(dist, 0L, (long)STEPS_CONTROL_DIST, (long)slowSpeedFreqHz, (long)maxSpeedFreqHz);
    }

    uint32_t freqHz = ApplyFrequencyAccelLimit(desiredFreqHz);

    if (freqHz > 0) {
      setStepFrequency(freqHz);
      if (!steppingEnabled) {
        if (pidControlEnabled) resetPID();
        startStepping(dir);  // may defer (pulse in flight / DIR setup); retried next pass
      } else if (currentDir != dir) {
        stopStepping();
        if (pidControlEnabled) resetPID();
        startStepping(dir);  // deferred reversal, no pulse is truncated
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

// ======================= I2C SLAVE INTERFACE =======================
// Runs in the I2C interrupt context (highest priority in the core): never
// wait here, never touch the STEP pin or currentPos directly - only set
// request flags; loop() applies them safely between step pulses.
void receiveEvent(int size) {
  uint8_t cmd;
  uint32_t data;
  if (!(size >= 5 && Wire.readBytes(&cmd, 1) == 1 && Wire.readBytes((uint8_t*)&data, sizeof(uint32_t)) == sizeof(uint32_t))) {
    return;
  }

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
        homeRequested = true;
      }
      break;

    case COMMAND::CMD_PARK:
      if (bHomed && mode != MODE::HOMEING) {
        // payload: longest remaining travel of the fleet (steps), computed by
        // the master for synchronized parking. Legacy masters send 1
        // (ignored below => old constant-speed behaviour); 0 = already parked.
        if (data == 1)
          parkRefDistSteps = 0;
        else
          parkRefDistSteps = ((int32_t)data > RANGE) ? RANGE : (int32_t)data;
        parkRequested = true;
      }
      break;

    case COMMAND::CMD_MOVE: {
      int32_t tgt = clamp((int32_t)data, (int32_t)MIN_POS, (int32_t)MAX_POS);
      if (mode == MODE::HOMEING && homeRefFound) {
        // homing "go": move from the switch area to the requested position
        pendingMoveTarget = tgt;
        hasPendingMove = true;
        break;
      }
      if (!bHomed) {
        break;
      }
      if (mode == MODE::READY || mode == MODE::PARKED || mode == MODE::UNPARKING) {
        pendingMoveTarget = tgt;
        hasPendingMove = true;
        if (mode == MODE::PARKED) {
          unparkRequested = true;
        }
      }
      // HOMEING (seek/back-off/clear), PARKING, DISABLED: ignored
      break;
    }

    case COMMAND::CMD_CLEAR_ALARM:
    case COMMAND::CMD_ENABLE:
      stopStepping();
      homeRequested = false;
      parkRequested = false;
      unparkRequested = false;
      hasPendingMove = false;
      pendingMoveTarget = 0;
      homePhase = HOME_IDLE;
      prof.active = false;
      homeRefFound = false;
      resetPID();
      if (bHomed)
        mode = MODE::READY;
      else
        mode = MODE::CONNECTED;
      break;

    case COMMAND::CMD_DISABLE:
      stopStepping();
      homeRequested = false;
      parkRequested = false;
      unparkRequested = false;
      hasPendingMove = false;
      pendingMoveTarget = 0;
      homePhase = HOME_IDLE;
      prof.active = false;
      homeRefFound = false;
      mode = MODE::DISABLED;
      break;

    case COMMAND::CMD_SET_SPEED: {
      int32_t v = (int32_t)data;
      if (v < MIN_SPEED_MM_SEC) v = MIN_SPEED_MM_SEC;
      if (v > (int32_t)EFFECTIVE_MAX_SPEED_MM_SEC) v = (int32_t)EFFECTIVE_MAX_SPEED_MM_SEC;
      maxSpeedMMperSEC = (uint16_t)v;
      maxSpeedFreqHz = speedToFreqHz((float)v);
      pid.maxFreq = (float)maxSpeedFreqHz;
      break;
    }

    case COMMAND::CMD_SET_SLOW_SPEED: {
      int32_t v = (int32_t)data;
      if (v < MIN_SPEED_MM_SEC) v = MIN_SPEED_MM_SEC;
      if (v > (int32_t)maxSpeedMMperSEC) v = (int32_t)maxSpeedMMperSEC;
      slowSpeedMMperSEC = (uint16_t)v;
      slowSpeedFreqHz = speedToFreqHz((float)v);
      break;
    }

    case COMMAND::CMD_SET_ACCEL:
      accel = data;
      maxAccelSteps = (int32_t)((float)accel * STEPS_PER_MM);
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
      raiseAlarm();
      break;
  }
}

void requestEvent() {
  if (mode == MODE::UNKNOWN)
    mode = MODE::CONNECTED;
  FLAGS f = FLAGS::NONE;
  if (limitRaw) SET_FLAG(f, FLAGS::STATE_ON_LIMIT_SWITCH);
  if (bHomed) SET_FLAG(f, FLAGS::STATE_HOMED);
  if (mode == MODE::HOMEING && homeRefFound) SET_FLAG(f, FLAGS::STATE_HOME_REF_FOUND);
  STATE state = { mode, f, maxSpeedMMperSEC, currentPos, targetPos, MIN_POS, MAX_POS };
  Wire.write((uint8_t*)&state, STATE_LEN);
}

// ============================ INITIALIZATION ============================
void setup() {
  allPinsPulldown();

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(limiterPinNO, LIMIT_INIT_MODE);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin, LOW);

  targetPos = CENTER_POS;

  limitRaw = (digitalRead(limiterPinNO) == LIMIT_ACTIVE_LEVEL) ? 1 : 0;
  limitLastRaw = limitRaw;
  limitDebounced = (limitRaw != 0);

  attachInterrupt(limiterPinNO, OnLimitSwitch, CHANGE);

  initStepTimer();
  resetPID();

  Wire.begin(SLAVE_ADDR);
  Wire.onReceive(receiveEvent);
  Wire.onRequest(requestEvent);

  mode = MODE::UNKNOWN;
  currentPos = 0;
}

// ============================== MAIN LOOP ==============================
void loop() {
  pollLimitSwitch();
  digitalWrite(LED_PIN, limitRaw ? LOW : HIGH);  // LED lights while the switch is pressed

  // apply pending requests (set by the I2C ISR) between step pulses
  if (homeRequested && mode != MODE::HOMEING) startHoming();
  if (parkRequested && bHomed && mode != MODE::HOMEING && mode != MODE::PARKING) startParking();
  if (unparkRequested && bHomed && mode == MODE::PARKED) startUnparking();

  switch (mode) {
    case MODE::HOMEING:
      serviceHoming();
      break;

    case MODE::PARKING:
      serviceParking();
      break;

    case MODE::UNPARKING:
      serviceUnparking();
      break;

    case MODE::READY:
      serviceReady();
      break;

    case MODE::PARKED:
    case MODE::DISABLED:
      stopStepping();
      break;

    case MODE::ALARM:
      digitalWrite(LED_PIN, (millis() % 250) > 125 ? HIGH : LOW);
      stopStepping();
      break;

    default:
      break;
  }

  // A debounced limit switch while holding a position reference means the
  // reference is wrong (lost steps / wrong SAFE_DIST / wiring) - fail safe.
  if (bHomed && limitDebounced && (mode == MODE::READY || mode == MODE::PARKED)) {
    raiseAlarm();
  }
}
#endif
