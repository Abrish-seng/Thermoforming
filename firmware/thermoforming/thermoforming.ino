// THERMOFORMING MACHINE CONTROLLER - Arduino Mega 2560
// Modes: PRODUCTION (real limit switches) and DRY RUN (timed simulated travel)
//
// Serial protocol, 9600 baud, one command per line ('\n'):
//   HMI -> Mega : MODE,DRYRUN | MODE,PRODUCTION | START | STOP | ESTOP | STATUS
//                 COUNTRESET | POTMODE | HMIMODE
//                 CFG,<forming s>,<cooling s>,<target pieces>,<pieces per cycle>
//   Mega -> HMI : S,<state>,<outputMask>,<tempReady>,<faultCode>      every 200 ms
//                 P,<cycles>,<target>,<pcs/cycle>,<total>,<forming s>,<cooling s>
//                 E,BOOT | E,CYCLE | E,TARGET | E,FAULT,<code> | E,MODE,... | E,ERR,...
//
// SAFETY:
//   Test first with heater, actuator and motor power disconnected.
//   A hardware E-STOP must remove hazardous power on its own; this code only monitors it.

#include <EEPROM.h>

// ---------------- Pins ----------------
const byte START_BTN = 22;
const byte STOP_BTN = 23;
const byte ESTOP_MONITOR = 24;

const byte CLAMP_CLOSED_LIMIT = 26;
const byte CLAMP_OPEN_LIMIT = 27;
const byte HEATER_IN_LIMIT = 28;
const byte HEATER_OUT_LIMIT = 29;
const byte MOLD_DOWN_LIMIT = 30;
const byte MOLD_UP_LIMIT = 31;
const byte TEMP_READY_SIGNAL = 32;
const byte RELEASE_LIMIT = 33;
const byte ROLLER_LIMIT = 34;
const byte PLUG_UP_LIMIT = 35;
const byte PLUG_DOWN_LIMIT = 36;
const byte TIME_POT = A1;

const byte CLAMP_SOL = 40;
const byte HEATER_MOVE_IN = 41;
const byte HEATER_MOVE_OUT = 42;
const byte MOLD_DOWN_SOL = 43;
const byte MOLD_UP_SOL = 44;
const byte VACUUM_PUMP = 45;
const byte VACUUM_SOL = 46;
const byte RELEASE_SOL = 47;
const byte ALARM_BUZZER = 48;
const byte PLUG_SOL = 49;
const byte ROLLER_MOTOR = 50;

// RELAY BOARD POLARITY
// false = active LOW board (relay turns ON when the pin goes LOW) - this machine.
const bool RELAY_ACTIVE_HIGH = false;

// E-STOP MONITOR (pin 24, INPUT_PULLUP)
// LOW  = tripped when the E-STOP is Normally Open to GND (pressed = LOW).
// HIGH = tripped when wired Normally Closed to GND (open circuit = stop).
const byte ESTOP_TRIPPED_LEVEL = LOW;

// BENCH TESTING ONLY: false ignores the E-STOP input on pin 24.
// Set to true before heater, motor or solenoid power is connected.
// The HMI E-STOP button works either way.
const bool ESTOP_MONITOR_ENABLED = false;

const bool TEMP_READY_ACTIVE_HIGH = true;

const byte RELAY_ON = RELAY_ACTIVE_HIGH ? HIGH : LOW;
const byte RELAY_OFF = RELAY_ACTIVE_HIGH ? LOW : HIGH;

// ---------------- Timing ----------------
const unsigned long SERIAL_BAUD = 9600;

const unsigned long CLAMP_TRAVEL_MS = 900;
const unsigned long HEATER_TRAVEL_MS = 1200;
const unsigned long MOLD_TRAVEL_MS = 1200;
const unsigned long PLUG_TRAVEL_MS = 900;
const unsigned long ROLLER_TRAVEL_MS = 900;

const unsigned long SOAK_TIME = 5000;
const unsigned long MOVE_TIMEOUT = 5000;
const unsigned long PLUG_TIMEOUT = 10000;
const unsigned long HEAT_TIMEOUT = 300000;
const unsigned long RELEASE_TIME = 1000;
const unsigned long HEATER_SETTLE = 1000;
const unsigned long DEFAULT_COOL = 5000;
const unsigned long DONE_DWELL = 300;
const unsigned long DEBOUNCE_MS = 20;
const unsigned long STATUS_PERIOD = 200;

// ---------------- Production data ----------------
unsigned long formingTime = 10000;
unsigned long coolingTime = DEFAULT_COOL;

bool hmiTimes = true;
bool potMode = false;

uint16_t targetPieces = 0;
uint16_t piecesPerCycle = 6;

uint32_t completedCycles = 0;
uint32_t completedPieces = 0;

// ---------------- States ----------------
const byte ST_HOME = 0;
const byte ST_CLAMP_SHEET = 1;
const byte ST_HEATER_POSITION = 2;
const byte ST_HEATING = 3;
const byte ST_HEATER_RETRACT = 4;
const byte ST_MOLD_UP = 5;
const byte ST_MOLD_UP_CONFIRM = 6;
const byte ST_VACUUM_ON = 7;
const byte ST_FORMING = 8;
const byte ST_VACUUM_OFF = 9;
const byte ST_COOLING = 10;
const byte ST_MOLD_DOWN = 11;
const byte ST_RELEASE = 12;
const byte ST_PULLING = 13;
const byte ST_CYCLE_DONE = 14;
const byte ST_READY = 15;
const byte ST_FAULT = 16;
const byte ST_POWER_RECOVERY = 17;
const byte ST_PLUG_DOWN = 18;
const byte ST_PLUG_UP = 19;

// ---------------- Fault codes ----------------
const byte F_NONE = 0;
const byte F_ESTOP = 1;
const byte F_CLAMP = 2;
const byte F_HEATER_IN = 3;
const byte F_HEAT_TIMEOUT = 4;
const byte F_HEATER_OUT = 5;
const byte F_MOLD_UP = 6;
const byte F_MOLD_UP_LOST = 7;
const byte F_MOLD_DOWN = 8;
const byte F_ROLLER = 9;
const byte F_POWER = 10;
const byte F_HMI_ESTOP = 11;
const byte F_PLUG_DOWN = 12;
const byte F_PLUG_UP = 13;
const byte F_PLUG_NOT_UP = 14;

// ---------------- Machine mode ----------------
enum Mode : byte { MODE_PRODUCTION = 0, MODE_DRYRUN = 1 };
Mode machineMode = MODE_PRODUCTION;

byte state = ST_HOME;
byte faultCode = F_NONE;

unsigned long stateStart = 0;
unsigned long soakStart = 0;
unsigned long settleStart = 0;

bool soaking = false;
bool settling = false;

// ---------------- Inputs ----------------
#define N_IN 14

enum {
  IN_START, IN_STOP, IN_ESTOP, IN_CLAMP_CLOSED, IN_CLAMP_OPEN, IN_HEATER_IN,
  IN_HEATER_OUT, IN_MOLD_DOWN, IN_MOLD_UP, IN_TEMP_READY, IN_RELEASE,
  IN_ROLLER, IN_PLUG_UP, IN_PLUG_DOWN
};

const byte IN_PIN[N_IN] = {
  START_BTN, STOP_BTN, ESTOP_MONITOR, CLAMP_CLOSED_LIMIT, CLAMP_OPEN_LIMIT,
  HEATER_IN_LIMIT, HEATER_OUT_LIMIT, MOLD_DOWN_LIMIT, MOLD_UP_LIMIT,
  TEMP_READY_SIGNAL, RELEASE_LIMIT, ROLLER_LIMIT, PLUG_UP_LIMIT, PLUG_DOWN_LIMIT
};

const byte IN_ACTIVE[N_IN] = {
  LOW, LOW, ESTOP_TRIPPED_LEVEL, LOW, LOW, LOW, LOW, LOW, LOW,
  (TEMP_READY_ACTIVE_HIGH ? HIGH : LOW), LOW, LOW, LOW, LOW
};

bool inRaw[N_IN];
bool inAct[N_IN];
unsigned long inTime[N_IN];

bool active(byte i) { return inAct[i]; }

void updateInputs(unsigned long now) {
  for (byte i = 0; i < N_IN; i++) {
    bool raw = digitalRead(IN_PIN[i]) == IN_ACTIVE[i];
    if (raw != inRaw[i]) {
      inRaw[i] = raw;
      inTime[i] = now;
    } else if (raw != inAct[i] && now - inTime[i] >= DEBOUNCE_MS) {
      inAct[i] = raw;
    }
  }
}

// ---------------- Outputs ----------------
#define N_OUT 11

const byte OUT_PIN[N_OUT] = {
  CLAMP_SOL, HEATER_MOVE_IN, HEATER_MOVE_OUT, MOLD_DOWN_SOL, MOLD_UP_SOL,
  VACUUM_PUMP, VACUUM_SOL, RELEASE_SOL, ALARM_BUZZER, PLUG_SOL, ROLLER_MOTOR
};
const byte OUT_BUZZER_INDEX = 8;

void relay(byte pin, bool on) { digitalWrite(pin, on ? RELAY_ON : RELAY_OFF); }
void plug(bool down) { relay(PLUG_SOL, down); }

void allOutputsOff() {
  for (byte i = 0; i < N_OUT; i++) {
    if (i != OUT_BUZZER_INDEX) relay(OUT_PIN[i], false);
  }
}

// ---------------- EEPROM power journal ----------------
const int J_BASE = 16;
const int J_SLOTS = 256;
const byte J_IDLE = 0x00;
const byte J_RUN = 0x01;
const byte J_NONE = 0xFF;

int jHead = 0;
bool jRun = false;

byte journalLoad() {
  for (int i = 0; i < J_SLOTS; i++) {
    byte cur = EEPROM.read(J_BASE + i);
    byte nxt = EEPROM.read(J_BASE + ((i + 1) % J_SLOTS));
    if (cur != J_NONE && nxt == J_NONE) {
      jHead = (i + 1) % J_SLOTS;
      return cur;
    }
  }
  jHead = 0;
  return J_NONE;
}

void runFlag(bool r) {
  if (r == jRun) return;
  jRun = r;
  EEPROM.update(J_BASE + jHead, r ? J_RUN : J_IDLE);
  int nx = (jHead + 1) % J_SLOTS;
  EEPROM.update(J_BASE + nx, J_NONE);
  jHead = nx;
}

// ---------------- EEPROM production record ----------------
struct __attribute__((packed)) PersistRecord {
  uint16_t magic;
  uint32_t sequence;
  uint16_t formingSec;
  uint16_t coolingSec;
  uint16_t target;
  uint16_t pcs;
  uint32_t cycles;
  uint32_t totalPieces;
  uint8_t crc;
};

const uint16_t P_MAGIC = 0x5448;
const int P_BASE = 300;
uint32_t pSequence = 0;

int pSlots() { return (EEPROM.length() - P_BASE) / sizeof(PersistRecord); }

// Byte-pointer arguments keep the Arduino auto-generated prototypes from
// referring to PersistRecord before it is declared.
uint8_t recordCrcBytes(const uint8_t *b) {
  uint8_t c = 0xA7;
  for (size_t i = 0; i < sizeof(PersistRecord) - 1; i++) {
    c ^= b[i];
    for (byte k = 0; k < 8; k++) c = (c & 0x80) ? (c << 1) ^ 0x1D : c << 1;
  }
  return c;
}

bool recordValidBytes(const uint8_t *data) {
  const PersistRecord &r = *(const PersistRecord *)data;
  return r.magic == P_MAGIC && r.crc == recordCrcBytes(data) &&
         r.formingSec >= 1 && r.formingSec <= 999 &&
         r.coolingSec >= 1 && r.coolingSec <= 999 &&
         r.pcs >= 1 && r.pcs <= 999;
}

void persistData() {
  PersistRecord r;
  r.magic = P_MAGIC;
  r.sequence = ++pSequence;
  r.formingSec = formingTime / 1000UL;
  r.coolingSec = coolingTime / 1000UL;
  r.target = targetPieces;
  r.pcs = piecesPerCycle;
  r.cycles = completedCycles;
  r.totalPieces = completedPieces;
  r.crc = recordCrcBytes((const uint8_t *)&r);

  int slots = pSlots();
  if (slots <= 0) return;
  int address = P_BASE + (pSequence % (uint32_t)slots) * sizeof(PersistRecord);
  EEPROM.put(address, r);
}

void loadData() {
  bool found = false;
  PersistRecord best;
  int slots = pSlots();
  for (int i = 0; i < slots; i++) {
    PersistRecord r;
    EEPROM.get(P_BASE + i * sizeof(PersistRecord), r);
    if (recordValidBytes((const uint8_t *)&r) &&
        (!found || (int32_t)(r.sequence - best.sequence) > 0)) {
      best = r;
      found = true;
    }
  }
  if (found) {
    pSequence = best.sequence;
    formingTime = (unsigned long)best.formingSec * 1000UL;
    coolingTime = (unsigned long)best.coolingSec * 1000UL;
    targetPieces = best.target;
    piecesPerCycle = best.pcs;
    completedCycles = best.cycles;
    completedPieces = best.totalPieces;
    hmiTimes = true;
  }
}

// ---------------- Serial status ----------------
void sendProduction() {
  Serial.print("P,");
  Serial.print(completedCycles);  Serial.print(',');
  Serial.print(targetPieces);     Serial.print(',');
  Serial.print(piecesPerCycle);   Serial.print(',');
  Serial.print(completedPieces);  Serial.print(',');
  Serial.print(formingTime / 1000UL); Serial.print(',');
  Serial.println(coolingTime / 1000UL);
}

bool hmiStart = false;
bool hmiStop = false;
bool hmiEstop = false;
bool statusNow = false;

bool modeLocked = false;
bool modeChosen = false;   // machine waits at HOME until the HMI picks a mode

void enterState(byte s);   // forward declaration (used by handleHmi)

// ---------------- HMI command handler ----------------
void handleHmi(char *cmd) {
  if (!strcmp(cmd, "START")) {
    hmiStart = true;
  } else if (!strcmp(cmd, "STOP")) {
    hmiStop = true;
  } else if (!strcmp(cmd, "ESTOP")) {
    hmiEstop = true;
  } else if (!strcmp(cmd, "STATUS")) {
    statusNow = true;
  } else if (!strncmp(cmd, "MODE,", 5)) {
    bool ok = state == ST_HOME || state == ST_READY ||
              state == ST_FAULT || state == ST_POWER_RECOVERY;
    if (!ok) {
      Serial.println("E,ERR,MODE_LOCKED");
      return;
    }
    if (!strcmp(cmd + 5, "DRYRUN")) {
      machineMode = MODE_DRYRUN;
    } else if (!strcmp(cmd + 5, "PRODUCTION")) {
      machineMode = MODE_PRODUCTION;
    } else {
      Serial.println("E,ERR,MODE");
      return;
    }
    modeChosen = true;
    if (state == ST_HOME) enterState(ST_HOME);
    Serial.println(machineMode == MODE_DRYRUN ? "E,MODE,DRYRUN" : "E,MODE,PRODUCTION");
  } else if (!strcmp(cmd, "COUNTRESET")) {
    if (state == ST_READY || state == ST_HOME) {
      completedCycles = 0;
      completedPieces = 0;
      persistData();
      sendProduction();
      Serial.println("E,COUNTRESET");
    } else {
      Serial.println("E,ERR,BUSY");
    }
  } else if (!strcmp(cmd, "POTMODE") || !strcmp(cmd, "HMIMODE")) {
    if (state == ST_HOME || state == ST_READY) {
      potMode = !strcmp(cmd, "POTMODE");
      hmiTimes = !potMode;
      Serial.println(potMode ? "E,MODE,POT" : "E,MODE,HMI");
    } else {
      Serial.println("E,ERR,BUSY");
    }
  } else if (!strncmp(cmd, "CFG,", 4)) {
    char *a = cmd + 4;
    char *b = strchr(a, ',');
    long v = 0, f = 0, t = targetPieces, pc = piecesPerCycle;
    if (b) {
      *b++ = 0;
      char *c = strchr(b, ',');
      if (c) {
        *c++ = 0;
        char *d = strchr(c, ',');
        if (d) {
          *d++ = 0;
          pc = atol(d);
        }
        t = atol(c);
      }
      v = atol(a);
      f = atol(b);
    }
    if (v >= 1 && v <= 999 && f >= 1 && f <= 999 &&
        t >= 0 && t <= 5000 && pc >= 1 && pc <= 999) {
      if (!potMode) formingTime = (unsigned long)v * 1000UL;
      coolingTime = (unsigned long)f * 1000UL;
      targetPieces = t;
      piecesPerCycle = pc;
      hmiTimes = !potMode;
      persistData();
      sendProduction();
      Serial.println("E,CFG,OK");
    } else {
      Serial.println("E,ERR,CFG");
    }
  } else {
    Serial.println("E,ERR,CMD");
  }
}

void readHmi() {
  static char buf[48];
  static byte n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) {
        buf[n] = 0;
        handleHmi(buf);
        n = 0;
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;   // line too long: drop it
    }
  }
}

void sendStatus(unsigned long now) {
  static unsigned long last = 0;
  if (!statusNow && now - last < STATUS_PERIOD) return;
  statusNow = false;
  last = now;

  sendProduction();

  unsigned int mask = 0;
  for (byte i = 0; i < N_OUT; i++) {
    if (digitalRead(OUT_PIN[i]) == RELAY_ON) mask |= (1U << i);
  }

  Serial.print("S,");
  Serial.print(state);  Serial.print(',');
  Serial.print(mask);   Serial.print(',');
  Serial.print(active(IN_TEMP_READY) ? 1 : 0);  Serial.print(',');
  Serial.println(faultCode);
}

void enterState(byte s) {
  state = s;
  stateStart = millis();
  soaking = false;
  settling = false;
}

void faultStop(byte code) {
  allOutputsOff();
  faultCode = code;
  modeLocked = true;
  enterState(ST_FAULT);
  Serial.print("E,FAULT,");
  Serial.println(code);
}

bool isHome() {
  return active(IN_CLAMP_CLOSED) && active(IN_HEATER_IN) && active(IN_PLUG_UP);
}

bool travelDone(unsigned long duration) { return millis() - stateStart >= duration; }

// ---------------- Setup ----------------
void setup() {
  // Write the OFF level BEFORE switching the pin to OUTPUT,
  // so relays never pulse ON during boot.
  for (byte i = 0; i < N_OUT; i++) {
    digitalWrite(OUT_PIN[i], RELAY_OFF);
    pinMode(OUT_PIN[i], OUTPUT);
  }

  Serial.begin(SERIAL_BAUD);

  for (byte i = 0; i < N_IN; i++) {
    pinMode(IN_PIN[i],
            (i == IN_TEMP_READY && TEMP_READY_ACTIVE_HIGH) ? INPUT : INPUT_PULLUP);
    inRaw[i] = inAct[i] = (digitalRead(IN_PIN[i]) == IN_ACTIVE[i]);
    inTime[i] = millis();
  }

  loadData();

  jRun = (journalLoad() == J_RUN);
  faultCode = F_NONE;

  if (!pSequence) persistData();

  if (jRun) {
    faultCode = F_POWER;
    modeLocked = true;
    enterState(ST_POWER_RECOVERY);
  } else {
    enterState(ST_HOME);
  }

  Serial.println("E,BOOT");
}

// ---------------- State handlers ----------------
void handleHome(unsigned long el) {
  allOutputsOff();               // plug relay OFF = plug UP
  if (!modeChosen) return;       // wait for the HMI to pick a mode

  // Clamp closed first, then heater in, then plug up.
  if (machineMode == MODE_DRYRUN) {
    if (el < CLAMP_TRAVEL_MS) relay(CLAMP_SOL, true);
    else if (el < CLAMP_TRAVEL_MS + HEATER_TRAVEL_MS) relay(HEATER_MOVE_IN, true);
    else enterState(ST_READY);
    return;
  }

  if (!active(IN_CLAMP_CLOSED)) {
    relay(CLAMP_SOL, true);
    if (el > MOVE_TIMEOUT) faultStop(F_CLAMP);
  } else if (!active(IN_HEATER_IN)) {
    relay(HEATER_MOVE_IN, true);
    if (el > 2 * MOVE_TIMEOUT) faultStop(F_HEATER_IN);
  } else if (!active(IN_PLUG_UP)) {
    if (el > 3 * MOVE_TIMEOUT) faultStop(F_PLUG_NOT_UP);
  } else {
    enterState(ST_READY);
  }
}

void handleReady(bool startEdge) {
  allOutputsOff();
  modeLocked = false;

  if (machineMode == MODE_PRODUCTION && !isHome()) {
    enterState(ST_HOME);
    return;
  }

  if (!(startEdge || hmiStart)) return;
  hmiStart = false;

  // Target limit applies to PRODUCTION only (DRY RUN never counts).
  if (machineMode == MODE_PRODUCTION && targetPieces && completedPieces >= targetPieces) {
    Serial.println("E,TARGET");
    return;
  }

  if (machineMode == MODE_PRODUCTION && !active(IN_PLUG_UP)) {
    faultStop(F_PLUG_NOT_UP);
    return;
  }

  modeLocked = true;
  runFlag(true);
  enterState(ST_CLAMP_SHEET);
}

// Generic "drive until limit switch (or timer in DRY RUN)" helper.
bool moveDone(byte limitInput, unsigned long dryMs) {
  return machineMode == MODE_DRYRUN ? travelDone(dryMs) : active(limitInput);
}

void handleClampSheet(unsigned long el) {
  relay(CLAMP_SOL, true);
  if (moveDone(IN_CLAMP_CLOSED, CLAMP_TRAVEL_MS)) {
    relay(CLAMP_SOL, false);
    enterState(ST_HEATER_POSITION);
  } else if (el > MOVE_TIMEOUT) {
    faultStop(F_CLAMP);
  }
}

void handleHeaterPosition(unsigned long el) {
  relay(HEATER_MOVE_IN, true);
  if (moveDone(IN_HEATER_IN, HEATER_TRAVEL_MS)) {
    relay(HEATER_MOVE_IN, false);
    enterState(ST_HEATING);
  } else if (el > MOVE_TIMEOUT) {
    faultStop(F_HEATER_IN);
  }
}

void handleHeating(unsigned long now, unsigned long el) {
  if (machineMode == MODE_DRYRUN) {
    if (el >= SOAK_TIME) enterState(ST_HEATER_RETRACT);
  } else if (active(IN_TEMP_READY)) {
    if (!soaking) {
      soaking = true;
      soakStart = now;
    } else if (now - soakStart >= SOAK_TIME) {
      enterState(ST_HEATER_RETRACT);
    }
  } else {
    soaking = false;
  }

  if (state == ST_HEATING && el > HEAT_TIMEOUT) faultStop(F_HEAT_TIMEOUT);
}

void handleHeaterRetract(unsigned long now, unsigned long el) {
  if (!settling) {
    relay(HEATER_MOVE_OUT, true);
    if (moveDone(IN_HEATER_OUT, HEATER_TRAVEL_MS)) {
      relay(HEATER_MOVE_OUT, false);
      settling = true;
      settleStart = now;
    } else if (el > MOVE_TIMEOUT) {
      faultStop(F_HEATER_OUT);
    }
  } else if (machineMode == MODE_PRODUCTION && !active(IN_HEATER_OUT)) {
    faultStop(F_HEATER_OUT);
  } else if (now - settleStart >= HEATER_SETTLE) {
    enterState(ST_MOLD_UP);
  }
}

void handleMoldUp(unsigned long el) {
  relay(MOLD_UP_SOL, true);
  if (moveDone(IN_MOLD_UP, MOLD_TRAVEL_MS)) {
    relay(MOLD_UP_SOL, false);
    enterState(ST_MOLD_UP_CONFIRM);
  } else if (el > MOVE_TIMEOUT) {
    faultStop(F_MOLD_UP);
  }
}

void handleMoldUpConfirm() {
  if (machineMode == MODE_DRYRUN || active(IN_MOLD_UP)) enterState(ST_PLUG_DOWN);
  else faultStop(F_MOLD_UP_LOST);
}

void handlePlugDown(unsigned long el) {
  plug(true);
  if (moveDone(IN_PLUG_DOWN, PLUG_TRAVEL_MS)) enterState(ST_VACUUM_ON);
  else if (el > PLUG_TIMEOUT) faultStop(F_PLUG_DOWN);
}

void handleVacuumOn() {
  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);
  enterState(ST_FORMING);
}

void handleForming(unsigned long el) {
  plug(true);
  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);
  if (el >= formingTime) enterState(ST_PLUG_UP);
}

void handlePlugUp(unsigned long el) {
  plug(false);
  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);
  if (moveDone(IN_PLUG_UP, PLUG_TRAVEL_MS)) enterState(ST_VACUUM_OFF);
  else if (el > PLUG_TIMEOUT) faultStop(F_PLUG_UP);
}

void handleVacuumOff() {
  relay(VACUUM_SOL, false);
  relay(VACUUM_PUMP, false);
  enterState(ST_COOLING);
}

void handleCooling(unsigned long el) {
  if (el < coolingTime) return;
  if (machineMode == MODE_DRYRUN || active(IN_PLUG_UP)) enterState(ST_MOLD_DOWN);
  else faultStop(F_PLUG_NOT_UP);
}

void handleMoldDown(unsigned long el) {
  relay(MOLD_DOWN_SOL, true);
  if (moveDone(IN_MOLD_DOWN, MOLD_TRAVEL_MS)) {
    relay(MOLD_DOWN_SOL, false);
    enterState(ST_RELEASE);
  } else if (el > MOVE_TIMEOUT) {
    faultStop(F_MOLD_DOWN);
  }
}

void handleRelease(unsigned long el) {
  relay(RELEASE_SOL, true);
  if (el >= RELEASE_TIME) {
    relay(RELEASE_SOL, false);
    enterState(ST_PULLING);
  }
}

void handlePulling(unsigned long el) {
  relay(ROLLER_MOTOR, true);
  if (moveDone(IN_ROLLER, ROLLER_TRAVEL_MS)) {
    relay(ROLLER_MOTOR, false);

    // Only real production cycles are counted and saved.
    if (machineMode == MODE_PRODUCTION) {
      completedCycles++;
      completedPieces += piecesPerCycle;
      persistData();
    }
    sendProduction();
    enterState(ST_CYCLE_DONE);
    Serial.println("E,CYCLE");

    if (machineMode == MODE_PRODUCTION && targetPieces && completedPieces >= targetPieces) {
      Serial.println("E,TARGET");
    }
  } else if (el > MOVE_TIMEOUT) {
    faultStop(F_ROLLER);
  }
}

void handleCycleDone(unsigned long el) {
  // Return to HOME position: clamp closed, then heater IN.
  relay(CLAMP_SOL, true);

  bool clampDone = machineMode == MODE_DRYRUN ? el >= CLAMP_TRAVEL_MS
                                              : active(IN_CLAMP_CLOSED);
  if (clampDone) {
    relay(CLAMP_SOL, false);
    relay(HEATER_MOVE_IN, true);
  }

  bool heaterDone = machineMode == MODE_DRYRUN ? el >= CLAMP_TRAVEL_MS + HEATER_TRAVEL_MS
                                               : active(IN_HEATER_IN);
  if (clampDone && heaterDone) {
    relay(HEATER_MOVE_IN, false);
    relay(CLAMP_SOL, false);
    if (el >= DONE_DWELL) {
      runFlag(false);
      modeLocked = false;
      enterState(ST_READY);
    }
  } else if (el > 2 * MOVE_TIMEOUT) {
    faultStop(F_HEATER_IN);
  }
}

void handleFault() {
  allOutputsOff();
  relay(ALARM_BUZZER, true);
}

// ---------------- Main loop ----------------
void loop() {
  unsigned long now = millis();
  static bool startPrev = false;

  updateInputs(now);
  readHmi();
  sendStatus(now);

  bool startEdge = active(IN_START) && !startPrev;
  startPrev = active(IN_START);

  if (state != ST_READY) hmiStart = false;

  if (ESTOP_MONITOR_ENABLED && active(IN_ESTOP)) {
    if (state != ST_FAULT && state != ST_POWER_RECOVERY) faultStop(F_ESTOP);
    allOutputsOff();
    relay(ALARM_BUZZER, true);
    hmiStart = hmiStop = hmiEstop = false;
    return;
  }

  if (hmiEstop) {
    hmiEstop = false;
    if (state != ST_FAULT && state != ST_POWER_RECOVERY) faultStop(F_HMI_ESTOP);
    return;
  }

  if (active(IN_STOP) || hmiStop) {
    hmiStop = false;
    allOutputsOff();
    relay(ALARM_BUZZER, false);
    faultCode = F_NONE;
    runFlag(false);
    modeLocked = false;
    enterState(ST_HOME);
    return;
  }

  if (potMode) formingTime = map(analogRead(TIME_POT), 0, 1023, 1000, 30000);

  unsigned long el = now - stateStart;

  switch (state) {
    case ST_HOME:            handleHome(el); break;
    case ST_READY:           handleReady(startEdge); break;
    case ST_CLAMP_SHEET:     handleClampSheet(el); break;
    case ST_HEATER_POSITION: handleHeaterPosition(el); break;
    case ST_HEATING:         handleHeating(now, el); break;
    case ST_HEATER_RETRACT:  handleHeaterRetract(now, el); break;
    case ST_MOLD_UP:         handleMoldUp(el); break;
    case ST_MOLD_UP_CONFIRM: handleMoldUpConfirm(); break;
    case ST_PLUG_DOWN:       handlePlugDown(el); break;
    case ST_VACUUM_ON:       handleVacuumOn(); break;
    case ST_FORMING:         handleForming(el); break;
    case ST_PLUG_UP:         handlePlugUp(el); break;
    case ST_VACUUM_OFF:      handleVacuumOff(); break;
    case ST_COOLING:         handleCooling(el); break;
    case ST_MOLD_DOWN:       handleMoldDown(el); break;
    case ST_RELEASE:         handleRelease(el); break;
    case ST_PULLING:         handlePulling(el); break;
    case ST_CYCLE_DONE:      handleCycleDone(el); break;
    case ST_FAULT:
    case ST_POWER_RECOVERY:  handleFault(); break;
  }
}
