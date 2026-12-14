// FULL SYSTEM: light sensors + comparator + clock/window + state machine (hardware)
//              + Arduino motor side (DRV8833 + NEMA 17) + lock solenoid (sheet 6).
//
// The logic board decides WHEN and WHICH WAY to move (CW = west, CCW = east).
// The Arduino does the motor side of the handshake:
//   request seen -> solenoid ON (pin lifts) -> 120 ms -> 32 steps -> solenoid OFF (pin drops)
//   -> update position, WOK/EOK -> DONE = 1 -> state goes to LOCK (request drops) -> DONE = 0
//   -> coils hold 250 ms while the pin seats -> coils off.
// RESET IS SOFTWARE ONLY: the Arduino pulses RST at power-up and on the 'r' command.
// Serial Monitor: 115200 baud.
//
// ---------------- WIRING (same pins as all the earlier tests)
//   From the logic board (Arduino reads):  ES 30, WS 31, P 32, D 33, CW 40, CCW 41, SOL 42,
//                                          S0 50, S1 51
//   To the logic board (Arduino drives):   DONE 34, WOK 35, EOK 36, RST 37
//     RST: pin 37 -> the RST net (U4 pins 4 and 10). Take C4/R10/SW1 off that net.
//          Add a 100k from the RST net to GND (like DONE/WOK/EOK) so U4 isn't floating
//          for the second the Arduino takes to boot.
//   Motor:   DRV8833 AIN1 4, AIN2 5, BIN1 6, BIN2 7, SLP 8. Coils: red/yellow = A, green/gray = B.
//   Solenoid: see SOLENOID below. Power from the Sunny Buddy LOAD pads (VBAT rail).
//   ALL GROUNDS TOGETHER: Sunny Buddy LOAD -, logic board GND, DRV8833 GND, MOSFET source, Arduino GND.
//
// ---------------- SOLENOID: who drives the MOSFET gate?
//   true  = Arduino pin 9 -> R8 -> gate (how you just tested it). The Arduino turns the solenoid on
//           exactly while it is moving, which is when SOL = 1 on the logic board, plus a 2 s safety cutoff.
//   false = the logic board's SOL net -> R8 -> gate (schematic as drawn). Pin 9 is then left
//           disconnected and the Arduino only reads SOL on pin 42.
const bool ARDUINO_DRIVES_SOLENOID = true;
//
// ---------------- START: turn the panel by hand so the pin sits in the MIDDLE notch = position 2.
//   (If it is somewhere else, type that number 0-4 so WOK/EOK are right.)
//
// Commands (type + Enter):
//   s = status now          r = reset (pulse RST, state back to IDLE)
//   0-4 = "the panel is at this position now" (no move, just tells the Arduino)
//   j / k = jog 4 motor steps one way / the other with the lock lifted (to line up a notch)
//   x = swap which motor direction is west     v = verbose (print every state change)
//   ] / [ = solenoid lets go earlier / later in the move (steps before the end; default 6)
//   L / l = live data lines for the Python visualizer on / off (the visualizer sends L itself)
//   h = help

// ---------------- pins
const byte PIN_ES = 30, PIN_WS = 31, PIN_P = 32, PIN_D = 33;
const byte PIN_CW = 40, PIN_CCW = 41, PIN_SOL = 42, PIN_S0 = 50, PIN_S1 = 51;
const byte PIN_DONE = 34, PIN_WOK = 35, PIN_EOK = 36, PIN_RST = 37;
const byte AIN1 = 4, AIN2 = 5, BIN1 = 6, BIN2 = 7, SLP = 8;
const byte SOL_PIN = 9;

// ---------------- timing
const int STEPS_PER_POSITION = 32;      // 32 steps x 1.8 deg / (36/20) = 32 deg = one notch
const unsigned long LIFT_MS = 120;      // solenoid on -> pin out of the notch
const unsigned long DROP_MS = 250;      // coils keep holding while the pin drops in
const unsigned long MAX_ON_MS = 2000;   // solenoid never on longer than this
const unsigned long LOCK_TIMEOUT_MS = 2000;  // after DONE, the request must drop within this
const unsigned long SUMMARY_MS = 30000;
const unsigned long LIGHT_SETTLE_MS = 500;
int stepMs = 20;
// EARLY DROP: the solenoid lets go this many steps BEFORE the move ends. The spring pushes the pin
// onto the disc face, and it snaps into the notch as the notch arrives, so the panel can't overshoot.
// 1 step = 1 degree of panel. Change it live with [ and ] (0 = drop at the very end, like before).
int dropEarly = 6;
const int SLOW_STEP_MS = 40;            // the last steps run slower so the pin has time to snap in
int westDir = +1;

// ---------------- state
const byte seq[4][4] = {{1, 0, 1, 0}, {0, 1, 1, 0}, {0, 1, 0, 1}, {1, 0, 0, 1}};
int phase = 0;
int position = 2;                       // 0 = east end ... 2 = flat ... 4 = west end
unsigned long moves = 0, errors = 0, lastSummary = 0;
unsigned long solOnSince = 0, lastSolOff = 0, lastSolOnFor = 0;
bool verbose = false;
int shownState = -1, shownD = -1, shownLight = -1, lightCand = -1;
unsigned long lightSince = 0;
bool bothHighShown = false;
// live data for the Python visualizer (off until it sends 'L', so the Serial Monitor stays quiet)
bool liveData = false;
unsigned long lastData = 0;
bool movingNow = false;
int moveDir = 0, stepsDone = 0;

const char *stateName(int s) {
  switch (s) { case 0: return "IDLE"; case 1: return "STEP_CW (west)"; case 2: return "STEP_CCW (east)"; default: return "LOCK"; }
}
const char *posName(int p) {
  return p == 0 ? " (east end)" : p == 2 ? " (flat)" : p == 4 ? " (west end)" : "";
}
void stamp() { Serial.print(millis() / 1000.0, 1); Serial.print("s  "); }
int readState() { return digitalRead(PIN_S1) * 2 + digitalRead(PIN_S0); }

// DATA,state,pos,D,ES,WS,CW,CCW,SOL,solPin,DONE,moving,dir,stepsDone,arduinoDrivesSol
void sendData() {
  if (!liveData) return;
  lastData = millis();
  Serial.print(F("DATA,"));
  Serial.print(readState()); Serial.print(',');
  Serial.print(position); Serial.print(',');
  Serial.print(digitalRead(PIN_D)); Serial.print(',');
  Serial.print(digitalRead(PIN_ES)); Serial.print(',');
  Serial.print(digitalRead(PIN_WS)); Serial.print(',');
  Serial.print(digitalRead(PIN_CW)); Serial.print(',');
  Serial.print(digitalRead(PIN_CCW)); Serial.print(',');
  Serial.print(digitalRead(PIN_SOL)); Serial.print(',');
  Serial.print(ARDUINO_DRIVES_SOLENOID ? digitalRead(SOL_PIN) : 0); Serial.print(',');
  Serial.print(digitalRead(PIN_DONE)); Serial.print(',');
  Serial.print(movingNow ? 1 : 0); Serial.print(',');
  Serial.print(moveDir); Serial.print(',');
  Serial.print(stepsDone); Serial.print(',');
  Serial.println(ARDUINO_DRIVES_SOLENOID ? 1 : 0);
}

// read a pin twice a few ms apart so a signal caught mid-change isn't trusted
int stableRead(byte pin) {
  for (int i = 0; i < 5; i++) {
    int a = digitalRead(pin); delay(2);
    if (digitalRead(pin) == a) return a;
  }
  return digitalRead(pin);
}

// ---------------- outputs to the logic board
void setLimits() {
  digitalWrite(PIN_WOK, position < 4 ? HIGH : LOW);   // room to go west
  digitalWrite(PIN_EOK, position > 0 ? HIGH : LOW);   // room to go east
}

void doReset() {
  digitalWrite(PIN_DONE, LOW);
  setLimits();
  digitalWrite(PIN_RST, HIGH); delay(50); digitalWrite(PIN_RST, LOW);
  delay(5);
  shownState = shownD = shownLight = lightCand = -1;
  stamp(); Serial.print("Reset (software RST pulse). State = "); Serial.print(stateName(readState()));
  Serial.print(", position = "); Serial.print(position); Serial.println(posName(position));
  if (readState() != 0) { stamp(); Serial.println("  WARNING: state is not IDLE after reset. Check the pin 37 -> U4 pins 4/10 wire."); errors++; }
}

// ---------------- motor
void setCoils(const byte *s) {
  digitalWrite(AIN1, s[0]); digitalWrite(AIN2, s[1]); digitalWrite(BIN1, s[2]); digitalWrite(BIN2, s[3]);
}
void wakeMotor() { digitalWrite(SLP, HIGH); delay(2); setCoils(seq[phase]); delay(20); }
void releaseMotor() {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  digitalWrite(SLP, LOW);
}
void stepRaw(int steps, int ms) {
  int d = steps > 0 ? 1 : -1;
  for (int i = 0; i < abs(steps); i++) {
    phase = (phase + d + 4) % 4;
    setCoils(seq[phase]);
    delay(ms);
    stepsDone++;
    if (movingNow && stepsDone % 4 == 0) sendData();   // lets the visualizer animate the move
  }
}
void stepRaw(int steps) { stepRaw(steps, stepMs); }

// ---------------- solenoid (only used when the Arduino drives the gate)
void solOn() {
  if (!ARDUINO_DRIVES_SOLENOID) return;
  unsigned long rest = 2 * lastSolOnFor;              // cool-down: rest 2x the last on-time
  while (millis() - lastSolOff < rest) delay(5);
  digitalWrite(SOL_PIN, HIGH);
  solOnSince = millis();
}
void solOff() {
  if (!ARDUINO_DRIVES_SOLENOID) return;
  digitalWrite(SOL_PIN, LOW);
  lastSolOff = millis();
  lastSolOnFor = lastSolOff - solOnSince;
}

// ---------------- one move requested by the logic board
void doMove(bool west) {
  int d = west ? +1 : -1;
  stamp(); Serial.print(west ? "Move WEST" : "Move EAST"); Serial.print(": "); Serial.print(position);
  Serial.print(" -> "); Serial.println(position + d);

  bool atLimit = (west && position >= 4) || (!west && position <= 0);
  if (atLimit) {                         // WOK/EOK should have stopped this; finish the handshake without moving
    stamp(); Serial.println("  ERROR: asked to move past the end (check WOK/EOK wires and the U8 AND gates). Not moving.");
    errors++;
  } else {
    movingNow = true; moveDir = d; stepsDone = 0;
    sendData();
    wakeMotor();                         // hold the rotor before the lock lets go
    solOn();
    sendData();
    delay(LIFT_MS);
    if (!ARDUINO_DRIVES_SOLENOID && !digitalRead(PIN_SOL)) {
      stamp(); Serial.println("  WARNING: SOL from the logic board is 0 during the move (check U5 / the SOL net)."); errors++;
    }
    int sgn = d * westDir;
    stepRaw(sgn * (STEPS_PER_POSITION - dropEarly));   // pin lifted for most of the move
    solOff();                            // let go early: the pin rides on the disc face...
    sendData();
    stepRaw(sgn * dropEarly, SLOW_STEP_MS);             // ...and snaps into the notch as it arrives
    if (ARDUINO_DRIVES_SOLENOID && lastSolOnFor > MAX_ON_MS) { stamp(); Serial.println("  WARNING: solenoid was on too long."); }
    position += d;
    movingNow = false;
  }

  setLimits();                           // new WOK/EOK before DONE, so the next decision uses them
  delay(2);
  digitalWrite(PIN_DONE, HIGH);

  unsigned long t = millis();            // wait for STEP -> LOCK (the request drops)
  while (digitalRead(PIN_CW) || digitalRead(PIN_CCW)) {
    if (millis() - t > LOCK_TIMEOUT_MS) {
      stamp(); Serial.println("  ERROR: request still high 2 s after DONE. State machine didn't go to LOCK");
      stamp(); Serial.println("         (check the DONE wire to the CD4019s, and that the clock is running).");
      errors++;
      break;
    }
  }
  digitalWrite(PIN_DONE, LOW);           // LOCK goes to IDLE on the next clock no matter what DONE is
  delay(DROP_MS);                        // coils keep holding while the pin seats
  releaseMotor();
  sendData();
  if (!atLimit) moves++;
  stamp(); Serial.print("  Done. Position "); Serial.print(position); Serial.print(posName(position));
  Serial.print("   WOK="); Serial.print(position < 4); Serial.print(" EOK="); Serial.println(position > 0);
}

// ---------------- quiet event log
void events() {
  int s = readState();
  if (s != shownState && !digitalRead(PIN_P)) {        // read the state between clock edges
    if (verbose || s == 3 || shownState < 0) { stamp(); Serial.print("State: "); Serial.println(stateName(s)); }
    shownState = s;
  }
  int d = digitalRead(PIN_D);
  if (d != shownD) {
    stamp(); Serial.println(d ? "Window OPEN (D=1): deciding" : "Window CLOSED (D=0): holding");
    shownD = d; shownLight = -1; lightCand = -1;
  }
  if (d) {
    int l = digitalRead(PIN_ES) * 2 + digitalRead(PIN_WS);
    if (l != lightCand) { lightCand = l; lightSince = millis(); }
    else if (l != shownLight && millis() - lightSince >= LIGHT_SETTLE_MS) {
      stamp(); Serial.print("Light: ");
      Serial.println(l == 0 ? "even" : l == 1 ? "WEST brighter" : l == 2 ? "EAST brighter" : "ES and WS both high (comparator problem)");
      if (l == 3) errors++;
      shownLight = l;
    }
  }
}

void status() {
  stamp();
  Serial.print("State "); Serial.print(stateName(readState()));
  Serial.print(" | D="); Serial.print(digitalRead(PIN_D));
  Serial.print(" ES="); Serial.print(digitalRead(PIN_ES)); Serial.print(" WS="); Serial.print(digitalRead(PIN_WS));
  Serial.print(" CW="); Serial.print(digitalRead(PIN_CW)); Serial.print(" CCW="); Serial.print(digitalRead(PIN_CCW));
  Serial.print(" SOL="); Serial.print(digitalRead(PIN_SOL));
  Serial.print(" | pos "); Serial.print(position); Serial.print(posName(position));
  Serial.print(" | moves "); Serial.print(moves); Serial.print(" errors "); Serial.println(errors);
}

void help() {
  Serial.println("FULL SYSTEM test. Start with the pin in the MIDDLE notch (position 2).");
  Serial.print("Solenoid driven by: "); Serial.println(ARDUINO_DRIVES_SOLENOID ? "Arduino pin 9" : "logic board SOL net");
  Serial.println("s status, r reset, 0-4 set position (no move), j/k jog, x swap west, v verbose, h help");
  Serial.println("L / l = live data for the Python visualizer on / off (it turns this on by itself)");
  Serial.print("] = drop the solenoid earlier, [ = later. Now: "); Serial.print(dropEarly); Serial.println(" steps before the end");
}

void jog(int steps) {
  wakeMotor();
  solOn();
  if (!ARDUINO_DRIVES_SOLENOID) Serial.println("  (logic board drives the solenoid: lift the pin by hand first)");
  delay(LIFT_MS);
  stepRaw(steps);
  solOff();
  delay(DROP_MS);
  releaseMotor();
  Serial.println(steps > 0 ? "Jogged 4 steps (+)" : "Jogged 4 steps (-)");
}

void setup() {
  pinMode(PIN_ES, INPUT); pinMode(PIN_WS, INPUT); pinMode(PIN_P, INPUT); pinMode(PIN_D, INPUT);
  pinMode(PIN_CW, INPUT); pinMode(PIN_CCW, INPUT); pinMode(PIN_SOL, INPUT);
  pinMode(PIN_S0, INPUT); pinMode(PIN_S1, INPUT);
  pinMode(PIN_DONE, OUTPUT); pinMode(PIN_WOK, OUTPUT); pinMode(PIN_EOK, OUTPUT); pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_DONE, LOW); digitalWrite(PIN_RST, LOW);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(SLP, OUTPUT);
  releaseMotor();
  if (ARDUINO_DRIVES_SOLENOID) { pinMode(SOL_PIN, OUTPUT); digitalWrite(SOL_PIN, LOW); }
  else pinMode(SOL_PIN, INPUT);          // hands off the gate
  Serial.begin(115200);
  help();
  doReset();
  lastSummary = millis();
}

void loop() {
  int cw = stableRead(PIN_CW), ccw = stableRead(PIN_CCW);
  if (cw && ccw) {
    if (!bothHighShown) { stamp(); Serial.println("ERROR: CW and CCW both high. Not moving (check U10)."); errors++; }
    bothHighShown = true;
  } else {
    bothHighShown = false;
    if (cw || ccw) { doMove(cw); shownState = -1; }
  }

  events();

  if (millis() - lastSummary >= SUMMARY_MS) { lastSummary = millis(); status(); }
  if (liveData && millis() - lastData >= 100) sendData();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': status(); break;
      case 'r': doReset(); break;
      case '0': case '1': case '2': case '3': case '4':
        position = c - '0'; setLimits();
        Serial.print("Position set to "); Serial.print(position); Serial.println(posName(position));
        break;
      case 'j': jog(4); break;
      case 'k': jog(-4); break;
      case 'x': westDir = -westDir; Serial.println("Swapped: west now turns the motor the other way."); break;
      case 'v': verbose = !verbose; Serial.println(verbose ? "Verbose ON" : "Verbose OFF"); break;
      case 'h': help(); break;
      case 'L': liveData = true; break;
      case 'l': liveData = false; break;
      case ']': dropEarly = min(dropEarly + 1, 16);
                Serial.print("Solenoid drops "); Serial.print(dropEarly); Serial.println(" steps before the end"); break;
      case '[': dropEarly = max(dropEarly - 1, 0);
                Serial.print("Solenoid drops "); Serial.print(dropEarly); Serial.println(" steps before the end"); break;
      default: break;
    }
  }
}
