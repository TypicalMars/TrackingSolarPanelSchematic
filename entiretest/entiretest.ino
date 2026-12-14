// Tracker logic test: light comparator + clocks + state machine, with the Arduino
// standing in for the motor side (the CW/CCW -> DONE handshake, position count, WOK/EOK).
// Nothing from sheet 6 is needed: no reset button (C4/R10/SW1), no solenoid, no MOSFET,
// no battery/boost. The Arduino drives RST itself, and SOL is only read (it powers nothing).
// Serial Monitor: 115200 baud.
//
// Wiring for RST: pin 37 -> the RST net (U4 pin 4 and U4 pin 10). Nothing else on that net.
//
// OUTPUT (quiet by default): one line per real event (state change, window open/close, light
// change that has settled, move start/finish, errors), plus a one-line summary every 10 s.
// Comparator flicker is counted, not printed. Light is only reported while D=1, because Q1
// switches the sensors off (SNS_GND floats) when D=0 and E/W then read 1/1 by design. Each kind of error prints at most once every
// 5 s; repeats are counted and shown in the next summary.
//
// Commands (type + Enter):  0-4 = set simulated panel position   s = status now
//                            r   = reset (pulse RST, back to IDLE)
//                            p   = pin scan: 2 s of raw readings on every header pin (finds a clock wire in the wrong hole)
//                            v   = verbose on/off (verbose prints every signal change, like before)
//                            h   = hold on/off: the Arduino withholds DONE, so a move stays in STEP_CW or
//                                  STEP_CCW for measuring with a meter. Turn it off to let the move finish.

// ---------------- inputs from the logic board (same pins as before)
const byte PIN_ES = 30, PIN_WS = 31, PIN_P = 32, PIN_D = 33;
const byte PIN_PN = 44, PIN_E = 45, PIN_W = 46;
const byte PIN_CW = 40, PIN_CCW = 41, PIN_SOL = 42;
const byte PIN_S0 = 50, PIN_S1 = 51, PIN_NS0 = 52, PIN_NS1 = 53;
// ---------------- outputs to the logic board (the Arduino's job in the real design)
const byte PIN_DONE = 34, PIN_WOK = 35, PIN_EOK = 36;
const byte PIN_RST = 37;              // Arduino output: HIGH = reset U4 to 00 (IDLE)

const int START_POS = 2;              // simulated position after reset (real homing uses 0)
const unsigned long MOVE_MS = 740;    // ~100 ms lock release + 32 steps x 20 ms
const unsigned long HOLD_MS = 200;    // coils held after DONE, then DONE drops
const unsigned long SUMMARY_MS = 10000;   // one summary line this often
const unsigned long LIGHT_SETTLE_MS = 500; // ES/WS must hold this long before a light change is printed
const unsigned long ERR_COOLDOWN_MS = 5000;

bool verbose = false;
bool holdMove = false;                // h: keep the board in STEP_CW/STEP_CCW (no DONE) so you can measure

int position = START_POS;
enum Mode { WAITING, MOVING, DONE_HIGH, HOLDING } mode = WAITING;
int dir = 0;
unsigned long t0 = 0;
bool done = false;
bool bothHigh = false;

struct Sig { int es, ws, e, w, d, p, cw, ccw, sol, s0, s1, ns0, ns1; };
Sig now, prev;
unsigned long pEdges = 0, lastSummaryAt = 0;
int lastNsLow = -1;                   // NS read while P was low, just before the next rising edge
unsigned long nsChangedAt = 0;        // when that NS last changed (skip the check if it was settling)
unsigned long outChangedAt = 0;       // when the Arduino last changed DONE/WOK/EOK
int lastMismatch = -1;

// quiet-mode bookkeeping
int shownState = -1, shownD = -1, shownLight = -1;
int lightCandidate = -1; unsigned long lightSince = 0;
unsigned long ewFlips = 0, moves = 0;

// error rate limiting
enum Err { E_CHECK, E_REG, E_BOTH, E_LIMIT, E_DROP, E_COUNT };
const char *errName[E_COUNT] = {"CHECK FAILED", "STATE REGISTER ERROR", "CW+CCW both high", "LIMIT ERROR", "request dropped"};
unsigned long errLastPrint[E_COUNT];
unsigned long errHidden[E_COUNT];
bool errEver[E_COUNT];

bool errAllowed(Err e) {              // true = print it now; false = counted for the summary
  if (!errEver[e] || millis() - errLastPrint[e] >= ERR_COOLDOWN_MS) {
    errEver[e] = true; errLastPrint[e] = millis(); return true;
  }
  errHidden[e]++; return false;
}

const char *stateName(int s) {
  switch (s) { case 0: return "IDLE"; case 1: return "STEP_CW (west)"; case 2: return "STEP_CCW (east)"; default: return "LOCK"; }
}
const char *lightName(int l) {        // l = ES*2 + WS
  switch (l) { case 0: return "even (neither side brighter)"; case 1: return "WEST brighter";
               case 2: return "EAST brighter"; default: return "BOTH ES and WS high (comparator problem)"; }
}

Sig readAll() {
  Sig g;
  g.es = digitalRead(PIN_ES); g.ws = digitalRead(PIN_WS); g.e = digitalRead(PIN_E); g.w = digitalRead(PIN_W);
  g.d = digitalRead(PIN_D); g.p = digitalRead(PIN_P);
  g.cw = digitalRead(PIN_CW); g.ccw = digitalRead(PIN_CCW); g.sol = digitalRead(PIN_SOL);
  g.s0 = digitalRead(PIN_S0); g.s1 = digitalRead(PIN_S1); g.ns0 = digitalRead(PIN_NS0); g.ns1 = digitalRead(PIN_NS1);
  return g;
}

void outputsChanged() { nsChangedAt = outChangedAt = micros(); }   // NS will now be settling

void setLimits() {
  outputsChanged();
  digitalWrite(PIN_WOK, position < 4 ? HIGH : LOW);   // room to move west
  digitalWrite(PIN_EOK, position > 0 ? HIGH : LOW);   // room to move east
}

void stamp() { Serial.print(millis() / 1000.0, 1); Serial.print("s  "); }

void printLine(const Sig &g) {        // full detail line (status command and verbose mode)
  stamp();
  Serial.print("E="); Serial.print(g.e); Serial.print(" W="); Serial.print(g.w);
  Serial.print(" ES="); Serial.print(g.es); Serial.print(" WS="); Serial.print(g.ws);
  Serial.print(" D="); Serial.print(g.d);
  Serial.print(" | S="); Serial.print(g.s1); Serial.print(g.s0); Serial.print(" "); Serial.print(stateName(g.s1 * 2 + g.s0));
  Serial.print(" NS="); Serial.print(g.ns1); Serial.print(g.ns0);
  Serial.print(" CW="); Serial.print(g.cw); Serial.print(" CCW="); Serial.print(g.ccw); Serial.print(" SOL="); Serial.print(g.sol);
  Serial.print(" | pos="); Serial.print(position); Serial.print(" DONE="); Serial.print(done);
  Serial.print(" WOK="); Serial.print(position < 4); Serial.print(" EOK="); Serial.println(position > 0);
}

int expectedNS(const Sig &g) {        // the sheet 4 equations
  bool S0 = g.s0, S1 = g.s1, wok = position < 4, eok = position > 0;
  bool DGW = g.d && g.ws && wok, DGE = g.d && g.es && eok;
  bool X1 = S0 ? 1 : DGW, X2 = S0 ? done : DGE, Y1 = !S0 && done;
  bool NS0 = S1 ? Y1 : X1, NS1 = S1 ? !S0 : X2;
  return NS1 * 2 + NS0;
}

void checkLogic(const Sig &g) {
  int s = g.s1 * 2 + g.s0, ns = g.ns1 * 2 + g.ns0;
  bool cwOk = g.cw == (s == 1), ccwOk = g.ccw == (s == 2), solOk = g.sol == (s == 1 || s == 2);
  int exp = expectedNS(g);
  int sig = (s << 8) | (ns << 6) | (exp << 4) | (cwOk << 2) | (ccwOk << 1) | solOk;
  if (cwOk && ccwOk && solOk && ns == exp) { lastMismatch = -1; return; }
  if (sig == lastMismatch) return;     // same problem still there: don't repeat
  lastMismatch = sig;
  if (!errAllowed(E_CHECK)) return;
  stamp(); Serial.print("CHECK FAILED in "); Serial.print(stateName(s)); Serial.print(": ");
  if (!cwOk) Serial.print("CW wrong (U10 gate 1)  ");
  if (!ccwOk) Serial.print("CCW wrong (U10 gate 2)  ");
  if (!solOk) Serial.print("SOL wrong (U5 section 3)  ");
  if (ns != exp) { Serial.print("NS="); Serial.print(ns >> 1); Serial.print(ns & 1);
                   Serial.print(" but equations give "); Serial.print(exp >> 1); Serial.print(exp & 1); }
  Serial.println();
}

void doReset() {                      // pulse RST so U4 clears to IDLE, and restart the motor side
  position = START_POS; done = false; mode = WAITING;
  digitalWrite(PIN_DONE, LOW); setLimits();
  digitalWrite(PIN_RST, HIGH); delay(50); digitalWrite(PIN_RST, LOW);
  lastNsLow = -1; lastMismatch = -1;
  shownState = shownD = shownLight = -1; lightCandidate = -1;
  stamp(); Serial.print("Reset: RST pulsed, position = "); Serial.println(position);
}

void motorSide(const Sig &g) {        // what the real Arduino sketch will do, minus the motor
  switch (mode) {
    case WAITING:
      if (g.cw && g.ccw) {               // counted once each time it starts, not every loop
        if (!bothHigh && errAllowed(E_BOTH)) { stamp(); Serial.println("ERROR: CW and CCW both high (waiting until only one is high)"); }
        bothHigh = true; break;
      }
      bothHigh = false;
      if (g.cw || g.ccw) {
        dir = g.cw ? +1 : -1;
        if (((dir > 0 && position == 4) || (dir < 0 && position == 0)) && errAllowed(E_LIMIT)) {
          stamp(); Serial.println("LIMIT ERROR: logic asked to move past the end (check WOK/EOK gates in U8)");
        }
        stamp(); Serial.print(dir > 0 ? "Move WEST requested" : "Move EAST requested");
        Serial.print(" (from position "); Serial.print(position); Serial.println(")");
        t0 = millis(); mode = MOVING;
      }
      break;
    case MOVING:
      if (!g.cw && !g.ccw) {
        if (errAllowed(E_DROP)) { stamp(); Serial.println("ERROR: request dropped before DONE"); }
        mode = WAITING; break;
      }
      if (!holdMove && millis() - t0 >= MOVE_MS) {
        position = constrain(position + dir, 0, 4);
        setLimits(); done = true; digitalWrite(PIN_DONE, HIGH); outputsChanged();
        moves++;
        stamp(); Serial.print("Move finished, position = "); Serial.print(position); Serial.println(" (DONE = 1)");
        mode = DONE_HIGH;
      }
      break;
    case DONE_HIGH:
      if (!g.cw && !g.ccw) { t0 = millis(); mode = HOLDING; }
      break;
    case HOLDING:
      if (millis() - t0 >= HOLD_MS) {
        done = false; digitalWrite(PIN_DONE, LOW); outputsChanged(); mode = WAITING;
        if (verbose) { stamp(); Serial.println("DONE = 0, ready for the next move"); }
      }
      break;
  }
}

void quietEvents(const Sig &g) {      // one line per real event
  int s = g.s1 * 2 + g.s0;
  if (!g.p && s != shownState) {      // state only changes on a clock edge; read it between edges
    stamp(); Serial.print("State: ");
    if (shownState >= 0) { Serial.print(stateName(shownState)); Serial.print(" -> "); }
    Serial.println(stateName(s));
    shownState = s;
  }
  if (g.d != shownD) {
    stamp(); Serial.println(g.d ? "Window OPEN (D=1): moves allowed" : "Window closed (D=0)");
    shownD = g.d;
  }
  // Q1 powers the light sensors only while D=1; with D=0, E/W/ES/WS are meaningless, so skip them
  if (!g.d) { lightCandidate = -1; shownLight = -1; return; }
  int light = g.es * 2 + g.ws;        // synchronized light, printed only after it settles
  if (light != lightCandidate) { lightCandidate = light; lightSince = millis(); }
  else if (light != shownLight && millis() - lightSince >= LIGHT_SETTLE_MS) {
    stamp(); Serial.print("Light: "); Serial.println(lightName(light));
    shownLight = light;
  }
}

void summary() {
  stamp();
  Serial.print("-- "); Serial.print(stateName(now.s1 * 2 + now.s0));
  Serial.print(" | light: "); Serial.print(!now.d ? "sensors off (D=0)" : shownLight >= 0 ? lightName(shownLight) : "settling");
  Serial.print(" | D="); Serial.print(now.d);
  Serial.print(" | pos="); Serial.print(position);
  Serial.print(" | moves="); Serial.print(moves);
  Serial.print(" | clock "); Serial.print(pEdges * 1000.0 / SUMMARY_MS, 1); Serial.print(" Hz");
  Serial.print(" | comparator flicker: "); Serial.print(ewFlips);
  bool any = false;
  for (int e = 0; e < E_COUNT; e++) {
    if (errHidden[e]) {
      Serial.print(any ? ", " : " | repeats hidden: ");
      Serial.print(errName[e]); Serial.print(" x"); Serial.print(errHidden[e]);
      errHidden[e] = 0; any = true;
    }
  }
  Serial.println();
  pEdges = 0; ewFlips = 0;
}

void pinScan() {                      // which header pins are toggling (clocks) and which are steady
  stamp(); Serial.println("Pin scan (2 s). Toggles about 30-40 with ~50% high = a clock (P or PN); 0 = steady. Unused pins float, so ignore small random counts there.");
  const char *expect[54] = {0};
  expect[30] = "ES"; expect[31] = "WS"; expect[32] = "P (should toggle)"; expect[33] = "D";
  expect[40] = "CW"; expect[41] = "CCW"; expect[42] = "SOL";
  expect[44] = "PN (should toggle)"; expect[45] = "E"; expect[46] = "W";
  expect[50] = "S0"; expect[51] = "S1"; expect[52] = "NS0"; expect[53] = "NS1";
  int toggles[54] = {0}, last[54]; long ones[54] = {0};
  for (int p = 22; p <= 53; p++) last[p] = digitalRead(p);
  unsigned long t = millis(); long samples = 0;
  while (millis() - t < 2000) {
    for (int p = 22; p <= 53; p++) {
      if (p >= 34 && p <= 37) continue;
      int v = digitalRead(p);
      if (v != last[p]) { toggles[p]++; last[p] = v; }
      ones[p] += v;
    }
    samples++;
  }
  for (int p = 22; p <= 53; p++) {
    if (p >= 34 && p <= 37) continue;
    if (!expect[p] && toggles[p] == 0) continue;           // unused and quiet: skip
    Serial.print("  pin "); Serial.print(p); Serial.print(": ");
    Serial.print(expect[p] ? expect[p] : "(not used)");
    Serial.print("  toggles="); Serial.print(toggles[p]);
    Serial.print("  high "); Serial.print((int)(100L * ones[p] / samples)); Serial.println("% of the time");
  }
}

void setup() {
  Serial.begin(115200);
  const byte ins[] = {PIN_ES, PIN_WS, PIN_P, PIN_D, PIN_PN, PIN_E, PIN_W, PIN_CW, PIN_CCW, PIN_SOL,
                      PIN_S0, PIN_S1, PIN_NS0, PIN_NS1};
  for (byte p : ins) pinMode(p, INPUT);
  pinMode(PIN_DONE, OUTPUT); pinMode(PIN_WOK, OUTPUT); pinMode(PIN_EOK, OUTPUT);
  pinMode(PIN_RST, OUTPUT); digitalWrite(PIN_RST, LOW);
  digitalWrite(PIN_DONE, LOW);
  setLimits();
  Serial.println("Tracker logic test. Shine light on one sensor during a D window to start a move.");
  Serial.println("Quiet mode: events + a summary every 10 s. Type v for every signal change, s for a status line.");
  doReset();                           // power-up reset (the job C4/R10 will do on the real board)
  prev = readAll();
  printLine(prev);
  lastSummaryAt = millis();
}

void loop() {
  now = readAll();

  // clock: track NS while P is low, check the state register on each rising edge
  if (!now.p) {
    int ns = now.ns1 * 2 + now.ns0;
    if (ns != lastNsLow) { lastNsLow = ns; nsChangedAt = micros(); }
  }
  if (now.p && !prev.p) {
    pEdges++;
    delayMicroseconds(50);
    Sig after = readAll();
    int s = after.s1 * 2 + after.s0;
    bool settled = micros() - nsChangedAt > 2000;     // NS steady for 2 ms before the edge
    if (lastNsLow >= 0 && settled && s != lastNsLow && errAllowed(E_REG)) {
      stamp(); Serial.print("STATE REGISTER ERROR: NS was "); Serial.print(lastNsLow >> 1); Serial.print(lastNsLow & 1);
      Serial.print(" but U4 loaded "); Serial.print(after.s1); Serial.println(after.s0);
    }
  }

  if (now.d && prev.d && (now.e != prev.e || now.w != prev.w)) ewFlips++;   // only while the sensors are on

  motorSide(now);
  // compare with the equations between clock edges, only when two reads in a row agree
  // and DONE/WOK/EOK haven't just changed (so a signal caught mid-change isn't reported)
  if (!now.p && memcmp(&now, &prev, sizeof(Sig)) == 0 && micros() - outChangedAt > 2000) checkLogic(now);

  if (verbose) {                       // old behaviour: every non-clock change
    bool changed = now.es != prev.es || now.ws != prev.ws || now.e != prev.e || now.w != prev.w || now.d != prev.d ||
                   now.cw != prev.cw || now.ccw != prev.ccw || now.sol != prev.sol || now.s0 != prev.s0 ||
                   now.s1 != prev.s1 || now.ns0 != prev.ns0 || now.ns1 != prev.ns1;
    if (changed) printLine(now);
  } else {
    quietEvents(now);
  }
  prev = now;

  if (millis() - lastSummaryAt >= SUMMARY_MS) { summary(); lastSummaryAt = millis(); }

  if (Serial.available()) {
    char c = Serial.read();
    if (c >= '0' && c <= '4') { position = c - '0'; setLimits(); stamp(); Serial.print("Position set to "); Serial.println(position); }
    else if (c == 's') printLine(readAll());
    else if (c == 'r') { doReset(); prev = readAll(); }
    else if (c == 'h') { holdMove = !holdMove; stamp();
                         Serial.println(holdMove ? "HOLD ON: the next move will stay in its STEP state (type h again to finish it)"
                                                 : "HOLD OFF: moves finish normally"); }
    else if (c == 'p') pinScan();
    else if (c == 'v') { verbose = !verbose; stamp(); Serial.println(verbose ? "Verbose ON (every signal change)" : "Verbose OFF (events only)"); }
  }
}
