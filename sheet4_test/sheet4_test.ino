// Sheet 4 test: state register + next-state logic (U4, U5, U6, U8, U10)
// The Arduino drives every input the real circuit would (ES, WS, P, D, DONE, WOK, EOK, RST),
// reads CW, CCW, SOL, and compares them with a software model of the same equations.
//
// Serial Monitor: 9600 baud. Type a letter + Enter:
//   t = run the automatic tests (scripted + random)      s = show inputs/outputs now
//   e / w / d / n / o / k = toggle ES / WS / D / DONE / WOK / EOK
//   c = one clock pulse on P                              r = reset pulse on RST

// ---------------- pins (any free digital pins work; change here if needed)
// Arduino OUTPUTS -> logic inputs
const byte P_ES = 30, P_WS = 31, P_P = 32, P_D = 33, P_DONE = 34, P_WOK = 35, P_EOK = 36, P_RST = 37;
// logic outputs -> Arduino INPUTS
const byte P_CW = 40, P_CCW = 41, P_SOL = 42;
// Optional: wire U4 pin 1 (S0) -> 43 and U4 pin 13 (S1) -> 44 and set this to 1.
// Without them, IDLE and LOCK look the same (all outputs 0), so only the next clock tells them apart.
#define READ_STATE 0
const byte P_S0 = 43, P_S1 = 44;

// ---------------- model
struct Inputs { bool es, ws, d, done, wok, eok; };
Inputs in = {0, 0, 0, 0, 1, 1};     // start: nothing brighter, window closed, room both ways
byte model = 0;                     // S1S0: 0 IDLE, 1 STEP_CW, 2 STEP_CCW, 3 LOCK
int passes = 0, fails = 0;

const char *stateName(byte s) {
  switch (s) { case 0: return "IDLE"; case 1: return "STEP_CW"; case 2: return "STEP_CCW"; default: return "LOCK"; }
}

byte nextState(byte s, Inputs i) {  // the same equations as sheet 4
  bool S0 = s & 1, S1 = (s >> 1) & 1;
  bool GW = i.ws && i.wok, GE = i.es && i.eok;
  bool DGW = i.d && GW, DGE = i.d && GE;
  bool X1 = S0 ? 1 : DGW;
  bool X2 = S0 ? i.done : DGE;
  bool Y1 = !S0 && i.done;
  bool NS0 = S1 ? Y1 : X1;
  bool NS1 = S1 ? !S0 : X2;
  return (NS1 << 1) | NS0;
}

// ---------------- hardware helpers
void applyInputs() {
  digitalWrite(P_ES, in.es);   digitalWrite(P_WS, in.ws);  digitalWrite(P_D, in.d);
  digitalWrite(P_DONE, in.done); digitalWrite(P_WOK, in.wok); digitalWrite(P_EOK, in.eok);
  delay(2);                         // CMOS settles in well under a microsecond; 2 ms is generous
}

void clockPulse() {                 // inputs are set while P is low; the state changes on the rising edge
  digitalWrite(P_P, HIGH); delay(2);
  digitalWrite(P_P, LOW);  delay(2);
}

void printIO() {
  Serial.print("  in: ES="); Serial.print(in.es); Serial.print(" WS="); Serial.print(in.ws);
  Serial.print(" D="); Serial.print(in.d); Serial.print(" DONE="); Serial.print(in.done);
  Serial.print(" WOK="); Serial.print(in.wok); Serial.print(" EOK="); Serial.print(in.eok);
  Serial.print("   out: CW="); Serial.print(digitalRead(P_CW)); Serial.print(" CCW="); Serial.print(digitalRead(P_CCW));
  Serial.print(" SOL="); Serial.print(digitalRead(P_SOL));
#if READ_STATE
  Serial.print(" S1S0="); Serial.print(digitalRead(P_S1)); Serial.print(digitalRead(P_S0));
#endif
  Serial.println();
}

bool check(const char *what, bool quiet = false) {
  bool S0 = model & 1, S1 = (model >> 1) & 1;
  bool eCW = !S1 && S0, eCCW = S1 && !S0, eSOL = S1 ^ S0;
  bool cw = digitalRead(P_CW), ccw = digitalRead(P_CCW), sol = digitalRead(P_SOL);
  bool ok = (cw == eCW) && (ccw == eCCW) && (sol == eSOL);
#if READ_STATE
  ok = ok && (digitalRead(P_S0) == S0) && (digitalRead(P_S1) == S1);
#endif
  if (ok) passes++; else fails++;
  if (!ok || !quiet) {
    Serial.print(ok ? "[PASS] " : "[FAIL] "); Serial.print(what);
    Serial.print("  -> expected "); Serial.print(stateName(model));
    Serial.print(" (CW="); Serial.print(eCW); Serial.print(" CCW="); Serial.print(eCCW);
    Serial.print(" SOL="); Serial.print(eSOL); Serial.println(")");
    if (!ok) printIO();
  }
  return ok;
}

bool step(const char *what, bool quiet = false) {   // set inputs, clock once, compare
  applyInputs();
  clockPulse();
  model = nextState(model, in);
  return check(what, quiet);
}

bool resetPulse(const char *what) {
  digitalWrite(P_RST, HIGH); delay(10);
  model = 0;
  bool ok = check(what);            // checked WHILE RST is high: reset must not wait for the clock
  digitalWrite(P_RST, LOW); delay(10);
  return ok;
}

void setIn(bool es, bool ws, bool d, bool done, bool wok, bool eok) { in = {es, ws, d, done, wok, eok}; }

// ---------------- automatic tests
void scriptedTests() {
  Serial.println("\n--- Scripted tests ---");
  setIn(0, 0, 0, 0, 1, 1); applyInputs();
  resetPulse("reset -> IDLE");

  setIn(0, 1, 0, 0, 1, 1); step("west brighter but window closed: stays IDLE");
  setIn(0, 0, 1, 0, 1, 1); step("window open but no side brighter: stays IDLE");

  // west move
  setIn(0, 1, 1, 0, 1, 1); step("west brighter + window + WOK: IDLE -> STEP_CW");
  setIn(0, 0, 0, 0, 1, 1); step("no DONE yet: stays STEP_CW");
  step("still no DONE: stays STEP_CW");
  setIn(0, 0, 0, 1, 1, 1); step("DONE: STEP_CW -> LOCK");
  step("LOCK -> IDLE (even with DONE still high)");
  setIn(0, 0, 0, 0, 1, 1); step("idle stays idle");

  // east move
  setIn(1, 0, 1, 0, 1, 1); step("east brighter + window + EOK: IDLE -> STEP_CCW");
  setIn(1, 0, 1, 0, 1, 1); step("no DONE yet: stays STEP_CCW");
  setIn(0, 0, 0, 1, 1, 1); step("DONE: STEP_CCW -> LOCK");
  setIn(0, 0, 0, 0, 1, 1); step("LOCK -> IDLE");

  // travel limits
  setIn(0, 1, 1, 0, 0, 1); step("west brighter but WOK=0 (west end): stays IDLE");
  setIn(1, 0, 1, 0, 1, 0); step("east brighter but EOK=0 (east end): stays IDLE");
  setIn(0, 1, 1, 0, 0, 0); step("Arduino off (WOK=EOK=0): stays IDLE");

  // reset in the middle of a move
  setIn(0, 1, 1, 0, 1, 1); step("start another west move: STEP_CW");
  setIn(0, 0, 0, 0, 1, 1); applyInputs();
  resetPulse("reset during STEP_CW -> IDLE immediately, no clock needed");
}

void randomTests(int n) {
  Serial.print("\n--- Random test: "); Serial.print(n); Serial.println(" clocks (only failures are printed) ---");
  int before = fails;
  setIn(0, 0, 0, 0, 1, 1); applyInputs(); resetPulse("reset before random test");
  for (int i = 0; i < n; i++) {
    in.es = random(4) == 0; in.ws = random(4) == 0; in.d = random(2);
    in.done = random(3) == 0; in.wok = random(5) != 0; in.eok = random(5) != 0;
    char msg[40]; snprintf(msg, sizeof msg, "random clock %d", i + 1);
    if (!step(msg, true)) {         // resync after a failure so one fault doesn't cascade
      setIn(0, 0, 0, 0, 1, 1); applyInputs(); resetPulse("resync");
    }
  }
  Serial.print("Random test failures: "); Serial.println(fails - before);
}

void runAll() {
  passes = fails = 0;
  scriptedTests();
  randomTests(400);
  Serial.print("\n=== TOTAL: "); Serial.print(passes); Serial.print(" pass, ");
  Serial.print(fails); Serial.println(fails ? " FAIL  <- see the [FAIL] lines above" : " fail. Sheet 4 works.");
}

// ---------------- setup / loop
void setup() {
  byte outs[] = {P_ES, P_WS, P_P, P_D, P_DONE, P_WOK, P_EOK, P_RST};
  for (byte p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(P_CW, INPUT); pinMode(P_CCW, INPUT); pinMode(P_SOL, INPUT);
  pinMode(P_S0, INPUT); pinMode(P_S1, INPUT);
  randomSeed(analogRead(A0));

  Serial.begin(9600);
  Serial.println("Sheet 4 state-machine tester");
  Serial.println("t = run tests, s = show, e/w/d/n/o/k = toggle ES/WS/D/DONE/WOK/EOK, c = clock, r = reset");
  applyInputs();
  resetPulse("power-up reset");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 't': runAll(); break;
    case 's': Serial.print("model state: "); Serial.println(stateName(model)); printIO(); break;
    case 'e': in.es = !in.es;     applyInputs(); printIO(); break;
    case 'w': in.ws = !in.ws;     applyInputs(); printIO(); break;
    case 'd': in.d = !in.d;       applyInputs(); printIO(); break;
    case 'n': in.done = !in.done; applyInputs(); printIO(); break;
    case 'o': in.wok = !in.wok;   applyInputs(); printIO(); break;
    case 'k': in.eok = !in.eok;   applyInputs(); printIO(); break;
    case 'c': clockPulse(); model = nextState(model, in); check("manual clock"); printIO(); break;
    case 'r': resetPulse("manual reset"); printIO(); break;
    default: break;                 // ignore Enter / newline
  }
}
