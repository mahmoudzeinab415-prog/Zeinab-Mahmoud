/*
  SCARA robot (RPRR) - Milestone 3 control firmware
  --------------------------------------------------
  Hardware (HowToMechatronics wiring):
    Arduino UNO + CNC Shield V3 + 4x A4988 drivers (1/4 microstep, jumpers on MS2)
    NEMA17 steppers, MG996R gripper servo, 4 limit switches (normally closed)

  Joint variables (same as our DH table, Milestone 2):
    q1 [deg] base revolute      (X driver)   20:1 belt reduction
    q2 [mm]  prismatic Z        (A driver)   8 mm lead screw
    q3 [deg] elbow revolute     (Y driver)   16:1 belt reduction
    q4 [deg] wrist revolute     (Z driver)   4.5:1 belt reduction

  Kinematics (Milestone 2):
    x = -L2 cos q1 - L3 cos(q1+q3)
    y = -L2 sin q1 - L3 sin(q1+q3)
    z =  L1 + q2 - L4
    phi = q1 + q3 + q4 + 180

  Serial commands (115200 baud, newline terminated):
    HOME                      home all joints with the limit switches
    J q1 q2 q3 q4 T           joint-space move (quintic) to q1..q4 in T seconds
    P x y z phi T             task-space straight-line move (quintic time scaling + IK)
    TRAJ1                     run the Milestone 3 task-space demo trajectory
    TRAJ2                     run the Milestone 3 joint-space demo trajectory
    G angle                   gripper servo angle (0..180)
    OPEN / CLOSE              open / close the gripper
    WHERE                     print joint values and FK position
    LOG 0/1                   turn CSV logging of each setpoint off/on

  Everything marked  >>> CALIBRATE  must be checked on the real robot.

  Libraries: AccelStepper, Servo
*/

#include <AccelStepper.h>
#include <Servo.h>
#include <math.h>

// ---------------- Geometry (mm) from Milestone 2 DH table ---------------
const float L1 = 430.0;
const float L2 = 217.0;
const float L3 = 144.0;
const float L4 = 77.5;

// ---------------- Pins (CNC shield V3, HowToMechatronics diagram) -------
// AccelStepper(DRIVER, STEP, DIR)
AccelStepper stJ1(AccelStepper::DRIVER, 2, 5);    // X slot  -> q1 base
AccelStepper stJ3(AccelStepper::DRIVER, 3, 6);    // Y slot  -> q3 elbow
AccelStepper stJ4(AccelStepper::DRIVER, 4, 7);    // Z slot  -> q4 wrist
AccelStepper stJ2(AccelStepper::DRIVER, 12, 13);  // A slot  -> q2 vertical (Z axis)
const int PIN_ENABLE = 8;

const int LIM_J1 = 11;   // >>> CALIBRATE: limit switch pins as wired
const int LIM_J3 = 10;
const int LIM_J4 = 9;
const int LIM_J2 = A3;
const int PIN_GRIPPER = A0;
Servo gripper;

// ---------------- Steps per unit (1/4 microstep: 800 steps/motor rev) --
const float STEPS_J1 = 800.0 * 20.0 / 360.0;  // 44.444 steps/deg
const float STEPS_J2 = 800.0 / 8.0;           // 100    steps/mm
const float STEPS_J3 = 800.0 * 16.0 / 360.0;  // 35.556 steps/deg
const float STEPS_J4 = 800.0 * 4.5 / 360.0;   // 10     steps/deg

// Direction signs: +1 or -1 so that a positive joint value matches the DH sign
const int DIR_J1 = 1, DIR_J2 = 1, DIR_J3 = 1, DIR_J4 = 1;   // >>> CALIBRATE

// Joint value at the limit switch (what the robot is at after homing)
const float HOME_Q1 = -90.0;   // deg  >>> CALIBRATE
const float HOME_Q2 = 250.0;   // mm   >>> CALIBRATE (switch at the top of the rails)
const float HOME_Q3 = -150.0;  // deg  >>> CALIBRATE
const float HOME_Q4 = -170.0;  // deg  >>> CALIBRATE
// Direction each motor turns (in steps) to reach its switch
const int HOMEDIR_J1 = -1, HOMEDIR_J2 = 1, HOMEDIR_J3 = -1, HOMEDIR_J4 = -1;  // >>> CALIBRATE

// Joint limits
const float Q1_MIN = -150, Q1_MAX = 150;
const float Q2_MIN = 0,    Q2_MAX = 250;
const float Q3_MIN = -150, Q3_MAX = 150;
const float Q4_MIN = -170, Q4_MAX = 170;

// Ready pose after homing
const float READY[4] = {0.0, 150.0, 0.0, 0.0};

// Gripper
const int GRIP_OPEN = 30, GRIP_CLOSED = 110;  // >>> CALIBRATE

// Trajectory timing
const unsigned long DT_MS = 20;   // setpoint update period (50 Hz)
int ELBOW = 1;                    // +1 / -1 : sign used for sin(q3) in IK
bool logOn = true;
bool homed = false;

float qNow[4] = {0, 0, 0, 0};     // last commanded joint values (deg, mm, deg, deg)

// =====================================================================
//                         Kinematics
// =====================================================================
float d2r(float d) { return d * PI / 180.0; }
float r2d(float r) { return r * 180.0 / PI; }

void forwardKin(const float q[4], float p[4]) {
  float q1 = d2r(q[0]), q13 = d2r(q[0] + q[2]);
  p[0] = -L2 * cos(q1) - L3 * cos(q13);
  p[1] = -L2 * sin(q1) - L3 * sin(q13);
  p[2] = L1 + q[1] - L4;
  p[3] = q[0] + q[2] + q[3] + 180.0;
}

// wrap to (-180, 180]
float wrap180(float a) {
  while (a > 180.0) a -= 360.0;
  while (a <= -180.0) a += 360.0;
  return a;
}

// returns false if the point is out of reach.
// q1 and q4 are chosen as the 360-degree equivalent closest to qPrev (no jumps).
bool inverseKin(const float p[4], float q[4], const float qPrev[4]) {
  float x = p[0], y = p[1], z = p[2], phi = p[3];
  float c3 = (x * x + y * y - L2 * L2 - L3 * L3) / (2.0 * L2 * L3);
  if (c3 > 1.0 || c3 < -1.0) return false;
  float s3 = ELBOW * sqrt(1.0 - c3 * c3);
  float q3 = atan2(s3, c3);
  float q1 = atan2(-y, -x) - atan2(L3 * s3, L2 + L3 * c3);
  q[0] = r2d(q1);
  q[1] = z - L1 + L4;
  q[2] = r2d(q3);
  q[3] = phi - 180.0 - q[0] - q[2];
  q[0] += 360.0 * round((qPrev[0] - q[0]) / 360.0);
  q[3] += 360.0 * round((qPrev[3] - q[3]) / 360.0);
  return true;
}

bool withinLimits(const float q[4]) {
  return q[0] >= Q1_MIN && q[0] <= Q1_MAX && q[1] >= Q2_MIN && q[1] <= Q2_MAX &&
         q[2] >= Q3_MIN && q[2] <= Q3_MAX && q[3] >= Q4_MIN && q[3] <= Q4_MAX;
}

// =====================================================================
//                         Trajectory helpers
// =====================================================================
// Quintic time scaling: s(0)=0, s(T)=1, zero velocity and acceleration at both ends
float quintic(float tau) {           // tau = t/T in [0,1]
  if (tau <= 0) return 0;
  if (tau >= 1) return 1;
  return 10 * pow(tau, 3) - 15 * pow(tau, 4) + 6 * pow(tau, 5);
}

long jointToSteps(int j, float v) {
  switch (j) {
    case 0: return lround(DIR_J1 * v * STEPS_J1);
    case 1: return lround(DIR_J2 * v * STEPS_J2);
    case 2: return lround(DIR_J3 * v * STEPS_J3);
    default: return lround(DIR_J4 * v * STEPS_J4);
  }
}

AccelStepper* motor(int j) {
  switch (j) {
    case 0: return &stJ1;
    case 1: return &stJ2;
    case 2: return &stJ3;
    default: return &stJ4;
  }
}

// Drive all four motors so they arrive at the given joint setpoint in dt seconds
void trackSetpoint(const float q[4], float dt) {
  for (int j = 0; j < 4; j++) {
    AccelStepper* m = motor(j);
    long target = jointToSteps(j, q[j]);
    m->moveTo(target);
    m->setSpeed((target - m->currentPosition()) / dt);
  }
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)(dt * 1000.0)) {
    for (int j = 0; j < 4; j++) motor(j)->runSpeedToPosition();
  }
}

void logLine(float t, const float q[4]) {
  if (!logOn) return;
  float p[4];
  forwardKin(q, p);
  Serial.print(t, 3);
  for (int j = 0; j < 4; j++) { Serial.print(','); Serial.print(q[j], 3); }
  for (int j = 0; j < 4; j++) { Serial.print(','); Serial.print(p[j], 2); }
  Serial.println();
}

// ---------- Joint-space trajectory: each joint follows a quintic --------
bool runJointTraj(const float qEnd[4], float T) {
  if (!withinLimits(qEnd)) { Serial.println(F("ERR joint limits")); return false; }
  float qStart[4];
  for (int j = 0; j < 4; j++) qStart[j] = qNow[j];
  if (logOn) Serial.println(F("t,q1,q2,q3,q4,x,y,z,phi"));
  int n = max(1, (int)(T * 1000.0 / DT_MS));
  for (int k = 1; k <= n; k++) {
    float t = k * T / n;
    float s = quintic(t / T);
    float q[4];
    for (int j = 0; j < 4; j++) q[j] = qStart[j] + s * (qEnd[j] - qStart[j]);
    trackSetpoint(q, T / n);
    for (int j = 0; j < 4; j++) qNow[j] = q[j];
    logLine(t, q);
  }
  Serial.println(F("DONE"));
  return true;
}

// ---------- Task-space trajectory: straight line + quintic time scaling --
bool runTaskTraj(const float pEnd[4], float T) {
  float pStart[4];
  forwardKin(qNow, pStart);
  int n = max(1, (int)(T * 1000.0 / DT_MS));
  // check the whole path first, so the robot never stops halfway
  float qPrev[4];
  for (int j = 0; j < 4; j++) qPrev[j] = qNow[j];
  for (int k = 0; k <= n; k++) {
    float s = quintic((float)k / n), p[4], q[4];
    for (int i = 0; i < 4; i++) p[i] = pStart[i] + s * (pEnd[i] - pStart[i]);
    bool ok = inverseKin(p, q, qPrev);
    for (int j = 0; j < 4; j++) qPrev[j] = q[j];
    if (!ok || !withinLimits(q)) {
      Serial.print(F("ERR path not reachable at s=")); Serial.println(s, 3);
      return false;
    }
  }
  if (logOn) Serial.println(F("t,q1,q2,q3,q4,x,y,z,phi"));
  for (int k = 1; k <= n; k++) {
    float t = k * T / n;
    float s = quintic(t / T), p[4], q[4];
    for (int i = 0; i < 4; i++) p[i] = pStart[i] + s * (pEnd[i] - pStart[i]);
    inverseKin(p, q, qNow);
    trackSetpoint(q, T / n);
    for (int j = 0; j < 4; j++) qNow[j] = q[j];
    logLine(t, q);
  }
  Serial.println(F("DONE"));
  return true;
}

// =====================================================================
//                              Homing
// =====================================================================
void homeJoint(int j, int pin, int dir, float homeValue) {
  AccelStepper* m = motor(j);
  m->setSpeed(dir * 600);                         // slow approach, steps/s
  while (digitalRead(pin) != HIGH) m->runSpeed(); // NC switch -> HIGH when pressed
  m->setCurrentPosition(jointToSteps(j, homeValue));
  qNow[j] = homeValue;
}

void homeAll() {
  Serial.println(F("Homing..."));
  homeJoint(1, LIM_J2, HOMEDIR_J2, HOME_Q2);   // Z first, so the arm clears everything
  homeJoint(3, LIM_J4, HOMEDIR_J4, HOME_Q4);
  homeJoint(2, LIM_J3, HOMEDIR_J3, HOME_Q3);
  homeJoint(0, LIM_J1, HOMEDIR_J1, HOME_Q1);
  homed = true;
  bool old = logOn; logOn = false;
  runJointTraj(READY, 3.0);
  logOn = old;
  Serial.println(F("Homed, at READY pose"));
}

// =====================================================================
//                  Milestone 3 demonstration trajectories
// =====================================================================
// Task space (same values as scara_ms3_trajectories.m):
// straight line A -> B at constant height and gripper orientation, then straight down 100 mm
void demoTaskSpace() {
  float A[4] = {-300.0, -100.0, 500.0, 180.0};
  float B[4] = {-150.0,  250.0, 500.0, 180.0};
  float C[4] = {-150.0,  250.0, 400.0, 180.0};
  float qA[4];
  inverseKin(A, qA, qNow);
  runJointTraj(qA, 4.0);          // get to the start point
  runTaskTraj(B, 6.0);            // straight line in x-y
  runTaskTraj(C, 6.0);            // straight down in z
}

// Joint space: initial configuration -> target configuration, quintic per joint
void demoJointSpace() {
  float qStart[4]  = {-30.0, 100.0,  60.0,  0.0};
  float qTarget[4] = { 60.0, 200.0,  30.0, 45.0};
  runJointTraj(qStart, 4.0);
  runJointTraj(qTarget, 6.0);
}

// =====================================================================
//                          Command parser
// =====================================================================
void printWhere() {
  float p[4];
  forwardKin(qNow, p);
  Serial.print(F("q = "));
  for (int j = 0; j < 4; j++) { Serial.print(qNow[j], 2); Serial.print(' '); }
  Serial.print(F(" | x y z phi = "));
  for (int i = 0; i < 4; i++) { Serial.print(p[i], 1); Serial.print(' '); }
  Serial.println();
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  String cmd = line;
  int sp = line.indexOf(' ');
  if (sp > 0) cmd = line.substring(0, sp);
  cmd.toUpperCase();

  float v[5] = {0, 0, 0, 0, 0};
  int n = 0;
  int pos = sp;
  while (pos > 0 && n < 5) {
    int next = line.indexOf(' ', pos + 1);
    String tok = (next > 0) ? line.substring(pos + 1, next) : line.substring(pos + 1);
    tok.trim();
    if (tok.length()) v[n++] = tok.toFloat();
    pos = next;
  }

  if (cmd == "HOME") { homeAll(); return; }
  if (cmd == "WHERE") { printWhere(); return; }
  if (cmd == "LOG") { logOn = (v[0] != 0); return; }
  if (cmd == "OPEN") { gripper.write(GRIP_OPEN); return; }
  if (cmd == "CLOSE") { gripper.write(GRIP_CLOSED); return; }
  if (cmd == "G") { gripper.write(constrain((int)v[0], 0, 180)); return; }
  if (!homed) { Serial.println(F("ERR send HOME first")); return; }
  if (cmd == "J" && n == 5) { runJointTraj(v, v[4]); return; }
  if (cmd == "P" && n == 5) { runTaskTraj(v, v[4]); return; }
  if (cmd == "TRAJ1") { demoTaskSpace(); return; }
  if (cmd == "TRAJ2") { demoJointSpace(); return; }
  Serial.println(F("ERR unknown command"));
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, LOW);            // enable the A4988 drivers
  pinMode(LIM_J1, INPUT_PULLUP);
  pinMode(LIM_J2, INPUT_PULLUP);
  pinMode(LIM_J3, INPUT_PULLUP);
  pinMode(LIM_J4, INPUT_PULLUP);
  for (int j = 0; j < 4; j++) motor(j)->setMaxSpeed(4000);
  gripper.attach(PIN_GRIPPER, 600, 2500);
  gripper.write(GRIP_OPEN);
  Serial.println(F("SCARA MS3 ready. Send HOME, then TRAJ1 / TRAJ2 / J / P."));
}

void loop() {
  if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));
}