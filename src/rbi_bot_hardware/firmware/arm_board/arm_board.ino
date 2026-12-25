// UNTESTED ON HARDWARE. rbi_bot arm board: ESP32 DevKitC, four closed-loop stepper drivers (STEP/DIR/ALARM) and two Feetech ST3215
// servos for the gripper. Library "FastAccelStepper". USB serial to the Raspberry Pi, 460800 baud.
//   in : A q1 q2 q3 q4 front rear       wanted places in rad and m
//        H 1                            "the arm lies in its driving pose now": sets the places. Without it the arm does not move
//   out: J ms q1 q2 q3 q4 front rear state     50 times a second
//        state: 1 no commands, 2 e-stop button, 4 motor fault, 8 place not known yet, 16 gripper does not answer (they add up)
// When commands stay away the arm stops at its last place and holds it. Joints 2 and 3 need motors with a brake or a self-locking gear:
// otherwise the arm falls when the power goes.
#include <FastAccelStepper.h>
#include "link.h"

// ---- change these to your robot
const int STEP_PIN[4] = {25, 26, 27, 14}, DIR_PIN[4] = {18, 19, 21, 22}, ALARM_PIN[4] = {32, 33, 34, 35};
const bool ALARM_LEVEL = LOW;                                 // level of the alarm wire when the driver has a fault
const int ENABLE_PIN = 23, STOP_PIN = 13;                     // e-stop button, second contact to GND; open = pressed
const int SERVO_RX = 16, SERVO_TX = 17;                       // to the bus servo adapter
const float STEPS[4] = {1600 * 100, 1600 * 100, 1600 * 100, 1600 * 50};   // steps for one turn of the JOINT
const float SIGN[4] = {1, 1, 1, 1};
const float FINGER_ZERO[2] = {2048, 2048};                    // servo place with the finger open
const float FINGER_SCALE[2] = {4096 / 0.0942f, 4096 / 0.0942f};           // servo steps per metre: pinion of 15 mm radius
const int GRIP = 300;                                         // of 1000: strongest push of the servos
// ---- limits, the same as in the safety node
const float LOW_END[6] = {-3.1, -1.2, -1.5, -1.8, -0.0504, 0.0}, HIGH_END[6] = {3.1, 1.2, 1.5, 1.8, 0.0, 0.0504};
const float STOW[4] = {0.0, -1.1, 0.4, -0.1};
const float SPEED = 0.7, ACCELERATION = 3.0;                  // rad/s, rad/s2
const unsigned long TIMEOUT = 500;

FastAccelStepperEngine engine;
FastAccelStepper * joint[4];
float finger[2];
int silent = 0;
unsigned long heard = 0, lastTick = 0;
bool known = false, held = true;
char line[128];
int length = 0;

long steps(int i, float q) {return lroundf(q / TWO_PI * STEPS[i] * SIGN[i]);}
float angle(int i) {return joint[i]->getCurrentPosition() / STEPS[i] * SIGN[i] * TWO_PI;}

void servoSend(int id, int instruction, const uint8_t * data, int n)
{
  uint8_t p[24] = {0xFF, 0xFF, (uint8_t)id, (uint8_t)(n + 2), (uint8_t)instruction};
  memcpy(p + 5, data, n);
  uint8_t s = 0;
  for (int i = 2; i < 5 + n; ++i) {s += p[i];}
  p[5 + n] = ~s;
  while (Serial2.available()) {Serial2.read();}
  Serial2.write(p, 6 + n);
}

void servoWrite(int id, int place)
{
  place = constrain(place, 0, 4095);
  const uint8_t d[] = {42, (uint8_t)place, (uint8_t)(place >> 8), 0, 0, 0xE8, 0x03};     // place, time, speed 1000
  servoSend(id, 3, d, sizeof(d));
}

void servoSetup(int id)
{
  const uint8_t strength[] = {48, (uint8_t)GRIP, (uint8_t)(GRIP >> 8)}, on[] = {40, 1};
  servoSend(id, 3, strength, sizeof(strength));
  delay(5);
  servoSend(id, 3, on, sizeof(on));
  delay(5);
}

bool servoRead(int id, int & place)
{
  const uint8_t d[] = {56, 2};
  servoSend(id, 2, d, sizeof(d));
  uint8_t r[8];
  Serial2.setTimeout(4);
  if (Serial2.readBytes(r, 8) != 8 || r[0] != 0xFF || r[1] != 0xFF || r[2] != id) {return false;}
  uint8_t s = 0;
  for (int i = 2; i < 7; ++i) {s += r[i];}
  if ((uint8_t)~s != r[7]) {return false;}
  place = r[5] | (r[6] << 8);
  return true;
}

void setup()
{
  Serial.begin(460800);
  Serial2.begin(1000000, SERIAL_8N1, SERVO_RX, SERVO_TX);
  pinMode(STOP_PIN, INPUT_PULLUP);
  engine.init();
  for (int i = 0; i < 4; ++i) {
    pinMode(ALARM_PIN[i], INPUT);
    joint[i] = engine.stepperConnectToPin(STEP_PIN[i]);
    if (!joint[i]) {while (true) {Serial.println("no stepper channel"); delay(1000);}}
    joint[i]->setDirectionPin(DIR_PIN[i]);
    joint[i]->setSpeedInHz((uint32_t)(SPEED / TWO_PI * STEPS[i]));
    joint[i]->setAcceleration((int32_t)(ACCELERATION / TWO_PI * STEPS[i]));
  }
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, HIGH);
  delay(200);
  servoSetup(1);
  servoSetup(2);
}

void listen(bool blocked)
{
  while (Serial.available()) {
    const char c = Serial.read();
    if (c != '\n') {
      if (length < (int)sizeof(line) - 1) {line[length++] = c;} else {length = 0;}
      continue;
    }
    line[length] = 0;
    char copy[sizeof(line)];
    strcpy(copy, line);
    float v[6];
    if (length && linkRead(line, 'A', v, 6) == 6) {
      heard = millis();
      if (known && !blocked) {
        held = false;
        for (int i = 0; i < 4; ++i) {joint[i]->moveTo(steps(i, constrain(v[i], LOW_END[i], HIGH_END[i])));}
        for (int i = 0; i < 2; ++i) {
          servoWrite(i + 1, lroundf(FINGER_ZERO[i] + constrain(v[4 + i], LOW_END[4 + i], HIGH_END[4 + i]) * FINGER_SCALE[i]));
        }
      }
    } else if (length && linkRead(copy, 'H', v, 1) == 1 && !blocked) {
      for (int i = 0; i < 4; ++i) {joint[i]->forceStopAndNewPosition(steps(i, STOW[i]));}
      known = true;
    }
    length = 0;
  }
}

void loop()
{
  const bool stopped = digitalRead(STOP_PIN) == HIGH;
  bool alarm = false;
  for (int i = 0; i < 4; ++i) {alarm = alarm || digitalRead(ALARM_PIN[i]) == ALARM_LEVEL;}
  if (stopped || alarm) {known = false;}        // steps may be lost: put the arm in its driving pose and send H again
  listen(stopped || alarm);
  const unsigned long now = millis();
  const bool late = now - heard > TIMEOUT;
  if ((late || stopped || alarm) && !held) {
    for (int i = 0; i < 4; ++i) {joint[i]->stopMove();}
    held = true;
  }
  if (now - lastTick < 20) {return;}
  lastTick = now;
  bool good = true;
  for (int i = 0; i < 2; ++i) {
    int p;
    if (servoRead(i + 1, p)) {finger[i] = (p - FINGER_ZERO[i]) / FINGER_SCALE[i];} else {good = false;}
  }
  silent = good ? 0 : min(silent + 1, 100);
  const int state = (late ? 1 : 0) + (stopped ? 2 : 0) + (alarm ? 4 : 0) + (known ? 0 : 8) + (silent > 10 ? 16 : 0);
  char out[160];
  const int n = snprintf(out, sizeof(out) - 6, "J %lu %.4f %.4f %.4f %.4f %.5f %.5f %d", now, angle(0), angle(1), angle(2), angle(3),
    finger[0], finger[1], state);
  snprintf(out + n, 6, "*%02X\n", linkSum(out, n));
  Serial.print(out);
}
