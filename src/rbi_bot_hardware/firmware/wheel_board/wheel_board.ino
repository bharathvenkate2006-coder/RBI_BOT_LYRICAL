// UNTESTED ON HARDWARE. rbi_bot wheel board: ESP32 DevKitC, two DC geared motors with quadrature encoders, MPU6050 IMU.
// Arduino core for ESP32, library "ESP32Encoder". USB serial to the Raspberry Pi, 460800 baud.
//   in : W left right          wanted wheel speeds in rad/s
//   out: S ms left right vl vr gx gy gz ax ay az state     100 times a second; rad, rad/s, m/s2
//        state: 0 good, 1 no commands, 2 e-stop button, 4 motor or encoder fault, 8 no IMU (they add up)
// The motors stop by themselves when commands stay away for 0.3 s, so also when the Pi, its program or the cable fails.
#include <ESP32Encoder.h>
#include <Wire.h>
#include "link.h"

// ---- change these to your robot
const int PWM_PIN[2] = {25, 26}, DIR_PIN[2] = {27, 14};      // left, right: Cytron MDDS30 / MDD20A, one PWM and one DIR per motor
const int ENC_A[2] = {32, 34}, ENC_B[2] = {33, 35};          // 34 and 35 have no pull-ups inside: add 4.7 kOhm to 3.3 V
const int STOP_PIN = 13;                                     // second contact of the e-stop button to GND; open = pressed
const int SDA_PIN = 21, SCL_PIN = 22;
const float COUNTS[2] = {40000, 40000};                      // encoder counts for one turn of the WHEEL (4 x lines x gear ratio)
const float SIGN[2] = {1, -1};                               // -1 where the motor is mounted the other way round
const float TOP_SPEED = 9.0;                                 // rad/s of the wheel at full voltage (0.8 m/s needs 6.7)
const float KP = 0.10, KI = 0.60;                            // part of full voltage per rad/s
// ---- limits
const float MOST = 8.0, RAMP = 14.0;                         // rad/s and rad/s2: braking from 0.8 m/s takes about 0.5 s
const unsigned long TIMEOUT = 300, STUCK = 800;              // ms

ESP32Encoder encoder[2];
float wanted[2], ramped[2], speed[2], sum[2], place[2];
int64_t before[2];
unsigned long heard = 0, lastTick = 0, stuckSince[2];
bool fault = false, imuGood = false;
char line[96];
int length = 0;

void drive(int i, float u)
{
  u = constrain(u, -1.0f, 1.0f);
  digitalWrite(DIR_PIN[i], u * SIGN[i] >= 0 ? HIGH : LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWM_PIN[i], (int)(fabsf(u) * 1023));
#else
  ledcWrite(i, (int)(fabsf(u) * 1023));
#endif
}

void imuWrite(int reg, int value)
{
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(value);
  imuGood = Wire.endTransmission() == 0;
}

bool imuRead(float * v)       // ax ay az gx gy gz
{
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x68, 14) != 14) {return false;}
  int16_t r[7];
  for (int i = 0; i < 7; ++i) {
    const int high = Wire.read();
    r[i] = (int16_t)((high << 8) | Wire.read());
  }
  for (int i = 0; i < 3; ++i) {
    v[i] = r[i] / 16384.0f * 9.80665f;               // +-2 g
    v[3 + i] = r[4 + i] / 65.5f * 0.01745329f;       // +-500 deg/s
  }
  return true;
}

void setup()
{
  for (int i = 0; i < 2; ++i) {
    pinMode(DIR_PIN[i], OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PWM_PIN[i], 20000, 10);
#else
    ledcSetup(i, 20000, 10);
    ledcAttachPin(PWM_PIN[i], i);
#endif
    drive(i, 0);
    encoder[i].attachFullQuad(ENC_A[i], ENC_B[i]);
    encoder[i].clearCount();
  }
  pinMode(STOP_PIN, INPUT_PULLUP);
  Serial.begin(460800);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  Wire.setTimeOut(5);
  imuWrite(0x6B, 1);       // wake up
  imuWrite(0x1A, 3);       // filter 44 Hz
  imuWrite(0x1B, 0x08);    // +-500 deg/s
  imuWrite(0x1C, 0x00);    // +-2 g
}

void listen()
{
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n') {
      line[length] = 0;
      float v[2];
      if (length && linkRead(line, 'W', v, 2) == 2) {
        for (int i = 0; i < 2; ++i) {wanted[i] = constrain(v[i], -MOST, MOST);}
        heard = millis();
        if (v[0] == 0 && v[1] == 0) {fault = false;}      // a stop command clears a fault
      }
      length = 0;
    } else if (length < (int)sizeof(line) - 1) {
      line[length++] = c;
    } else {
      length = 0;
    }
  }
}

void loop()
{
  listen();
  const unsigned long now = millis();
  if (now - lastTick < 10) {return;}
  const float dt = min((now - lastTick) * 0.001f, 0.05f);
  lastTick = now;
  const bool late = now - heard > TIMEOUT, stopped = digitalRead(STOP_PIN) == HIGH;
  for (int i = 0; i < 2; ++i) {
    const int64_t count = encoder[i].getCount();
    const float moved = (count - before[i]) / COUNTS[i] * TWO_PI * SIGN[i];
    before[i] = count;
    place[i] += moved;
    speed[i] += 0.4f * (moved / dt - speed[i]);
    const float goal = (late || stopped || fault) ? 0 : wanted[i];
    ramped[i] += constrain(goal - ramped[i], -RAMP * dt, RAMP * dt);
    if (stopped || fault) {ramped[i] = 0;}
    if (ramped[i] == 0) {sum[i] *= 0.9f;}              // otherwise it would push backwards for a moment after braking
    if (ramped[i] == 0 && fabsf(speed[i]) < 0.2f) {
      sum[i] = 0;
      drive(i, 0);
      stuckSince[i] = now;
      continue;
    }
    const float error = ramped[i] - speed[i];
    sum[i] = constrain(sum[i] + KI * error * dt, -0.5f, 0.5f);
    const float u = (stopped || fault) ? 0 : ramped[i] / TOP_SPEED + KP * error + sum[i];
    drive(i, u);
    // strong push but no movement, or movement the wrong way: blocked wheel or broken encoder
    if (fabsf(u) < 0.5f || speed[i] * u > 0.2f * fabsf(u)) {stuckSince[i] = now;}
    if (now - stuckSince[i] > STUCK) {fault = true;}
  }
  float m[6] = {0, 0, 0, 0, 0, 0};
  if (!imuRead(m)) {imuGood = false;} else {imuGood = true;}
  const int state = (late ? 1 : 0) + (stopped ? 2 : 0) + (fault ? 4 : 0) + (imuGood ? 0 : 8);
  char out[200];
  const int n = snprintf(out, sizeof(out) - 6, "S %lu %.4f %.4f %.3f %.3f %.4f %.4f %.4f %.3f %.3f %.3f %d", now, place[0], place[1],
    speed[0], speed[1], m[3], m[4], m[5], m[0], m[1], m[2], state);
  snprintf(out + n, 6, "*%02X\n", linkSum(out, n));
  Serial.print(out);
}
