
#include <Arduino.h>
#include <Wire.h>
#include "Adafruit_TCS34725.h"

// ================= IR SENSOR PINS =================
#define IR1 34
#define IR2 35
#define IR3 32
#define IR4 33
#define IR5 25

// ================= MOTOR DRIVER =================
#define ENA 26
#define IN1 27
#define IN2 14
#define ENB 12
#define IN3 13
#define IN4 15

// ================= ULTRASONIC =================
#define TRIG_PIN 4
#define ECHO_PIN 18

// ================= LED =================
#define BULB_PIN 2

// ================= COLOR SENSOR LED PIN =================
// Connect the TCS34725 onboard LED pin here to control illumination
#define COLOR_LED_PIN 5

// ================= PWM (ESP32 legacy API) =================
#define CH_LEFT  0
#define CH_RIGHT 1

// ================= COLOR SENSOR =================
Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X
);

// ================= PID =================
float Kp = 38.0;
float Kd = 16.0;
float lastError = 0;

// ================= SPEED =================
int baseSpeed    = 160;
int maxSpeed     = 200;
int minSpeed     = 0;
int sharpTurnSpeed = 230;
int searchSpeed  = 140;
int slowForward  = 100;

// ================= IR SENSOR CALIBRATION =================
// During the lab calibration session we measured analog readings:
//   - On white surface (off-line): values BELOW ~2000
//   - On black line (on-line)   : values ABOVE ~2000
// Adjust sensorThreshold to match your specific sensor/surface readings.
int sensorThreshold = 2000;

// ================= SENSOR VALUES =================
int s1, s2, s3, s4, s5;

// ================= MEMORY =================
int lastDirection    = 0;
int sharpTurnMemory  = 0;
unsigned long sharpTurnTimeout = 1600;

// ================= FUNCTION DECLARATIONS =================
void readSensors();
void normalPIDTracking();
void executeSharpTurn();
void recoverLostLine();
void moveForward(int l, int r);
void stopMotors();
void leftForward(int s);
void leftBackward(int s);
void rightForward(int s);
void rightBackward(int s);
float getDistance();
void readColorNormalized(float &rRatio, float &gRatio, float &bRatio, uint16_t &clearVal);
bool detectRed();
bool detectGreen();

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  Serial.println("Friend's Robot Code Starting...");

  pinMode(IR1, INPUT);
  pinMode(IR2, INPUT);
  pinMode(IR3, INPUT);
  pinMode(IR4, INPUT);
  pinMode(IR5, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(BULB_PIN, OUTPUT);
  digitalWrite(BULB_PIN, LOW);

  // Color sensor LED control pin — turn on for readings
  pinMode(COLOR_LED_PIN, OUTPUT);
  digitalWrite(COLOR_LED_PIN, HIGH);

  // ESP32 legacy LEDC setup (for older ESP32 Arduino core < 3.x)
  ledcSetup(CH_LEFT,  1000, 8);
  ledcSetup(CH_RIGHT, 1000, 8);
  ledcAttachPin(ENA, CH_LEFT);
  ledcAttachPin(ENB, CH_RIGHT);

  if (!tcs.begin()) {
    Serial.println("Color sensor not found! Check wiring.");
    while (1);
  }

  // ── CALIBRATION PRINTOUT ────────────────────────────────────────────────
  // Read each IR sensor in analog and print raw values so you can set
  // 'sensorThreshold' correctly for your environment.
  Serial.println("\n--- IR SENSOR CALIBRATION READINGS ---");
  Serial.print("IR1 (pin 34): "); Serial.println(analogRead(IR1));
  Serial.print("IR2 (pin 35): "); Serial.println(analogRead(IR2));
  Serial.print("IR3 (pin 32): "); Serial.println(analogRead(IR3));
  Serial.print("IR4 (pin 33): "); Serial.println(analogRead(IR4));
  Serial.print("IR5 (pin 25): "); Serial.println(analogRead(IR5));
  Serial.println("Current sensorThreshold: " + String(sensorThreshold));
  Serial.println("  → Values ABOVE threshold = on BLACK line");
  Serial.println("  → Values BELOW threshold = on WHITE surface");
  Serial.println("--------------------------------------\n");

  Serial.println("Ready!");
}

// ================= LOOP =================
void loop() {

  float distance = getDistance();
  bool isRed   = detectRed();
  bool isGreen = detectGreen();

  // ================= GREEN → STOP + BLINK =================
  if (distance > 0 && distance <= 5.0 && isGreen) {
    stopMotors();
    digitalWrite(BULB_PIN, HIGH);
    delay(1000);
    digitalWrite(BULB_PIN, LOW);
    delay(1000);
    return;
  }

  // ================= RED → AVOID =================
  if (distance > 0 && distance <= 5.0 && isRed) {

    leftBackward(150);
    rightBackward(150);
    delay(1000);

    leftForward(150);
    rightBackward(150);
    delay(500);

    moveForward(160, 160);
    delay(800);

    leftBackward(150);
    rightForward(150);
    delay(500);

    moveForward(160, 160);
    delay(1000);

    leftBackward(150);
    rightForward(150);
    delay(500);

    unsigned long start = millis();
    while (true) {
      readSensors();
      leftForward(160);
      rightForward(120);
      if (s3 == 0 || s2 == 0 || s4 == 0) break;
      if (millis() - start > 3000) break;
    }
    stopMotors();
    return;
  }

  // ================= LINE FOLLOW =================
  readSensors();

  // SHARP TURN
  if (s1 == 0 && s5 == 1) { sharpTurnMemory = -1; executeSharpTurn(); return; }
  if (s1 == 1 && s5 == 0) { sharpTurnMemory =  1; executeSharpTurn(); return; }

  if (s1 == 0 && s5 == 0) {
    if      (lastDirection < 0) sharpTurnMemory = -1;
    else if (lastDirection > 0) sharpTurnMemory =  1;
    if (sharpTurnMemory != 0) { executeSharpTurn(); return; }
  }

  sharpTurnMemory = 0;
  normalPIDTracking();
}

// ================= PID =================
void normalPIDTracking() {
  float error = 0;

  if      (s2 == 1 && s3 == 0 && s4 == 1) { error =  0; lastDirection =  0; }
  else if (s2 == 0 && s3 == 0 && s4 == 1) { error = -1; lastDirection = -1; }
  else if (s2 == 0 && s3 == 1 && s4 == 1) { error = -2; lastDirection = -1; }
  else if (s2 == 1 && s3 == 0 && s4 == 0) { error =  1; lastDirection =  1; }
  else if (s2 == 1 && s3 == 1 && s4 == 0) { error =  2; lastDirection =  1; }
  else if (s2 == 0 && s3 == 0 && s4 == 0) { moveForward(slowForward, slowForward); return; }
  else                                     { recoverLostLine(); return; }

  float derivative = error - lastError;
  float correction = (Kp * error) + (Kd * derivative);
  lastError        = error;

  int leftSpeed  = constrain(baseSpeed + (int)correction, minSpeed, maxSpeed);
  int rightSpeed = constrain(baseSpeed - (int)correction, minSpeed, maxSpeed);

  moveForward(leftSpeed, rightSpeed);
}

// ================= SHARP TURN =================
void executeSharpTurn() {
  unsigned long startTime = millis();

  while (true) {
    readSensors();

    if      (sharpTurnMemory < 0) { leftForward(sharpTurnSpeed);  rightBackward(sharpTurnSpeed); }
    else if (sharpTurnMemory > 0) { leftBackward(sharpTurnSpeed); rightForward(sharpTurnSpeed);  }

    if (s3 == 0 && s1 == 1 && s5 == 1) { stopMotors(); sharpTurnMemory = 0; return; }
    if (millis() - startTime > sharpTurnTimeout) { stopMotors(); sharpTurnMemory = 0; return; }
  }
}

// ================= RECOVERY =================
void recoverLostLine() {
  if      (lastDirection < 0) { leftBackward(searchSpeed); rightForward(searchSpeed);  }
  else if (lastDirection > 0) { leftForward(searchSpeed);  rightBackward(searchSpeed); }
  else                        { moveForward(90, 90); }
}

// ================= COLOR — MULTI-SAMPLE NORMALIZED (CALIBRATED) =================
// Uses 5-sample averaging and normalizes against the clear channel.
// This is the calibrated approach used in the lab session.
// Adjust threshold values below to match your TCS34725 calibration readings.
void readColorNormalized(float &rRatio, float &gRatio, float &bRatio, uint16_t &clearVal) {
  const int NUM_SAMPLES = 5;
  uint32_t rSum = 0, gSum = 0, bSum = 0, cSum = 0;

  // Ensure sensor LED is on for consistent illumination
  digitalWrite(COLOR_LED_PIN, HIGH);
  delay(60);  // Stabilize LED + integration time

  for (int i = 0; i < NUM_SAMPLES; i++) {
    uint16_t r, g, b, c;
    tcs.getRawData(&r, &g, &b, &c);
    rSum += r;  gSum += g;  bSum += b;  cSum += c;
    delay(55);
  }

  clearVal = cSum / NUM_SAMPLES;

  if (clearVal == 0) {
    rRatio = 0; gRatio = 0; bRatio = 0;
    return;
  }

  rRatio = (float)rSum / (float)cSum;
  gRatio = (float)gSum / (float)cSum;
  bRatio = (float)bSum / (float)cSum;

  Serial.print("COLOR RAW AVG → R:"); Serial.print(rSum / NUM_SAMPLES);
  Serial.print(" G:"); Serial.print(gSum / NUM_SAMPLES);
  Serial.print(" B:"); Serial.print(bSum / NUM_SAMPLES);
  Serial.print(" C:"); Serial.println(clearVal);
  Serial.print("COLOR RATIOS  → rR:"); Serial.print(rRatio, 3);
  Serial.print(" gR:"); Serial.print(gRatio, 3);
  Serial.print(" bR:"); Serial.println(bRatio, 3);
}

// ================= DETECT RED =================
// Calibrated thresholds: rRatio > 0.35 and red is dominant
bool detectRed() {
  float rR, gR, bR;
  uint16_t c;
  readColorNormalized(rR, gR, bR, c);
  if (c < 10) return false;
  bool result = (rR > 0.35 && rR > gR + 0.05 && rR > bR);
  Serial.print("detectRed() → "); Serial.println(result ? "RED" : "not red");
  return result;
}

// ================= DETECT GREEN =================
// Calibrated thresholds: gRatio > 0.30 and green is dominant
bool detectGreen() {
  float rR, gR, bR;
  uint16_t c;
  readColorNormalized(rR, gR, bR, c);
  if (c < 10) return false;
  bool result = (gR > 0.30 && gR > rR + 0.05 && gR > bR);
  Serial.print("detectGreen() → "); Serial.println(result ? "GREEN" : "not green");
  return result;
}

// ================= ULTRASONIC =================
float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

// ================= READ IR (CALIBRATED ANALOG THRESHOLD) =================
// In the lab we calibrated by reading analogRead() values for each sensor
// on white and black surfaces, then set sensorThreshold = 2000.
// Values ABOVE sensorThreshold → sensor is on the BLACK line (1)
// Values BELOW sensorThreshold → sensor is on the WHITE surface (0)
void readSensors() {
  s1 = (analogRead(IR1) > sensorThreshold) ? 1 : 0;
  s2 = (analogRead(IR2) > sensorThreshold) ? 1 : 0;
  s3 = (analogRead(IR3) > sensorThreshold) ? 1 : 0;
  s4 = (analogRead(IR4) > sensorThreshold) ? 1 : 0;
  s5 = (analogRead(IR5) > sensorThreshold) ? 1 : 0;
}

// ================= MOTOR =================
void moveForward(int l, int r) {
  leftForward(l);
  rightForward(r);
}

void stopMotors() {
  ledcWrite(CH_LEFT, 0);
  ledcWrite(CH_RIGHT, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void leftForward(int s) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  ledcWrite(CH_LEFT, s);
}

void leftBackward(int s) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  ledcWrite(CH_LEFT, s);
}

void rightForward(int s) {
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  ledcWrite(CH_RIGHT, s);
}

void rightBackward(int s) {
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  ledcWrite(CH_RIGHT, s);
}
