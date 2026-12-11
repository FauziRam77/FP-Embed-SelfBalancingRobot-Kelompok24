#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ===================== UUID BLE UART (Bluefruit Connect) =====================
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// ===================== PIN RANGKAIAN (L298N + MPU6050) =====================
const int PIN_ENA = 32, PIN_IN1 = 33, PIN_IN2 = 25;   // Motor Kiri
const int PIN_ENB = 14, PIN_IN3 = 26, PIN_IN4 = 27;   // Motor Kanan
const int PIN_SDA = 21, PIN_SCL = 22;                 // MPU6050

// ================= KONSTANTA SISTEM =================
const float RAD2DEG         = 57.2957795f;
const unsigned long LOOP_US = 5000;        // 200 Hz (sinkron dengan Kalman Filter)
const int   PWM_RES         = 8;
const int   CH_L = 0, CH_R = 1;
const uint8_t MPU_ADDR      = 0x68;

// ============ PARAMETER KENDALI (PERSIS SESUAI GAMBAR) ============
int   angleSign  = 1;
int   gyroSign   = 1;
int   motorLInv  = 0;
int   motorRInv  = 1;

float kp         = 36.0f;
float ki         = 120.0f;
float kd         = 1.15f;
float kv         = 0.18f;
float kDrift     = 0.000f;
float boost      = 0.60f;
float vmin       = 0.18f;
float vmax       = 0.90f;
float ilim       = 90.0f;
float deadDeg    = 0.15f;
float fallDeg    = 40.0f;
float resumeDeg  = 3.00f;
float balAngle   = -2.85f;

// ============ PARAMETER PWM & REMOTE CONTROL PAD ============
int   pwmFreq    = 500;
int   driveDir   = 1;
int   turnDir    = 1;
float driveTilt  = 1.5f;
int   turnPwm    = 45;

// ================== KALMAN FILTER 1D ==================
struct Kalman1D {
  float angle = 0.0f;
  float bias  = 0.0f;
  float P[2][2] = {{0.1f, 0.0f}, {0.0f, 0.1f}};

  const float Q_angle = 0.001f;
  const float Q_bias  = 0.003f;
  const float R_meas  = 0.3f;

  void reset(float initAngle) {
    angle = initAngle;
    bias = 0.0f;
    P[0][0] = 0.1f; P[0][1] = 0.0f;
    P[1][0] = 0.0f; P[1][1] = 0.1f;
  }

  float update(float newAngle, float newRate, float dt) {
    float rate = newRate - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    float S  = P[0][0] + R_meas;
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    float y = newAngle - angle;
    angle += K0 * y;
    bias  += K1 * y;

    float P00 = P[0][0];
    float P01 = P[0][1];
    P[0][0] -= K0 * P00;
    P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00;
    P[1][1] -= K1 * P01;

    return angle;
  }
};

// ================== VARIABEL KERJA ==================
Preferences prefs;
Kalman1D kf;
BLEServer *pServer = nullptr;
BLECharacteristic *pTxCharacteristic = nullptr;
volatile bool bleConnected = false;
volatile bool bleDisconnected = false;
String bleRxQueue = "";

int16_t ay, az, gx;
float biasX           = 0.0f;
float accAngle        = 0.0f;
float curAngle        = 0.0f;
float dynamicSetpoint = -2.85f;
float velEst          = 0.0f;
float posEst          = 0.0f;
float integral        = 0.0f;
float driveOffset     = 0.0f;
float turnOut         = 0.0f;
int   lastPwmOut      = 0;

volatile int driveCmd = 0;
volatile int turnCmd  = 0;

bool  fallen          = true;
bool  manualStop      = true;
bool  showOn          = false;
bool  sensOn          = false;

unsigned long lastUs = 0, lastShowMs = 0, steadyStartMs = 0;
String bufS = "";

void say(const String &s) {
  Serial.println(s);
  if (bleConnected && pTxCharacteristic != nullptr) {
    String msg = s + "\n";
    pTxCharacteristic->setValue((uint8_t*)msg.c_str(), msg.length());
    pTxCharacteristic->notify();
    delay(6);
  }
}

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    bleConnected = true;
    pServer->getAdvertising()->start();
  }
  void onDisconnect(BLEServer* pServer) override {
    bleConnected = false;
    bleDisconnected = true;
    pServer->getAdvertising()->start();
  }
};

class MyCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) override {
    uint8_t* data = pCharacteristic->getData();
    size_t len = pCharacteristic->getLength();
    if (data != nullptr && len > 0) {
      for (size_t i = 0; i < len; i++) bleRxQueue += (char)data[i];
      if (data[0] != '!' && data[len - 1] != '\n' && data[len - 1] != '\r') {
        bleRxQueue += '\n';
      }
    }
  }
};

// ================== MOTOR L298N (FAST DECAY) ==================
void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, pwmFreq, PWM_RES);
  ledcAttach(PIN_ENB, pwmFreq, PWM_RES);
#else
  ledcSetup(CH_L, pwmFreq, PWM_RES); ledcAttachPin(PIN_ENA, CH_L);
  ledcSetup(CH_R, pwmFreq, PWM_RES); ledcAttachPin(PIN_ENB, CH_R);
#endif
}

void applyPwmFreq(int newFreq) {
  pwmFreq = constrain(newFreq, 100, 5000);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(PIN_ENA);
  ledcDetach(PIN_ENB);
  ledcAttach(PIN_ENA, pwmFreq, PWM_RES);
  ledcAttach(PIN_ENB, pwmFreq, PWM_RES);
#else
  ledcSetup(CH_L, pwmFreq, PWM_RES); ledcAttachPin(PIN_ENA, CH_L);
  ledcSetup(CH_R, pwmFreq, PWM_RES); ledcAttachPin(PIN_ENB, CH_R);
#endif
}

void pwmOut(int pin, int ch, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}

void driveMotor(int inA, int inB, int enPin, int ch, int pwm, int inv) {
  if (inv) pwm = -pwm;
  if (pwm > 0) {
    digitalWrite(inA, HIGH); digitalWrite(inB, LOW);
    pwmOut(enPin, ch, abs(pwm));
  } else if (pwm < 0) {
    digitalWrite(inA, LOW);  digitalWrite(inB, HIGH);
    pwmOut(enPin, ch, abs(pwm));
  } else {
    digitalWrite(inA, LOW);  digitalWrite(inB, LOW);
    pwmOut(enPin, ch, 0);
  }
}

void moveMotors(int pwm, int turn = 0) {
  lastPwmOut = pwm;
  int maxP = (int)roundf(vmax * 255.0f);
  int l = constrain(pwm + turn, -maxP, maxP);
  int r = constrain(pwm - turn, -maxP, maxP);
  driveMotor(PIN_IN1, PIN_IN2, PIN_ENA, CH_L, l, motorLInv);
  driveMotor(PIN_IN3, PIN_IN4, PIN_ENB, CH_R, r, motorRInv);
}

void motorsOff() {
  lastPwmOut = 0;
  digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
  pwmOut(PIN_ENA, CH_L, 0);
  pwmOut(PIN_ENB, CH_R, 0);
}

// ================== MPU6050 ==================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x01); // Clock PLL X gyro
  delay(50);
  mpuWrite(0x1A, 0x03); // DLPF 44 Hz
  mpuWrite(0x1B, 0x00); // Gyro +/- 250 deg/s
  mpuWrite(0x1C, 0x00); // Accel +/- 2g
  return true;
}

int16_t rd16() {
  uint8_t h = Wire.read();
  uint8_t l = Wire.read();
  return (int16_t)((h << 8) | l);
}

bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3D);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 8, (int)true) != 8) return false;
  ay = rd16();
  az = rd16();
  rd16();
  gx = rd16();
  return true;
}

float getAccelAngle() {
  return angleSign * atan2f((float)ay, (float)az) * RAD2DEG;
}

float getGyroRate() {
  return angleSign * gyroSign * ((gx / 131.0f) - biasX);
}

void resetController() {
  integral        = 0.0f;
  velEst          = 0.0f;
  posEst          = 0.0f;
  dynamicSetpoint = balAngle;
  driveOffset     = 0.0f;
  turnOut         = 0.0f;
}

void calibGyro() {
  motorsOff();
  say("Kalibrasi gyro...");
  delay(400);
  float sx = 0.0f; int n = 0;
  for (int i = 0; i < 600; i++) {
    if (readMPU()) { sx += gx / 131.0f; n++; }
    delay(3);
  }
  if (n > 0) biasX = sx / n;
  if (readMPU()) {
    accAngle = getAccelAngle();
    curAngle = accAngle;
    kf.reset(accAngle);
  }
  say("Gyro siap.");
  lastUs = micros();
}

void calibBalance() {
  motorsOff();
  say("Tahan tegak 3 dtk...");
  delay(3000);
  float sum = 0.0f; int n = 0;
  for (int i = 0; i < 250; i++) {
    if (readMPU()) { sum += getAccelAngle(); n++; }
    delay(4);
  }
  if (n > 0) {
    balAngle = sum / n;
    dynamicSetpoint = balAngle;
    kf.reset(balAngle);
    curAngle = balAngle;
    integral = 0.0f;
    prefs.putFloat("bal", balAngle);
    say("bal=" + String(balAngle, 2));
  }
  lastUs = micros();
}

void gyroCheck() {
  motorsOff();
  say("Goyang robot 5 dtk...");
  delay(1500);
  float corr = 0.0f, mag = 0.0f, accF = 0.0f, prevAcc = 0.0f;
  int n = 0; bool init = false;
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    if (readMPU()) {
      float acc  = getAccelAngle();
      float rate = getGyroRate();
      if (!init) { accF = acc; prevAcc = acc; init = true; }
      accF = 0.8f * accF + 0.2f * acc;
      float dA = (accF - prevAcc) / 0.01f;
      prevAcc = accF;
      corr += rate * dA;
      mag  += fabsf(rate);
      n++;
    }
    delay(10);
  }
  if (n == 0 || (mag / n) < 8.0f) say("Gerakan kurang besar");
  else if (corr > 0.0f) say("Gyro OK.");
  else { gyroSign = -gyroSign; say("gsign=" + String(gyroSign) + " (ketik save)"); }
  if (readMPU()) {
    accAngle = getAccelAngle();
    kf.reset(accAngle);
  }
  lastUs = micros();
}

void motorTest(int pwm) {
  if (!manualStop) { say("Ketik stop dulu"); return; }
  say("Tes motor...");
  moveMotors(pwm, 0);   delay(1000); motorsOff(); delay(600);
  moveMotors(-pwm, 0);  delay(1000); motorsOff();
  say("Selesai.");
  lastUs = micros();
}

// ================== PARAMETER & PERINTAH UART ==================
void saveParams() {
  prefs.putInt("invl", motorLInv);
  prefs.putInt("invr", motorRInv);
  prefs.putInt("asign", angleSign);
  prefs.putInt("gsign", gyroSign);
  prefs.putFloat("kp", kp);
  prefs.putFloat("ki", ki);
  prefs.putFloat("kd", kd);
  prefs.putFloat("kv", kv);
  prefs.putFloat("kdrift", kDrift);
  prefs.putFloat("boost", boost);
  prefs.putFloat("vmin", vmin);
  prefs.putFloat("vmax", vmax);
  prefs.putFloat("ilim", ilim);
  prefs.putFloat("dead", deadDeg);
  prefs.putFloat("fall", fallDeg);
  prefs.putFloat("resdeg", resumeDeg);
  prefs.putFloat("bal", balAngle);
  prefs.putInt("pwmfreq", pwmFreq);
  prefs.putInt("ddir", driveDir);
  prefs.putInt("tdir", turnDir);
  prefs.putFloat("tilt", driveTilt);
  prefs.putInt("turn", turnPwm);
  say("Saved (bal=" + String(balAngle, 2) + ")");
}

void printParams() {
  say("kp=" + String(kp, 1) + " ki=" + String(ki, 1));
  say("kd=" + String(kd, 2) + " kv=" + String(kv, 2));
  say("kdrift=" + String(kDrift, 3));
  say("boost=" + String(boost, 2) + " ilim=" + String(ilim, 0));
  say("vmin=" + String(vmin, 2) + " vmax=" + String(vmax, 2));
  say("dead=" + String(deadDeg, 2) + " fall=" + String(fallDeg, 0));
  say("bal=" + String(balAngle, 2) + " freq=" + String(pwmFreq));
}

void printHelp() {
  say("start | stop | cal | bal | save");
  say("params | show | sens | flip | mt");
  say("kp | ki | kd | kv | kdrift | boost");
  say("vmin | vmax | pwmfreq | dead | fall");
  say("bal | resdeg | tilt | turn | ddir | tdir");
}

bool matchFloatCmd(const String &s, const char *key, float &var, float minV, float maxV, int dec = 2, bool resetI = false) {
  String k = String(key);
  if (s == k) {
    say(k + "=" + String(var, dec));
    return true;
  }
  if (s.startsWith(k + "=") || s.startsWith(k + " ")) {
    String valStr = s.substring(k.length() + 1);
    valStr.trim();
    if (valStr.length() > 0) {
      var = constrain(valStr.toFloat(), minV, maxV);
      if (resetI) { integral = 0.0f; posEst = 0.0f; }
    }
    say(k + "=" + String(var, dec));
    return true;
  }
  return false;
}

bool matchIntCmd(const String &s, const char *key, int &var, int minV, int maxV) {
  String k = String(key);
  if (s == k) {
    say(k + "=" + String(var));
    return true;
  }
  if (s.startsWith(k + "=") || s.startsWith(k + " ")) {
    String valStr = s.substring(k.length() + 1);
    valStr.trim();
    if (valStr.length() > 0) var = constrain(valStr.toInt(), minV, maxV);
    say(k + "=" + String(var));
    return true;
  }
  return false;
}

void handleLine(String s) {
  s.trim();
  s.toLowerCase();
  s.replace(',', '.');
  while (s.indexOf(" =") != -1) s.replace(" =", "=");
  while (s.indexOf("= ") != -1) s.replace("= ", "=");
  while (s.indexOf("  ") != -1) s.replace("  ", " ");
  if (s.length() == 0) return;

  if      (s == "stop")   { manualStop = true; fallen = true; driveCmd = 0; turnCmd = 0; resetController(); motorsOff(); say("STOP"); }
  else if (s == "start")  { manualStop = false; driveCmd = 0; turnCmd = 0; resetController(); if (readMPU()) { accAngle = getAccelAngle(); kf.reset(accAngle); } lastUs = micros(); say("START"); }
  else if (s == "flip")   { motorLInv = !motorLInv; motorRInv = !motorRInv; say("Motor dibalik!"); }
  else if (s == "bal")    { calibBalance(); }
  else if (s == "cal")    { calibGyro(); }
  else if (s == "save")   { saveParams(); }
  else if (s == "show")   { showOn = !showOn; if (!showOn) say("show OFF"); }
  else if (s == "sens")   { sensOn = !sensOn; say(sensOn ? "sens ON" : "sens OFF"); }
  else if (s == "params") { printParams(); }
  else if (s == "help")   { printHelp(); }
  else if (s == "gchk")   { gyroCheck(); }
  else if (s == "mt")     { motorTest(90); }
  else if (s.startsWith("mt=")) { motorTest(constrain(s.substring(3).toInt(), 0, 255)); }
  else if (s.startsWith("pwmfreq=") || s.startsWith("pwmfreq ")) {
    String v = s.substring(8); v.trim();
    if (v.length() > 0) applyPwmFreq(v.toInt());
    say("pwmfreq=" + String(pwmFreq));
  }
  else if (matchFloatCmd(s, "kp",     kp,        0.0f,  150.0f, 1)) {}
  else if (matchFloatCmd(s, "ki",     ki,        0.0f,  300.0f, 1, true)) {}
  else if (matchFloatCmd(s, "kd",     kd,        0.0f,   15.0f, 2)) {}
  else if (matchFloatCmd(s, "kv",     kv,        0.0f,    1.50f, 2)) {}
  else if (matchFloatCmd(s, "kdrift", kDrift,    0.0f,    0.50f, 3)) {}
  else if (matchFloatCmd(s, "boost",  boost,     0.0f,    3.00f, 2)) {}
  else if (matchFloatCmd(s, "vmin",   vmin,      0.0f,    0.50f, 2)) {}
  else if (matchFloatCmd(s, "vmax",   vmax,      0.20f,   1.00f, 2)) {}
  else if (matchFloatCmd(s, "ilim",   ilim,      5.0f,  255.0f, 0)) {}
  else if (matchFloatCmd(s, "dead",   deadDeg,   0.0f,    3.00f, 2)) {}
  else if (matchFloatCmd(s, "fall",   fallDeg,  15.0f,   75.0f, 1)) {}
  else if (matchFloatCmd(s, "resdeg", resumeDeg, 1.0f,   10.0f, 1)) {}
  else if (matchFloatCmd(s, "bal",    balAngle,-45.0f,   45.0f, 2, true)) { dynamicSetpoint = balAngle; }
  else if (matchFloatCmd(s, "tilt",   driveTilt, 0.5f,    5.0f, 1)) {}
  else if (matchIntCmd(s,   "turn",   turnPwm,  10,     120)) {}
  else if (s.startsWith("ddir="))  { driveDir  = (s.substring(5).toInt() < 0) ? -1 : 1; say("ddir=" + String(driveDir)); }
  else if (s.startsWith("tdir="))  { turnDir   = (s.substring(5).toInt() < 0) ? -1 : 1; say("tdir=" + String(turnDir)); }
  else if (s.startsWith("invl="))  { motorLInv = (s.substring(5).toInt() != 0) ? 1 : 0; say("invl=" + String(motorLInv)); }
  else if (s.startsWith("invr="))  { motorRInv = (s.substring(5).toInt() != 0) ? 1 : 0; say("invr=" + String(motorRInv)); }
  else if (s.startsWith("asign=")) { angleSign = (s.substring(6).toInt() < 0) ? -1 : 1; if (readMPU()) { accAngle = getAccelAngle(); kf.reset(accAngle); } say("asign=" + String(angleSign)); }
  else if (s.startsWith("gsign=")) { gyroSign  = (s.substring(6).toInt() < 0) ? -1 : 1; say("gsign=" + String(gyroSign)); }
  else say("Unknown: " + s);
}

void handleButton(char b, bool pressed) {
  switch (b) {
    case '5': driveCmd = pressed ? 1 : 0;  break;
    case '6': driveCmd = pressed ? -1 : 0; break;
    case '7': turnCmd  = pressed ? -1 : 0; break;
    case '8': turnCmd  = pressed ? 1 : 0;  break;
    case '1': if (pressed) driveTilt = 1.0f; break;
    case '2': if (pressed) driveTilt = 2.0f; break;
  }
}

void processCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufS.length()) { handleLine(bufS); bufS = ""; }
    } else if (bufS.length() < 64) bufS += c;
  }

  while (bleRxQueue.length() > 0) {
    if (bleRxQueue[0] == '!') {
      if (bleRxQueue.length() < 5) break;
      if (bleRxQueue[1] == 'B') {
        handleButton(bleRxQueue[2], bleRxQueue[3] == '1');
        bleRxQueue.remove(0, 5);
        continue;
      }
    }
    int nl = bleRxQueue.indexOf('\n');
    if (nl != -1) {
      String cmd = bleRxQueue.substring(0, nl);
      bleRxQueue.remove(0, nl + 1);
      handleLine(cmd);
    } else {
      if (bleRxQueue.length() > 64) bleRxQueue = "";
      break;
    }
  }

  if (bleDisconnected) {
    bleDisconnected = false;
    driveCmd = 0;
    turnCmd = 0;
  }
}

// ================== SETUP ==================
void setup() {
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);

  Serial.begin(115200);

  BLEDevice::init("RobotBalance");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic *pRx = pService->createCharacteristic(
      CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRx->setCallbacks(new MyCallbacks());
  pService->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  pServer->getAdvertising()->start();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  while (!mpuInit()) {
    say("MPU6050 tidak terdeteksi!");
    delay(1000);
  }

  // Hanya warisi arah polaritas motor & sensor agar parameter dari gambar tidak tertimpa
  prefs.begin("bal_v18", true);
  motorLInv = prefs.getInt("invl", motorLInv);
  motorRInv = prefs.getInt("invr", motorRInv);
  angleSign = prefs.getInt("asign", angleSign);
  gyroSign  = prefs.getInt("gsign", gyroSign);
  driveDir  = prefs.getInt("ddir", driveDir);
  turnDir   = prefs.getInt("tdir", turnDir);
  prefs.end();

  // Muat & simpan seluruh parameter di namespace baru bal_v21
  prefs.begin("bal_v21", false);
  motorLInv = prefs.getInt("invl", motorLInv);
  motorRInv = prefs.getInt("invr", motorRInv);
  angleSign = prefs.getInt("asign", angleSign);
  gyroSign  = prefs.getInt("gsign", gyroSign);
  kp        = prefs.getFloat("kp", kp);
  ki        = prefs.getFloat("ki", ki);
  kd        = prefs.getFloat("kd", kd);
  kv        = prefs.getFloat("kv", kv);
  kDrift    = prefs.getFloat("kdrift", kDrift);
  boost     = prefs.getFloat("boost", boost);
  vmin      = prefs.getFloat("vmin", vmin);
  vmax      = prefs.getFloat("vmax", vmax);
  ilim      = prefs.getFloat("ilim", ilim);
  deadDeg   = prefs.getFloat("dead", deadDeg);
  fallDeg   = prefs.getFloat("fall", fallDeg);
  resumeDeg = prefs.getFloat("resdeg", resumeDeg);
  balAngle  = prefs.getFloat("bal", balAngle);
  pwmFreq   = prefs.getInt("pwmfreq", pwmFreq);
  driveDir  = prefs.getInt("ddir", driveDir);
  turnDir   = prefs.getInt("tdir", turnDir);
  driveTilt = prefs.getFloat("tilt", driveTilt);
  turnPwm   = prefs.getInt("turn", turnPwm);

  pwmInit();
  motorsOff();

  say("Siap! cal -> start");
  calibGyro();
  resetController();
  printParams();
  lastUs = micros();
}

// ================== LOOP KONTROL 200 HZ ==================
void loop() {
  processCommands();

  unsigned long now = micros();
  if (now - lastUs < LOOP_US) return;
  float dt = (now - lastUs) / 1e6f;
  lastUs = now;
  if (dt <= 0.0f || dt > 0.02f) dt = LOOP_US * 1e-6f;

  // 1. Akuisisi & Kalman Filter
  if (!readMPU()) { motorsOff(); return; }
  accAngle = getAccelAngle();
  float gyroRate = getGyroRate();
  curAngle = kf.update(accAngle, gyroRate, dt);
  float gyroClean = gyroRate - kf.bias;

  // 2. Pengaman jatuh & aktif otomatis saat tegak diam
  if (manualStop) {
    fallen = true;
    steadyStartMs = 0;
    motorsOff();
    resetController();
  } else if (!fallen && fabsf(curAngle - balAngle) > fallDeg) {
    fallen = true;
    steadyStartMs = 0;
    motorsOff();
    resetController();
    say("Jatuh -> motor mati");
  } else if (fallen) {
    if (fabsf(curAngle - balAngle) < resumeDeg && fabsf(gyroClean) < 25.0f) {
      if (steadyStartMs == 0) steadyStartMs = millis();
      else if (millis() - steadyStartMs >= 100) {
        fallen = false;
        steadyStartMs = 0;
        resetController();
        say("Tegak -> motor aktif");
      }
    } else {
      steadyStartMs = 0;
    }
    motorsOff();
  }

  // 3. Kendali Keseimbangan (Persis struktur bal_v18)
  if (!fallen) {
    float driveGoal = driveCmd * driveDir * driveTilt;
    driveOffset += constrain(driveGoal - driveOffset, -0.025f, 0.025f);
    float turnGoal = turnCmd * turnDir * (float)turnPwm;
    turnOut += constrain(turnGoal - turnOut, -2.5f, 2.5f);

    dynamicSetpoint = balAngle + driveOffset;
    float error = curAngle - dynamicSetpoint;
    float angleErr = fabsf(error);

    int minP = (int)roundf(vmin * 255.0f);
    int maxP = (int)roundf(vmax * 255.0f);

    float effDrive = 0.0f;
    if (abs(lastPwmOut) > minP) {
      effDrive = (lastPwmOut > 0) ? (float)(lastPwmOut - minP) : (float)(lastPwmOut + minP);
    }
    velEst = 0.97f * velEst + 0.03f * effDrive;
    if (driveCmd == 0) {
      posEst = constrain(posEst * 0.992f + velEst * dt, -100.0f, 100.0f);
    } else {
      posEst = 0.0f;
    }

    if (angleErr <= deadDeg && fabsf(gyroClean) < 2.5f) {
      integral *= 0.90f;
      moveMotors(0, (int)turnOut);
    } else {
      float dynKp = kp;
      float dynKd = kd;
      if (angleErr > 3.0f) {
        float ov = (angleErr - 3.0f) / 10.0f;
        float scale = 1.0f + boost * ov * ov;
        dynKp *= scale;
        dynKd *= (1.0f + 0.4f * boost * ov * ov);
      }

      integral = constrain(integral + (ki * error * dt), -ilim, ilim);

      float pTerm = dynKp * error;
      float dTerm = constrain(dynKd * gyroClean, -160.0f, 160.0f);
      float vTerm = constrain(kv * velEst, -60.0f, 60.0f);
      float xTerm = constrain(kDrift * posEst * 4.0f, -45.0f, 45.0f);

      float u = pTerm + integral + dTerm + vTerm + xTerm;

      if (fabsf(u) > 0.2f) {
        int out = (int)roundf(constrain((float)minP + fabsf(u), 0.0f, (float)maxP));
        int finalPwm = (u > 0.0f) ? out : -out;
        moveMotors(finalPwm, (int)turnOut);
      } else {
        moveMotors(0, (int)turnOut);
      }
    }
  }

  // 4. Telemetri Plotter Bluefruit & Serial
  if (sensOn && millis() - lastShowMs >= 50) {
    lastShowMs = millis();
    say(String(accAngle, 2) + "," + String(curAngle, 2) + "," + String(dynamicSetpoint, 2));
  } else if (showOn && millis() - lastShowMs >= 50) {
    lastShowMs = millis();
    say(String(curAngle - balAngle, 2) + "," + String(lastPwmOut));
  }
}
