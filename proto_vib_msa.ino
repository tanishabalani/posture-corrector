#include <Wire.h>
#include "MadgwickAHRS.h"
#include <NimBLEDevice.h>
#include <Adafruit_MSA301.h>
#include <Adafruit_Sensor.h>

#define TCA_ADDR 0x70
#define MPU_ADDR 0x69

// GPIO pins (stable hardware I2C)
#define SDA_PIN 4
#define SCL_PIN 5

#define MOTOR_PIN 6
#define MSA_INT 2

// TCA channels
#define CH_SACRUM 0
#define CH_T12    1
#define CH_MSA    2

Madgwick filterSacrum;
Madgwick filterT12;
Adafruit_MSA311 msa;

// Tap detection
volatile bool tap_flag = false;
unsigned long last_interrupt_time = 0;
unsigned long last_tap_time = 0;

const unsigned long debounce_delay = 50;
const unsigned long double_tap_window = 400;
int tap_state = 0;

// BLE timing
unsigned long lastSend = 0;
unsigned long lastPrint = 0;

// Calibration
float neutral_angle = 0;
bool calibrated = false;
int calibCount = 0;
float calibSum = 0;

// EMA for slouch only
float emaSlouch = 0.0;
float alpha = 0.1;   // EMA smoothing strength

NimBLECharacteristic* cLumbar;
NimBLECharacteristic* cNeutral;
NimBLECharacteristic* cUpper;
NimBLECharacteristic* cLower;
NimBLECharacteristic* cSlouch;

void IRAM_ATTR onTap() {
  if (millis() - last_interrupt_time > debounce_delay) {
    tap_flag = true;
    last_interrupt_time = millis();
  }
}

void tcaSelect(uint8_t channel) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

void initMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);
  Wire.endTransmission();
  delay(10);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C); Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); Wire.write(0x00);
  Wire.endTransmission();
  delay(10);
}

bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  Wire.requestFrom(MPU_ADDR, 14, true);
  if (Wire.available() < 14) return false;

  int16_t rawAx = Wire.read() << 8 | Wire.read();
  int16_t rawAy = Wire.read() << 8 | Wire.read();
  int16_t rawAz = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  int16_t rawGx = Wire.read() << 8 | Wire.read();
  int16_t rawGy = Wire.read() << 8 | Wire.read();
  int16_t rawGz = Wire.read() << 8 | Wire.read();

  ax = rawAx / 16384.0;
  ay = rawAy / 16384.0;
  az = rawAz / 16384.0;

  gx = rawGx / 131.0;
  gy = rawGy / 131.0;
  gz = rawGz / 131.0;

  return true;
}

void startCalibration() {
  calibrated = false;
  calibSum = 0;
  calibCount = 0;
  Serial.println("Recalibration started...");
}

void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);

  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);

  filterSacrum.begin(100);
  filterT12.begin(100);

  tcaSelect(CH_SACRUM); initMPU();
  tcaSelect(CH_T12);    initMPU();

  tcaSelect(CH_MSA);
  if (!msa.begin(0x62)) {
    Serial.println("MSA311 NOT DETECTED!");
  } else {
    Serial.println("MSA311 detected OK.");
  }

  msa.setDataRate(MSA301_DATARATE_1000_HZ);
  msa.setClick(false, false, MSA301_TAPDUR_50_MS, 12);
  msa.enableInterrupts(true, false, false, false, false, false, false, false);
  msa.mapInterruptPin(true, false, false, false, false, false);

  pinMode(MSA_INT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(MSA_INT), onTap, FALLING);

  NimBLEDevice::init("PosturePro");
  NimBLEServer* server = NimBLEDevice::createServer();

  cLumbar  = server->createService("1000")->createCharacteristic("1001", NIMBLE_PROPERTY::NOTIFY);
  cNeutral = server->createService("2000")->createCharacteristic("2001", NIMBLE_PROPERTY::NOTIFY);
  cUpper   = server->createService("3000")->createCharacteristic("3001", NIMBLE_PROPERTY::NOTIFY);
  cLower   = server->createService("4000")->createCharacteristic("4001", NIMBLE_PROPERTY::NOTIFY);
  cSlouch  = server->createService("5000")->createCharacteristic("5001", NIMBLE_PROPERTY::NOTIFY);

  server->getServiceByUUID("1000")->start();
  server->getServiceByUUID("2000")->start();
  server->getServiceByUUID("3000")->start();
  server->getServiceByUUID("4000")->start();
  server->getServiceByUUID("5000")->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID("1000");
  adv->addServiceUUID("2000");
  adv->addServiceUUID("3000");
  adv->addServiceUUID("4000");
  adv->addServiceUUID("5000");
  adv->start();

  Serial.println("Hold upright for 3 seconds...");
}

void loop() {

  // TAP LOGIC
  if (tap_flag) {
    tap_flag = false;

    if (tap_state == 0) {
      tap_state = 1;
      last_tap_time = millis();
    } 
    else if (tap_state == 1) {
      if (millis() - last_tap_time < double_tap_window) {
        Serial.println("DOUBLE TAP → RECALIBRATE");
        tap_state = 0;
        startCalibration();
      }
    }
  }

  if (tap_state == 1 && millis() - last_tap_time > double_tap_window) {
    tap_state = 0;
  }

  float ax, ay, az, gx, gy, gz;

  // SACRUM
  tcaSelect(CH_SACRUM);
  readMPU(ax, ay, az, gx, gy, gz);
  filterSacrum.updateIMU(gx, gy, gz, ax, ay, az);
  float sacrumPitch = filterSacrum.getPitch();

  // T12
  tcaSelect(CH_T12);
  readMPU(ax, ay, az, gx, gy, gz);
  filterT12.updateIMU(gx, gy, gz, ax, ay, az);
  float t12Pitch = filterT12.getPitch();

  float lumbar_angle = sacrumPitch - t12Pitch;

  if (!calibrated) {
    calibSum += lumbar_angle;
    calibCount++;
    if (calibCount >= 300) {
      neutral_angle = calibSum / calibCount;
      calibrated = true;
      Serial.print("Calibrated neutral = ");
      Serial.println(neutral_angle);
    }
    return;
  }

  // Instantaneous deviation (raw)
  float deviation = abs(lumbar_angle - neutral_angle);

  // EMA smoothing ONLY for slouch detection
  emaSlouch = alpha * deviation + (1 - alpha) * emaSlouch;

  // Threshold: your ±4° becomes absolute threshold 4.0
  bool slouching = emaSlouch >= 3.0;

  digitalWrite(MOTOR_PIN, slouching ? HIGH : LOW);

  // BLE send
  if (millis() - lastSend >= 50) {
    lastSend = millis();
    cLumbar->setValue(String(lumbar_angle).c_str()); cLumbar->notify();
    cNeutral->setValue(String(neutral_angle).c_str()); cNeutral->notify();
    cUpper->setValue(String(neutral_angle + 3.0).c_str()); cUpper->notify();
    cLower->setValue(String(neutral_angle - 3.0).c_str()); cLower->notify();
    cSlouch->setValue(slouching ? "1" : "0"); cSlouch->notify();
  }

  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.print("Lumbar: "); Serial.print(lumbar_angle);
    Serial.print(" | Neutral: "); Serial.print(neutral_angle);
    Serial.print(" | EMA Dev: "); Serial.print(emaSlouch);
    Serial.print(" | Slouch: ");
    Serial.println(slouching ? "YES" : "NO");
  }
}
