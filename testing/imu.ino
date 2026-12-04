#include <Wire.h>
#include <math.h>

// ===================== PIN SETUP =====================
const uint8_t SDA_PIN = 5;
const uint8_t SCL_PIN = 4;

// ===================== BMI160 REGISTERS =====================
const uint8_t BMI160_ADDR = 0x69;   // try 0x68 if needed

const uint8_t CHIP_ID_REG = 0x00;
const uint8_t DATA_START  = 0x0C;
const uint8_t PMU_STATUS  = 0x03;
const uint8_t ACC_CONF    = 0x40;
const uint8_t ACC_RANGE   = 0x41;
const uint8_t GYR_CONF    = 0x42;
const uint8_t GYR_RANGE   = 0x43;
const uint8_t CMD_REG     = 0x7E;

// ===================== SCALE FACTORS =====================
// For ±2g accel and ±250 dps gyro
const float ACC_SCALE = 16384.0;   // LSB/g
const float GYR_SCALE = 131.2;     // LSB/(deg/s)

// ===================== LOW-LEVEL I2C =====================
bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return (Wire.endTransmission() == 0);
}

bool readRegs(uint8_t reg, uint8_t *buffer, uint8_t len) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(BMI160_ADDR, len) != len) return false;

  for (uint8_t i = 0; i < len; i++) {
    buffer[i] = Wire.read();
  }
  return true;
}

// ===================== BMI160 INIT =====================
bool detectBMI160() {
  uint8_t chipID = 0;
  if (!readRegs(CHIP_ID_REG, &chipID, 1)) return false;

  Serial.print("Read chip ID: 0x");
  Serial.println(chipID, HEX);

  return (chipID == 0xD1);
}

bool initBMI160() {
  // Soft reset
  if (!writeReg(CMD_REG, 0xB6)) return false;
  delay(100);

  // Accel normal mode
  if (!writeReg(CMD_REG, 0x11)) return false;
  delay(50);

  // Gyro normal mode
  if (!writeReg(CMD_REG, 0x15)) return false;
  delay(100);

  // Accel config: 100 Hz
  if (!writeReg(ACC_CONF, 0x28)) return false;
  delay(5);

  // Accel range: ±2g
  if (!writeReg(ACC_RANGE, 0x03)) return false;
  delay(5);

  // Gyro config: 100 Hz
  if (!writeReg(GYR_CONF, 0x28)) return false;
  delay(5);

  // Gyro range: ±250 dps
  if (!writeReg(GYR_RANGE, 0x03)) return false;
  delay(5);

  return true;
}

// ===================== GLOBALS =====================
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);   // SDA first, SCL second
  Wire.setClock(100000);

  Serial.println("========================================");
  Serial.println("BMI160 IMU READOUT + DASHBOARD OUTPUT");
  Serial.println("========================================");

  if (!detectBMI160()) {
    Serial.println("ERROR: BMI160 not detected.");
    Serial.println("Check wiring, address, and common ground.");
    while (1) delay(1000);
  }

  if (!initBMI160()) {
    Serial.println("ERROR: BMI160 initialization failed.");
    while (1) delay(1000);
  }

  Serial.println("BMI160 initialized successfully.");
  Serial.println("Format sent to dashboard:");
  Serial.println("DATA,ax,ay,az,gx,gy,gz,roll,pitch");
  Serial.println();
}

void loop() {
  uint8_t raw[12];

  if (!readRegs(DATA_START, raw, 12)) {
    Serial.println("Read failed.");
    delay(100);
    return;
  }

  // Gyro first
  int16_t rawGx = (int16_t)((raw[1]  << 8) | raw[0]);
  int16_t rawGy = (int16_t)((raw[3]  << 8) | raw[2]);
  int16_t rawGz = (int16_t)((raw[5]  << 8) | raw[4]);

  // Accel second
  int16_t rawAx = (int16_t)((raw[7]  << 8) | raw[6]);
  int16_t rawAy = (int16_t)((raw[9]  << 8) | raw[8]);
  int16_t rawAz = (int16_t)((raw[11] << 8) | raw[10]);

  float ax = rawAx / ACC_SCALE;
  float ay = rawAy / ACC_SCALE;
  float az = rawAz / ACC_SCALE;

  float gx = rawGx / GYR_SCALE;
  float gy = rawGy / GYR_SCALE;
  float gz = rawGz / GYR_SCALE;

  // Roll and pitch from accelerometer
  float roll  = atan2(ay, az) * 180.0 / PI;
  float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

  // Print about 10 times per second
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();

    // Human-readable output
    Serial.print("ACC[g] X:");
    Serial.print(ax, 3);
    Serial.print(" Y:");
    Serial.print(ay, 3);
    Serial.print(" Z:");
    Serial.print(az, 3);

    Serial.print(" | GYR[dps] X:");
    Serial.print(gx, 2);
    Serial.print(" Y:");
    Serial.print(gy, 2);
    Serial.print(" Z:");
    Serial.print(gz, 2);

    Serial.print(" | Roll:");
    Serial.print(roll, 2);
    Serial.print(" Pitch:");
    Serial.println(pitch, 2);

    // CSV output for dashboard
    Serial.print("DATA,");
    Serial.print(ax, 4); Serial.print(",");
    Serial.print(ay, 4); Serial.print(",");
    Serial.print(az, 4); Serial.print(",");
    Serial.print(gx, 2); Serial.print(",");
    Serial.print(gy, 2); Serial.print(",");
    Serial.print(gz, 2); Serial.print(",");
    Serial.print(roll, 2); Serial.print(",");
    Serial.println(pitch, 2);
  }
}