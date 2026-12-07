#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <math.h>

// Full-system schematic GPIOs. Requires Arduino-ESP32 3.x and Pololu VL53L1X.
constexpr int IMU_SDA = 5;
constexpr int IMU_SCL = 4;
constexpr int TOF_SDA = 16;
constexpr int TOF_SCL = 15;
constexpr int LEFT_SERVO = 1;
constexpr int RIGHT_SERVO = 2;
constexpr uint32_t I2C_HZ = 100000;

constexpr uint8_t PWM_CHANNEL = 0;
constexpr uint32_t PWM_HZ = 50;
constexpr uint8_t PWM_BITS = 14;
constexpr uint16_t MIN_PULSE_US = 1200;
constexpr uint16_t MAX_PULSE_US = 1800;
constexpr uint32_t SERVO_INTERVAL_MS = 500;
constexpr uint16_t DISTANCE_THRESHOLD_MM = 200;
constexpr uint16_t TOF_TIMEOUT_MS = 150;

constexpr uint8_t BMI160_CHIP_ID = 0x00;
constexpr uint8_t BMI160_DATA = 0x0C;
constexpr uint8_t BMI160_ACC_CONF = 0x40;
constexpr uint8_t BMI160_ACC_RANGE = 0x41;
constexpr uint8_t BMI160_GYR_CONF = 0x42;
constexpr uint8_t BMI160_GYR_RANGE = 0x43;
constexpr uint8_t BMI160_COMMAND = 0x7E;

VL53L1X tof;
uint8_t imuAddress = 0x69;
bool imuReady = false;
bool tofReady = false;
bool pwmReady = false;
uint16_t servoPulseUs = 0;
uint32_t lastServoChange = 0;
uint32_t lastImuPrint = 0;

bool readImuRegisters(uint8_t reg, uint8_t *data, size_t count) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(imuAddress, count) != count) {
    return false;
  }

  for (size_t i = 0; i < count; ++i) {
    data[i] = Wire.read();
  }
  return true;
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initImu() {
  uint8_t chipId = 0;
  if (!readImuRegisters(BMI160_CHIP_ID, &chipId, 1) || chipId != 0xD1) {
    imuAddress = 0x68;
    if (!readImuRegisters(BMI160_CHIP_ID, &chipId, 1) || chipId != 0xD1) {
      return false;
    }
  }

  if (!writeImuRegister(BMI160_COMMAND, 0xB6)) return false; // Soft reset
  delay(100);
  if (!writeImuRegister(BMI160_COMMAND, 0x11)) return false; // Accel normal mode
  delay(50);
  if (!writeImuRegister(BMI160_COMMAND, 0x15)) return false; // Gyro normal mode
  delay(100);

  return writeImuRegister(BMI160_ACC_CONF, 0x28) && // 100 Hz
         writeImuRegister(BMI160_ACC_RANGE, 0x03) && // +/-2 g
         writeImuRegister(BMI160_GYR_CONF, 0x28) && // 100 Hz
         writeImuRegister(BMI160_GYR_RANGE, 0x03); // +/-250 deg/s
}

int16_t readSignedAxis(const uint8_t *bytes) {
  return static_cast<int16_t>((uint16_t(bytes[1]) << 8) | bytes[0]);
}

void printImu() {
  uint8_t raw[12];
  if (!readImuRegisters(BMI160_DATA, raw, sizeof(raw))) {
    Serial.println("BMI160 read failed");
    return;
  }

  const float gx = readSignedAxis(raw) / 131.2f;
  const float gy = readSignedAxis(raw + 2) / 131.2f;
  const float gz = readSignedAxis(raw + 4) / 131.2f;
  const float ax = readSignedAxis(raw + 6) / 16384.0f;
  const float ay = readSignedAxis(raw + 8) / 16384.0f;
  const float az = readSignedAxis(raw + 10) / 16384.0f;
  const float roll = atan2f(ay, az) * RAD_TO_DEG;
  const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  Serial.printf("DATA,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f\n",
                ax, ay, az, gx, gy, gz, roll, pitch);
}

void setServoPulse(uint16_t pulseUs) {
  const uint32_t duty = uint32_t(pulseUs) * (1UL << PWM_BITS) /
                        (1000000UL / PWM_HZ);
  ledcWriteChannel(PWM_CHANNEL, duty);
  servoPulseUs = pulseUs;
}

void updateServos(bool activate) {
  if (!pwmReady) return;
  if (!activate) {
    if (servoPulseUs != 0) setServoPulse(0);
    return;
  }

  const uint32_t now = millis();
  if (servoPulseUs == 0 || now - lastServoChange >= SERVO_INTERVAL_MS) {
    setServoPulse(servoPulseUs == MIN_PULSE_US ? MAX_PULSE_US : MIN_PULSE_US);
    lastServoChange = now;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LEFT_SERVO, OUTPUT);
  pinMode(RIGHT_SERVO, OUTPUT);
  digitalWrite(LEFT_SERVO, LOW);
  digitalWrite(RIGHT_SERVO, LOW);
  const bool leftReady = ledcAttachChannel(LEFT_SERVO, PWM_HZ, PWM_BITS, PWM_CHANNEL);
  if (leftReady) setServoPulse(0);
  pwmReady = leftReady &&
             ledcAttachChannel(RIGHT_SERVO, PWM_HZ, PWM_BITS, PWM_CHANNEL);
  if (!pwmReady) Serial.println("Servo PWM initialization failed");

  imuReady = Wire.begin(IMU_SDA, IMU_SCL, I2C_HZ) && initImu();
  if (imuReady) {
    Serial.println("BMI160 ready. DATA fields: ax,ay,az,gx,gy,gz,roll,pitch");
  } else {
    Serial.println("BMI160 initialization failed");
  }

  tof.setBus(&Wire1);
  tof.setTimeout(TOF_TIMEOUT_MS);
  tofReady = Wire1.begin(TOF_SDA, TOF_SCL, I2C_HZ) &&
             tof.init() &&
             tof.setDistanceMode(VL53L1X::Long) &&
             tof.setMeasurementTimingBudget(50000);
  if (tofReady) {
    tof.startContinuous(50);
    tofReady = tof.last_status == 0;
  }
  Serial.println(tofReady ? "VL53L1X ready" : "VL53L1X initialization failed");
}

void loop() {
  if (tofReady) {
    const uint16_t distanceMm = tof.read();
    const bool valid = !tof.timeoutOccurred() && tof.last_status == 0 &&
                       tof.ranging_data.range_status == VL53L1X::RangeValid;
    updateServos(valid && distanceMm > DISTANCE_THRESHOLD_MM);
    if (valid) {
      Serial.printf("ToF %u mm | Servo PWM %u us\n",
                    unsigned(distanceMm), unsigned(servoPulseUs));
    } else {
      Serial.println("Invalid ToF reading | Servos off");
    }
  } else {
    delay(10);
  }

  const uint32_t now = millis();
  if (imuReady && now - lastImuPrint >= 100) {
    lastImuPrint = now;
    printImu();
  }
}
