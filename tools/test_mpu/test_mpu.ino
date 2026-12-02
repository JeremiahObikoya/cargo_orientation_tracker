/*
 * MPU6050 Warehouse Orientation & Fall Detection Monitor
 * Monitors object orientation and detects falls in warehouse environment
 * Outputs XYZ axis data from accelerometer and gyroscope
 * 
 * Required Libraries:
 * - Adafruit MPU6050 (by Adafruit)
 * - Adafruit Unified Sensor (by Adafruit)
 * - Adafruit BusIO (by Adafruit)
 * 
 * Install via Arduino Library Manager
 */

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

// Create MPU6050 object
Adafruit_MPU6050 mpu;

// MPU6050 I2C address
const int MPU_ADDR = 0x68;

// ===== CALIBRATION OFFSETS =====
// Run the MPU6050_Calibration sketch first to get these values
// Then replace the zeros below with your calibrated offset values
int16_t ACCEL_OFFSET_X = -2529;
int16_t ACCEL_OFFSET_Y = -4971;
int16_t ACCEL_OFFSET_Z = 1472;
int16_t GYRO_OFFSET_X = 40;
int16_t GYRO_OFFSET_Y = -5;
int16_t GYRO_OFFSET_Z = -14;

// ===== ORIENTATION & FALL DETECTION SETTINGS =====
unsigned long lastSampleTime = 0;
const unsigned long SAMPLE_RATE_MS = 50; // Sample every 50ms (20Hz) - good balance for orientation tracking

void setup() {
  // Initialize Serial communication
  Serial.begin(115200);
  while (!Serial) {
    delay(10); // Wait for serial port to connect
  }
  
  Serial.println("\n=== MPU6050 Warehouse Orientation & Fall Detection Monitor ===");
  Serial.println("Initializing...\n");
  
  // Try to initialize MPU6050
  if (!mpu.begin()) {
    Serial.println("ERROR: MPU6050 not found!");
    Serial.println("Check your wiring:");
    Serial.println("  SDA -> Pin SDA (or A4 on Arduino Uno)");
    Serial.println("  SCL -> Pin SCL (or A5 on Arduino Uno)");
    Serial.println("  VCC -> 3.3V or 5V");
    Serial.println("  GND -> GND");
    Serial.println("\nAlso ensure you have installed:");
    Serial.println("  - Adafruit MPU6050");
    Serial.println("  - Adafruit Unified Sensor");
    Serial.println("  - Adafruit BusIO");
    while (1) {
      delay(10);
    }
  }
  
  Serial.println("MPU6050 found!");
  
  // ===== SENSOR CONFIGURATION FOR ORIENTATION & FALL DETECTION =====
  // Optimized for detecting object orientation changes and fall events
  
  // 1. Set accelerometer range to ±8g (good for fall detection)
  // This range captures sudden movements and impacts
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  Serial.print("Accelerometer range: ");
  switch (mpu.getAccelerometerRange()) {
    case MPU6050_RANGE_2_G:  Serial.println("±2G"); break;
    case MPU6050_RANGE_4_G:  Serial.println("±4G"); break;
    case MPU6050_RANGE_8_G:  Serial.println("±8G (fall detection)"); break;
    case MPU6050_RANGE_16_G: Serial.println("±16G"); break;
  }
  
  // 2. Set gyroscope range to ±500°/s (captures rotation during falls)
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  Serial.print("Gyroscope range: ");
  switch (mpu.getGyroRange()) {
    case MPU6050_RANGE_250_DEG:  Serial.println("±250 °/s"); break;
    case MPU6050_RANGE_500_DEG:  Serial.println("±500 °/s (fall detection)"); break;
    case MPU6050_RANGE_1000_DEG: Serial.println("±1000 °/s"); break;
    case MPU6050_RANGE_2000_DEG: Serial.println("±2000 °/s"); break;
  }
  
  // 3. Set Digital Low Pass Filter (DLPF) to 44 Hz
  // Reduces noise while maintaining responsiveness
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  Serial.print("DLPF bandwidth: ");
  switch (mpu.getFilterBandwidth()) {
    case MPU6050_BAND_260_HZ: Serial.println("260 Hz"); break;
    case MPU6050_BAND_184_HZ: Serial.println("184 Hz"); break;
    case MPU6050_BAND_94_HZ:  Serial.println("94 Hz"); break;
    case MPU6050_BAND_44_HZ:  Serial.println("44 Hz (orientation tracking)"); break;
    case MPU6050_BAND_21_HZ:  Serial.println("21 Hz"); break;
    case MPU6050_BAND_10_HZ:  Serial.println("10 Hz"); break;
    case MPU6050_BAND_5_HZ:   Serial.println("5 Hz"); break;
  }
  
  // 4. Set I2C clock speed for faster communication
  Wire.setClock(400000); // 400kHz (Fast Mode)
  Serial.println("I2C speed: 400 kHz");
  
  Serial.println("\n✓ Configuration optimized for orientation & fall detection\n");
  
  // Apply hardware calibration offsets
  Serial.println("Applying calibration offsets...");
  setMPU6050Offsets(ACCEL_OFFSET_X, ACCEL_OFFSET_Y, ACCEL_OFFSET_Z,
                    GYRO_OFFSET_X, GYRO_OFFSET_Y, GYRO_OFFSET_Z);
  
  if (ACCEL_OFFSET_X == 0 && ACCEL_OFFSET_Y == 0 && ACCEL_OFFSET_Z == 0 &&
      GYRO_OFFSET_X == 0 && GYRO_OFFSET_Y == 0 && GYRO_OFFSET_Z == 0) {
    Serial.println("⚠ WARNING: Using zero offsets!");
    Serial.println("   Run MPU6050_Calibration sketch first to get proper offsets.");
    Serial.println("   Then update the offset values at the top of this sketch.\n");
  } else {
    Serial.println("✓ Calibration offsets applied!\n");
  }
  
  
  delay(1000);
  
  // Print header
  Serial.println("====================================================================================");
  Serial.println("        Accelerometer (m/s²)          |         Gyroscope (rad/s)         | Temp");
  Serial.println("    Accel_X   Accel_Y   Accel_Z       |     Gyro_X    Gyro_Y    Gyro_Z    | (°C)");
  Serial.println("====================================================================================");
}

void loop() {
  // Read sensor data at defined sample rate
  if (millis() - lastSampleTime >= SAMPLE_RATE_MS) {
    lastSampleTime = millis();
    
    // Get sensor events
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);
    
    // Extract accelerometer data (m/s²)
    float accelX = accel.acceleration.x;
    float accelY = accel.acceleration.y;
    float accelZ = accel.acceleration.z;
    
    // Extract gyroscope data (rad/s)
    float gyroX = gyro.gyro.x;
    float gyroY = gyro.gyro.y;
    float gyroZ = gyro.gyro.z;
    
    // Extract temperature (°C)
    float temperature = temp.temperature;
    
    // Print XYZ axis data in formatted columns
    Serial.print("  ");
    Serial.print(accelX, 3); Serial.print("    ");
    Serial.print(accelY, 3); Serial.print("    ");
    Serial.print(accelZ, 3); Serial.print("    |  ");
    
    Serial.print(gyroX, 3); Serial.print("   ");
    Serial.print(gyroY, 3); Serial.print("   ");
    Serial.print(gyroZ, 3); Serial.print("   | ");
    
    Serial.println(temperature, 1);
  }
}

// Function to write calibration offsets to MPU6050 hardware registers
// CRITICAL: Preserves Temperature Compensation (TC) bits to prevent thermal drift
void setMPU6050Offsets(int16_t accelX, int16_t accelY, int16_t accelZ,
                       int16_t gyroX, int16_t gyroY, int16_t gyroZ) {
  // Read existing TC bits from the LOW byte accelerometer offset registers (bit 0 of each)
  uint8_t tc_xa = readRegister(0x07) & 0x01; // XA_OFFSET_L TC bit
  uint8_t tc_ya = readRegister(0x09) & 0x01; // YA_OFFSET_L TC bit
  uint8_t tc_za = readRegister(0x0B) & 0x01; // ZA_OFFSET_L TC bit
  
  // Write accelerometer offsets while preserving TC bits on the LOW bytes
  writeRegister(0x06, accelX >> 8);                     // XA_OFFSET_H (Write normally)
  writeRegister(0x07, (accelX & 0xFE) | tc_xa);         // XA_OFFSET_L (Preserve TC bit)
  writeRegister(0x08, accelY >> 8);                     // YA_OFFSET_H (Write normally)
  writeRegister(0x09, (accelY & 0xFE) | tc_ya);         // YA_OFFSET_L (Preserve TC bit)
  writeRegister(0x0A, accelZ >> 8);                     // ZA_OFFSET_H (Write normally)
  writeRegister(0x0B, (accelZ & 0xFE) | tc_za);         // ZA_OFFSET_L (Preserve TC bit)
  
  // Write gyroscope offsets (no TC bits to preserve)
  writeRegister(0x13, gyroX >> 8);   // XG_OFFSET_H
  writeRegister(0x14, gyroX & 0xFF); // XG_OFFSET_L
  writeRegister(0x15, gyroY >> 8);   // YG_OFFSET_H
  writeRegister(0x16, gyroY & 0xFF); // YG_OFFSET_L
  writeRegister(0x17, gyroZ >> 8);   // ZG_OFFSET_H
  writeRegister(0x18, gyroZ & 0xFF); // ZG_OFFSET_L
}

// Helper function to write to MPU6050 register
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

// Helper function to read from MPU6050 register
uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  return Wire.read();
}