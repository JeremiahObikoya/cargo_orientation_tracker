/*
 * MPU6050 Hardware Offset Calibration
 * 
 * This sketch calibrates the MPU-6050 by writing offset values directly 
 * to the sensor's internal offset registers. The calibration process 
 * iteratively adjusts the offsets until:
 * - Gyroscope reads 0 on all axes (no rotation)
 * - Accelerometer Z-axis reads exactly 1g (gravity pointing down)
 * - Accelerometer X & Y axes read 0 (level)
 * 
 * IMPORTANT:
 * - Place the MPU-6050 on a FLAT, LEVEL surface
 * - Do NOT move or touch the sensor during calibration
 * - Calibration takes 30-60 seconds
 * - Each MPU-6050 sensor needs its own calibration
 * - Copy the final offset values to use in your main program
 * 
 * Required Libraries:
 * - Adafruit MPU6050
 * - Adafruit Unified Sensor
 * - Adafruit BusIO
 */

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

// MPU6050 I2C address
const int MPU_ADDR = 0x68;

// Target values for calibration
const int TARGET_ACCEL_X = 0;
const int TARGET_ACCEL_Y = 0;
const int TARGET_ACCEL_Z = 4096; // 1g for ±8g range (4096 LSB/g)
const int TARGET_GYRO = 0;

// Tolerance for "good enough" calibration
const int ACCEL_DEADZONE = 8;
const int GYRO_DEADZONE = 1;

// Current offset values (will be adjusted during calibration)
int16_t accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;
int16_t gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }
  
  Serial.println("\n╔════════════════════════════════════════════════╗");
  Serial.println("║     MPU6050 Hardware Offset Calibration      ║");
  Serial.println("╚════════════════════════════════════════════════╝\n");
  
  // Explicitly initialize I2C bus for bare-metal Wire calls
  Wire.begin();
  Wire.setClock(400000); // 400kHz (Fast Mode)
  Serial.println("✓ I2C bus initialized");
  
  // Initialize MPU6050
  if (!mpu.begin()) {
    Serial.println("❌ ERROR: MPU6050 not found!");
    Serial.println("Check wiring and restart.");
    while (1) delay(10);
  }
  
  Serial.println("✓ MPU6050 found!\n");
  
  // Configure sensor settings to match the box node's MPU setup
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  
  Serial.println("Configuration:");
  Serial.println("  Accel Range: ±8g");
  Serial.println("  Gyro Range: ±500°/s");
  Serial.println("  Filter: 44 Hz");
  Serial.println();
  
  Serial.println("⚠ IMPORTANT INSTRUCTIONS:");
  Serial.println("  1. Place MPU-6050 on a FLAT, LEVEL surface");
  Serial.println("  2. Do NOT move or touch the sensor");
  Serial.println("  3. Calibration will take 30-60 seconds");
  Serial.println();
  
  Serial.print("Starting in 5 seconds");
  for (int i = 0; i < 5; i++) {
    delay(1000);
    Serial.print(".");
  }
  Serial.println("\n");
  
  // Reset offsets to zero before calibration
  resetOffsets();
  
  // Perform calibration
  calibrateMPU6050();
  
  Serial.println("\n╔════════════════════════════════════════════════╗");
  Serial.println("║          CALIBRATION COMPLETE! ✓              ║");
  Serial.println("╚════════════════════════════════════════════════╝\n");
  
  // Display final offset values
  displayFinalOffsets();
  
  Serial.println("\n📋 Copy these lines to your main sketch setup():");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.print("  setMPU6050Offsets(");
  Serial.print(accelOffsetX); Serial.print(", ");
  Serial.print(accelOffsetY); Serial.print(", ");
  Serial.print(accelOffsetZ); Serial.print(", ");
  Serial.print(gyroOffsetX); Serial.print(", ");
  Serial.print(gyroOffsetY); Serial.print(", ");
  Serial.print(gyroOffsetZ); Serial.println(");");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
}

void loop() {
  // Display continuous readings with calibrated offsets
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);
  
  int16_t rawAccelX, rawAccelY, rawAccelZ;
  int16_t rawGyroX, rawGyroY, rawGyroZ;
  getRawValues(&rawAccelX, &rawAccelY, &rawAccelZ, &rawGyroX, &rawGyroY, &rawGyroZ);
  
  Serial.print("Accel: X=");
  Serial.print(rawAccelX);
  Serial.print(" Y=");
  Serial.print(rawAccelY);
  Serial.print(" Z=");
  Serial.print(rawAccelZ);
  
  Serial.print("  |  Gyro: X=");
  Serial.print(rawGyroX);
  Serial.print(" Y=");
  Serial.print(rawGyroY);
  Serial.print(" Z=");
  Serial.print(rawGyroZ);
  
  Serial.print("  |  Temp: ");
  Serial.print(temp.temperature, 1);
  Serial.println("°C");
  
  delay(500);
}

void calibrateMPU6050() {
  Serial.println("🔄 Starting iterative calibration...\n");
  
  int iteration = 0;
  bool calibrationComplete = false;
  
  while (!calibrationComplete) {
    iteration++;
    
    // Average multiple readings
    int32_t accelXSum = 0, accelYSum = 0, accelZSum = 0;
    int32_t gyroXSum = 0, gyroYSum = 0, gyroZSum = 0;
    const int samples = 100;
    
    for (int i = 0; i < samples; i++) {
      int16_t ax, ay, az, gx, gy, gz;
      getRawValues(&ax, &ay, &az, &gx, &gy, &gz);
      
      accelXSum += ax;
      accelYSum += ay;
      accelZSum += az;
      gyroXSum += gx;
      gyroYSum += gy;
      gyroZSum += gz;
      
      delay(2);
    }
    
    // Calculate average readings
    int16_t accelX = accelXSum / samples;
    int16_t accelY = accelYSum / samples;
    int16_t accelZ = accelZSum / samples;
    int16_t gyroX = gyroXSum / samples;
    int16_t gyroY = gyroYSum / samples;
    int16_t gyroZ = gyroZSum / samples;
    
    // Display current readings
    Serial.print("Iter "); Serial.print(iteration);
    Serial.print("  Accel: [");
    Serial.print(accelX); Serial.print(", ");
    Serial.print(accelY); Serial.print(", ");
    Serial.print(accelZ); Serial.print("]");
    Serial.print("  Gyro: [");
    Serial.print(gyroX); Serial.print(", ");
    Serial.print(gyroY); Serial.print(", ");
    Serial.print(gyroZ); Serial.println("]");
    
    // Check if calibration is complete
    if (abs(accelX - TARGET_ACCEL_X) <= ACCEL_DEADZONE &&
        abs(accelY - TARGET_ACCEL_Y) <= ACCEL_DEADZONE &&
        abs(accelZ - TARGET_ACCEL_Z) <= ACCEL_DEADZONE &&
        abs(gyroX - TARGET_GYRO) <= GYRO_DEADZONE &&
        abs(gyroY - TARGET_GYRO) <= GYRO_DEADZONE &&
        abs(gyroZ - TARGET_GYRO) <= GYRO_DEADZONE) {
      calibrationComplete = true;
      Serial.println("\n✓ Calibration converged!");
    } else {
      // Adjust offsets based on error
      // Accelerometer: offset adjustment is opposite to error
      if (abs(accelX - TARGET_ACCEL_X) > ACCEL_DEADZONE) {
        accelOffsetX -= (accelX - TARGET_ACCEL_X) / 8;
      }
      if (abs(accelY - TARGET_ACCEL_Y) > ACCEL_DEADZONE) {
        accelOffsetY -= (accelY - TARGET_ACCEL_Y) / 8;
      }
      if (abs(accelZ - TARGET_ACCEL_Z) > ACCEL_DEADZONE) {
        accelOffsetZ -= (accelZ - TARGET_ACCEL_Z) / 8;
      }
      
      // Gyroscope: offset adjustment is opposite to error
      if (abs(gyroX - TARGET_GYRO) > GYRO_DEADZONE) {
        gyroOffsetX -= gyroX / 4;
      }
      if (abs(gyroY - TARGET_GYRO) > GYRO_DEADZONE) {
        gyroOffsetY -= gyroY / 4;
      }
      if (abs(gyroZ - TARGET_GYRO) > GYRO_DEADZONE) {
        gyroOffsetZ -= gyroZ / 4;
      }
      
      // Write new offsets to MPU6050
      writeOffsets();
      delay(100); // Let sensor stabilize
    }
    
    // Safety limit
    if (iteration > 50) {
      Serial.println("\n⚠ Max iterations reached. Calibration may not be perfect.");
      Serial.println("   Ensure sensor is on a level surface and try again.");
      break;
    }
  }
}

void getRawValues(int16_t* ax, int16_t* ay, int16_t* az, 
                  int16_t* gx, int16_t* gy, int16_t* gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  
  *ax = (Wire.read() << 8) | Wire.read();
  *ay = (Wire.read() << 8) | Wire.read();
  *az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature
  *gx = (Wire.read() << 8) | Wire.read();
  *gy = (Wire.read() << 8) | Wire.read();
  *gz = (Wire.read() << 8) | Wire.read();
}

void writeOffsets() {
  // Write accelerometer offsets to hardware registers
  // CRITICAL: Preserve Temperature Compensation bit (Bit 0) in low bytes
  
  // Read existing TC bits from low byte registers
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x07);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  uint8_t tc_xa = Wire.read() & 0x01; // Extract TC bit for X-axis
  
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x09);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  uint8_t tc_ya = Wire.read() & 0x01; // Extract TC bit for Y-axis
  
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x0B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  uint8_t tc_za = Wire.read() & 0x01; // Extract TC bit for Z-axis
  
  // Write accelerometer offsets, preserving TC bits
  writeRegister(0x06, accelOffsetX >> 8);                      // XA_OFFSET_H
  writeRegister(0x07, (accelOffsetX & 0xFE) | tc_xa);          // XA_OFFSET_L (preserve TC bit)
  writeRegister(0x08, accelOffsetY >> 8);                      // YA_OFFSET_H
  writeRegister(0x09, (accelOffsetY & 0xFE) | tc_ya);          // YA_OFFSET_L (preserve TC bit)
  writeRegister(0x0A, accelOffsetZ >> 8);                      // ZA_OFFSET_H
  writeRegister(0x0B, (accelOffsetZ & 0xFE) | tc_za);          // ZA_OFFSET_L (preserve TC bit)
  
  // Write gyroscope offsets to hardware registers (no TC bits to worry about)
  writeRegister(0x13, gyroOffsetX >> 8);   // XG_OFFSET_H
  writeRegister(0x14, gyroOffsetX & 0xFF); // XG_OFFSET_L
  writeRegister(0x15, gyroOffsetY >> 8);   // YG_OFFSET_H
  writeRegister(0x16, gyroOffsetY & 0xFF); // YG_OFFSET_L
  writeRegister(0x17, gyroOffsetZ >> 8);   // ZG_OFFSET_H
  writeRegister(0x18, gyroOffsetZ & 0xFF); // ZG_OFFSET_L
}

void resetOffsets() {
  accelOffsetX = accelOffsetY = accelOffsetZ = 0;
  gyroOffsetX = gyroOffsetY = gyroOffsetZ = 0;
  writeOffsets();
}

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

void displayFinalOffsets() {
  Serial.println("Final Hardware Offset Values:");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.print("  Accel X Offset: "); Serial.println(accelOffsetX);
  Serial.print("  Accel Y Offset: "); Serial.println(accelOffsetY);
  Serial.print("  Accel Z Offset: "); Serial.println(accelOffsetZ);
  Serial.print("  Gyro X Offset:  "); Serial.println(gyroOffsetX);
  Serial.print("  Gyro Y Offset:  "); Serial.println(gyroOffsetY);
  Serial.print("  Gyro Z Offset:  "); Serial.println(gyroOffsetZ);
}