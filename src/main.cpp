#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <PID_v1.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <SPIFFS.h>
#include "DShotESC.h"

// BLE UART Setup
BLEServer* pServer = NULL;
BLECharacteristic* pTxCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;

#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// --- DSHOT Configuration ---
const gpio_num_t motorPins[4] = { GPIO_NUM_25, GPIO_NUM_26, GPIO_NUM_27, GPIO_NUM_14 }; // GPIO pins for DSHOT
const rmt_channel_t rmtChannels[4] = { RMT_CHANNEL_0, RMT_CHANNEL_1, RMT_CHANNEL_2, RMT_CHANNEL_3 }; // RMT channels
DShotESC motor[4]; // DShotESC objects for each motor

// DSHOT throttle range (0-1999 for esp32-esc library, not 0-2047)
const int dshotMin = 1;        // Minimum DSHOT value (motors armed but stopped)
const int dshotIdle = 150;     // Increased idle throttle for stubborn motors (was 100)
const int dshotMax = 1999;     // Maximum DSHOT value (esp32-esc uses 0-1999)
const int dshotArm = 0;        // Special DSHOT value for arming (motors off)

// Motor-specific minimum DSHOT values (some motors may need higher values)
const int motorMinDshot[4] = {150, 150, 150, 200}; // Motor 3 (index 3) gets higher minimum

// Current motor speeds for DSHOT
int currentMotorSpeeds[4] = {dshotArm, dshotArm, dshotArm, dshotArm};

// Add motor trim/offset to compensate for physical imbalances
int motorTrim[4] = {0, 0, 0, -15}; // Reduce motor 3 by 15 DSHOT units to balance thrust

// Power monitoring for capacitor diagnostics
const int BATTERY_VOLTAGE_PIN = 34;
const int CAPACITOR_VOLTAGE_PIN = 35;
float batteryVoltage = 0.0;
float capacitorVoltage = 0.0;

// --- Sensor and Controller Configuration ---
Adafruit_MPU6050 mpu;

// Custom I2C pins for MPU-6050
const int SDA_PIN = 33;
const int SCL_PIN = 32;

// Gyro from Adafruit Unified Sensor is rad/s; angles are degrees (use Arduino.h RAD_TO_DEG macro)

// PID_v1 sample time (ms) — must match control loop cadence (see delay at end of loop)
const int PID_SAMPLE_MS = 2;

// Outer angle PIDs: measured angle (deg) -> desired rate (deg/s)
const double Kp_angle = 6.0;
const double Ki_angle = 0.02;
const double Kd_angle = 0.01;

// Inner rate PIDs: rate error (deg/s) -> motor command; SETPID adjusts these
const double Kp_rate = 2.5;
const double Ki_rate = 0.08;
const double Kd_rate = 0.05;

// Yaw rate PID: hold yaw rate at 0
const double Kp_yaw = 2.0;
const double Ki_yaw = 0.05;
const double Kd_yaw = 0.0;

double rollAngleInput = 0, pitchAngleInput = 0;
double rollAngleSetpoint = 0, pitchAngleSetpoint = 0;
double rollRateSetpoint = 0, pitchRateSetpoint = 0;
double rollRateDeg = 0, pitchRateDeg = 0, yawRateDeg = 0;
double yawRateSetpoint = 0;
double rollOutput = 0, pitchOutput = 0, yawOutput = 0;

PID pidRollAngle(&rollAngleInput, &rollRateSetpoint, &rollAngleSetpoint, Kp_angle, Ki_angle, Kd_angle, DIRECT);
PID pidPitchAngle(&pitchAngleInput, &pitchRateSetpoint, &pitchAngleSetpoint, Kp_angle, Ki_angle, Kd_angle, DIRECT);
PID pidRollRate(&rollRateDeg, &rollOutput, &rollRateSetpoint, Kp_rate, Ki_rate, Kd_rate, DIRECT);
PID pidPitchRate(&pitchRateDeg, &pitchOutput, &pitchRateSetpoint, Kp_rate, Ki_rate, Kd_rate, DIRECT);
PID pidYawRate(&yawRateDeg, &yawOutput, &yawRateSetpoint, Kp_yaw, Ki_yaw, Kd_yaw, DIRECT);

// Attitude estimate (deg) and timing
float angleRoll = 0, anglePitch = 0;
float rollCalibOffset = 0, pitchCalibOffset = 0;
unsigned long lastTime = 0;

// Low-pass filter for accelerometer (reduces high-frequency vibration noise)
float filteredAccRoll = 0, filteredAccPitch = 0;
const float accelFilterAlpha = 0.1; // Stronger filtering for vibration reduction

// Safety variables
bool motorsArmed = true;
bool upsideDownDetected = false;
unsigned long upsideDownStartTime = 0;
const unsigned long UPSIDE_DOWN_TIMEOUT = 1000;

// Manual control variables
bool manualThrottleMode = false;
int manualThrottleValue = 0;
unsigned long manualThrottleTimeout = 0;
const unsigned long MANUAL_THROTTLE_DURATION = 10000;

// Base throttle for stabilization (DSHOT values)
int baseThrottle = 300; // DSHOT equivalent of hover point (adjusted for 0-1999 range)

// DSHOT Motor Control Functions
void dshotWriteAll(int throttle1, int throttle2, int throttle3, int throttle4) {
  // Apply motor trim to compensate for physical differences
  currentMotorSpeeds[0] = constrain(throttle1 + motorTrim[0], motorMinDshot[0], dshotMax);
  currentMotorSpeeds[1] = constrain(throttle2 + motorTrim[1], motorMinDshot[1], dshotMax);
  currentMotorSpeeds[2] = constrain(throttle3 + motorTrim[2], motorMinDshot[2], dshotMax);
  currentMotorSpeeds[3] = constrain(throttle4 + motorTrim[3], motorMinDshot[3], dshotMax);
  
  // Send DSHOT commands to all motors simultaneously using DShotESC library
  for (int i = 0; i < 4; i++) {
    motor[i].sendThrottle(currentMotorSpeeds[i]);
  }
}

void dshotWriteMotor(int motorIndex, int throttle) {
  if (motorIndex >= 0 && motorIndex < 4) {
    currentMotorSpeeds[motorIndex] = constrain(throttle, motorMinDshot[motorIndex], dshotMax);
    motor[motorIndex].sendThrottle(currentMotorSpeeds[motorIndex]);
  }
}

void dshotArmAll() {
  // Send arming command (0) to all motors
  for (int i = 0; i < 4; i++) {
    motor[i].sendThrottle(dshotArm);
    currentMotorSpeeds[i] = dshotArm;
  }
}

void dshotStopAll() {
  // Send motor-specific minimums to all motors
  for (int i = 0; i < 4; i++) {
    motor[i].sendThrottle(motorMinDshot[i]);
    currentMotorSpeeds[i] = motorMinDshot[i];
  }
}

// BLE Communication Functions
void sendBLE(String message) {
  if (deviceConnected) {
    pTxCharacteristic->setValue(message.c_str());
    pTxCharacteristic->notify();
  }
  Serial.println(message);
}

void logToFile(String message) {
  File file = SPIFFS.open("/flight_log.txt", FILE_APPEND);
  if (file) {
    String timestamp = String(millis() / 1000);
    file.println("[" + timestamp + "s] " + message);
    file.close();
  }
}

// Power monitoring functions
float readBatteryVoltage() {
  int rawValue = analogRead(BATTERY_VOLTAGE_PIN);
  return (rawValue / 4095.0) * 3.3 * 4.0;
}

float readCapacitorVoltage() {
  int rawValue = analogRead(CAPACITOR_VOLTAGE_PIN);
  return (rawValue / 4095.0) * 3.3 * 4.0;
}

void monitorPowerSupply() {
  batteryVoltage = readBatteryVoltage();
  capacitorVoltage = readCapacitorVoltage();
  sendBLE("POWER: Battery=" + String(batteryVoltage, 2) + "V, Capacitor=" + String(capacitorVoltage, 2) + "V");
}

// BLE Server Callbacks
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      deviceConnected = true;
      sendBLE("=== BLE Client Connected ===");
      sendBLE("DSHOT Drone Flight Stabilization Ready");
    };

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
      Serial.println("BLE Client Disconnected!");
    }
};

// BLE Command Handler with DSHOT commands
class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      std::string rxValue = pCharacteristic->getValue();

      if (rxValue.length() > 0) {
        String command = String(rxValue.c_str());
        command.trim();
        
        Serial.println("Received BLE command: " + command);
        logToFile("CMD: " + command);
        
        if (command == "STATUS") {
          sendBLE("DSHOT Mode - Roll: " + String(angleRoll, 2) + "°, Pitch: " + String(anglePitch, 2) + "°");
          sendBLE("Angle PID: Kp=" + String(pidRollAngle.GetKp()) + " Ki=" + String(pidRollAngle.GetKi()) + " Kd=" + String(pidRollAngle.GetKd()));
          sendBLE("Rate PID: Kp=" + String(pidRollRate.GetKp()) + " Ki=" + String(pidRollRate.GetKi()) + " Kd=" + String(pidRollRate.GetKd()));
          sendBLE("Yaw PID: Kp=" + String(pidYawRate.GetKp()) + " Ki=" + String(pidYawRate.GetKi()) + " Kd=" + String(pidYawRate.GetKd()));
          sendBLE("DSHOT Values: [" + String(currentMotorSpeeds[0]) + "," + String(currentMotorSpeeds[1]) + 
                 "," + String(currentMotorSpeeds[2]) + "," + String(currentMotorSpeeds[3]) + "]");
        } else if (command.startsWith("DSHOT ")) {
          // Manual DSHOT control: "DSHOT 500"
          int newDshot = command.substring(6).toInt();
          if (newDshot >= dshotMin && newDshot <= dshotMax) {
            manualThrottleMode = true;
            manualThrottleValue = newDshot;
            manualThrottleTimeout = millis() + MANUAL_THROTTLE_DURATION;
            dshotWriteAll(newDshot, newDshot, newDshot, newDshot);
            sendBLE("Manual DSHOT set to: " + String(newDshot));
            logToFile("Manual DSHOT: " + String(newDshot));
          } else {
            sendBLE("Invalid DSHOT. Range: " + String(dshotMin) + "-" + String(dshotMax));
          }
        } else if (command.startsWith("SETBASE ")) {
          // Set base DSHOT for stabilization: "SETBASE 600"
          int newBaseDshot = command.substring(8).toInt();
          if (newBaseDshot >= dshotIdle && newBaseDshot <= dshotMax) {
            baseThrottle = newBaseDshot;
            sendBLE("Base DSHOT throttle set to: " + String(baseThrottle));
            logToFile("Base DSHOT changed to: " + String(baseThrottle));
          } else {
            sendBLE("Invalid base DSHOT. Range: " + String(dshotIdle) + "-" + String(dshotMax));
          }
        } else if (command.startsWith("SETPID ")) {
          // Inner rate PID: "SETPID 2.5 0.08 0.05"
          int space1 = command.indexOf(' ', 7);
          int space2 = command.indexOf(' ', space1 + 1);
          
          if (space1 > 0 && space2 > 0) {
            double newKp = command.substring(7, space1).toFloat();
            double newKi = command.substring(space1 + 1, space2).toFloat();
            double newKd = command.substring(space2 + 1).toFloat();
            
            if (newKp >= 0.0 && newKp <= 20.0 && newKi >= 0.0 && newKi <= 5.0 && newKd >= 0.0 && newKd <= 15.0) {
              pidRollRate.SetTunings(newKp, newKi, newKd);
              pidPitchRate.SetTunings(newKp, newKi, newKd);
              sendBLE("Rate PID: Kp=" + String(newKp, 3) + ", Ki=" + String(newKi, 3) + ", Kd=" + String(newKd, 3));
              logToFile("Rate PID: " + String(newKp, 3) + "," + String(newKi, 3) + "," + String(newKd, 3));
            } else {
              sendBLE("Invalid PID. Kp(0-20), Ki(0-5), Kd(0-15)");
            }
          }
        } else if (command.startsWith("SETANGLEPID ")) {
          int space1 = command.indexOf(' ', 12);
          int space2 = command.indexOf(' ', space1 + 1);
          if (space1 > 0 && space2 > 0) {
            double newKp = command.substring(12, space1).toFloat();
            double newKi = command.substring(space1 + 1, space2).toFloat();
            double newKd = command.substring(space2 + 1).toFloat();
            if (newKp >= 0.0 && newKp <= 30.0 && newKi >= 0.0 && newKi <= 2.0 && newKd >= 0.0 && newKd <= 2.0) {
              pidRollAngle.SetTunings(newKp, newKi, newKd);
              pidPitchAngle.SetTunings(newKp, newKi, newKd);
              sendBLE("Angle PID: Kp=" + String(newKp, 3) + ", Ki=" + String(newKi, 3) + ", Kd=" + String(newKd, 3));
              logToFile("Angle PID: " + String(newKp, 3) + "," + String(newKi, 3) + "," + String(newKd, 3));
            } else {
              sendBLE("Invalid angle PID. Kp(0-30), Ki(0-2), Kd(0-2)");
            }
          }
        } else if (command.startsWith("SETYAWPID ")) {
          int space1 = command.indexOf(' ', 10);
          int space2 = command.indexOf(' ', space1 + 1);
          if (space1 > 0 && space2 > 0) {
            double newKp = command.substring(10, space1).toFloat();
            double newKi = command.substring(space1 + 1, space2).toFloat();
            double newKd = command.substring(space2 + 1).toFloat();
            if (newKp >= 0.0 && newKp <= 20.0 && newKi >= 0.0 && newKi <= 2.0 && newKd >= 0.0 && newKd <= 5.0) {
              pidYawRate.SetTunings(newKp, newKi, newKd);
              sendBLE("Yaw PID: Kp=" + String(newKp, 3) + ", Ki=" + String(newKi, 3) + ", Kd=" + String(newKd, 3));
              logToFile("Yaw PID: " + String(newKp, 3) + "," + String(newKi, 3) + "," + String(newKd, 3));
            } else {
              sendBLE("Invalid yaw PID. Kp(0-20), Ki(0-2), Kd(0-5)");
            }
          }
        } else if (command == "STOP" || command == "KILL") {
          manualThrottleMode = false;
          dshotStopAll();
          sendBLE("=== MOTORS STOPPED ===");
          logToFile("EMERGENCY STOP - Motors killed via BLE command");
        } else if (command == "ARM") {
          if (!motorsArmed) {
            motorsArmed = true;
            upsideDownDetected = false;
            sendBLE("=== MOTORS RE-ARMED ===");
            logToFile("Motors re-armed via BLE command");
          } else {
            sendBLE("Motors already armed");
          }
        } else if (command == "DISARM") {
          motorsArmed = false;
          manualThrottleMode = false;
          dshotArmAll();
          sendBLE("=== MOTORS DISARMED ===");
          logToFile("MANUAL DISARM - Motors disarmed via BLE command");
        } else if (command.startsWith("MOTOR ")) {
          // Individual motor test: "MOTOR 0 500"
          int spaceIndex = command.indexOf(' ', 6);
          if (spaceIndex > 0) {
            int motorIndex = command.substring(6, spaceIndex).toInt();
            int dshot = command.substring(spaceIndex + 1).toInt();
            
            if (motorIndex >= 0 && motorIndex < 4 && dshot >= dshotMin && dshot <= dshotMax) {
              dshotWriteMotor(motorIndex, dshot);
              sendBLE("Motor " + String(motorIndex) + " (Pin " + String(motorPins[motorIndex]) + ") set to DSHOT " + String(dshot));
              logToFile("Individual motor test: Motor " + String(motorIndex) + " = " + String(dshot));
            } else {
              sendBLE("Invalid motor test. Format: MOTOR <0-3> <dshot>");
              sendBLE("Example: MOTOR 0 500");
            }
          }
        } else {
          sendBLE("Unknown command: " + command);
          sendBLE("CMD: STOP ARM DISARM STATUS DSHOT SETBASE SETPID(rate) SETANGLEPID SETYAWPID MOTOR");
        }
      }
    }
};

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("=== DSHOT Drone Initialization ===");
  sendBLE("=== DSHOT Drone Starting ===");

  // Initialize SPIFFS
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed");
  } else {
    Serial.println("SPIFFS mounted - flight logging enabled");
  }

  // Initialize BLE
  BLEDevice::init("DroneStabilizer_DSHOT");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic * pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE);
  pRxCharacteristic->setCallbacks(new MyCallbacks());

  pService->start();
  pServer->getAdvertising()->start();
  Serial.println("BLE initialized - Device name: DroneStabilizer_DSHOT");

  // Initialize DSHOT for each motor using proper DShotESC API
  sendBLE("Initializing DSHOT600 protocol...");
  for (int i = 0; i < 4; i++) {
    motor[i].install(motorPins[i], rmtChannels[i]);
    motor[i].init();
    motor[i].setReversed(false);
    motor[i].set3DMode(false); // Normal quadcopter mode, not bidirectional
    sendBLE("Motor " + String(i) + " (Pin " + String(motorPins[i]) + ") DSHOT600 initialized");
    delay(100);
  }

  // DSHOT arming sequence
  sendBLE("Arming ESCs with DSHOT protocol...");
  dshotArmAll();
  delay(2000);
  
  sendBLE("Setting motors to idle DSHOT...");
  dshotWriteAll(dshotIdle, dshotIdle, dshotIdle, dshotIdle);
  delay(1000);

  // Test each motor individually with beep sequence
  sendBLE("=== DSHOT Motor Testing ===");
  for (int i = 0; i < 4; i++) {
    sendBLE("Testing Motor " + String(i) + " with beep sequence...");
    // Beep to confirm motor is responding
    for (int beep = 1; beep <= 3; beep++) {
      motor[i].beep(beep);
      delay(200);
    }
    
    sendBLE("Testing Motor " + String(i) + " at DSHOT 800...");
    dshotWriteMotor(i, 800);
    delay(2000);
    dshotWriteMotor(i, dshotIdle);
    delay(500);
  }
  sendBLE("DSHOT motor testing complete");

  // Initialize MPU-6050 with enhanced calibration
  sendBLE("Initializing MPU6050 sensor...");
  Wire.begin(SDA_PIN, SCL_PIN);
  
  if (!mpu.begin()) {
    sendBLE("ERROR: MPU6050 not found!");
    while (1) { delay(10); }
  }
  
  sendBLE("MPU6050 found - performing extended calibration...");
  
  // Enhanced sensor configuration for better stability
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G); // Reduced from 8G for better resolution
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_10_HZ); // Lower bandwidth for less noise
  
  // Calibration period - keep drone absolutely still
  sendBLE("CALIBRATION: Keep drone PERFECTLY STILL for 10 seconds...");
  rollCalibOffset = 0;
  pitchCalibOffset = 0;
  const int calibSamples = 100;
  
  for (int i = 0; i < calibSamples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    float accRoll = atan2(a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180 / PI;
    float accPitch = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;
    
    rollCalibOffset += accRoll;
    pitchCalibOffset += accPitch;
    delay(100);
  }
  
  rollCalibOffset /= calibSamples;
  pitchCalibOffset /= calibSamples;
  
  sendBLE("Calibration complete - Roll offset: " + String(rollCalibOffset, 2) + "°, Pitch offset: " + String(pitchCalibOffset, 2) + "°");

  sendBLE("Initializing cascade PID (angle + rate + yaw)...");
  pidRollAngle.SetSampleTime(PID_SAMPLE_MS);
  pidPitchAngle.SetSampleTime(PID_SAMPLE_MS);
  pidRollRate.SetSampleTime(PID_SAMPLE_MS);
  pidPitchRate.SetSampleTime(PID_SAMPLE_MS);
  pidYawRate.SetSampleTime(PID_SAMPLE_MS);

  pidRollAngle.SetTunings(Kp_angle, Ki_angle, Kd_angle);
  pidPitchAngle.SetTunings(Kp_angle, Ki_angle, Kd_angle);
  pidRollRate.SetTunings(Kp_rate, Ki_rate, Kd_rate);
  pidPitchRate.SetTunings(Kp_rate, Ki_rate, Kd_rate);
  pidYawRate.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);

  pidRollAngle.SetMode(AUTOMATIC);
  pidPitchAngle.SetMode(AUTOMATIC);
  pidRollRate.SetMode(AUTOMATIC);
  pidPitchRate.SetMode(AUTOMATIC);
  pidYawRate.SetMode(AUTOMATIC);

  pidRollAngle.SetOutputLimits(-300, 300);
  pidPitchAngle.SetOutputLimits(-300, 300);
  pidRollRate.SetOutputLimits(-1000, 1000);
  pidPitchRate.SetOutputLimits(-1000, 1000);
  pidYawRate.SetOutputLimits(-200, 200);

  lastTime = micros();
  
  sendBLE("=== DSHOT STABILIZATION SYSTEM READY ===");
  sendBLE("Control loop ~" + String(1000 / PID_SAMPLE_MS) + " Hz (PID sample " + String(PID_SAMPLE_MS) + " ms)");
  logToFile("DSHOT system initialized and ready");
}

void loop() {
  // Read Sensor Data with enhanced vibration filtering for rigid MPU mounting
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  unsigned long currentTime = micros();
  float dt = (currentTime - lastTime) / 1000000.0;
  lastTime = currentTime;
  if (dt <= 0.0f || dt > 0.05f) {
    dt = (float)PID_SAMPLE_MS / 1000.0f;
  }

  // Calculate raw angles (deg)
  float rawAccRoll = atan2(a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180 / PI;
  float rawAccPitch = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;

  // Apply low-pass filter to accelerometer data (reduces vibration noise)
  filteredAccRoll = filteredAccRoll * (1.0 - accelFilterAlpha) + rawAccRoll * accelFilterAlpha;
  filteredAccPitch = filteredAccPitch * (1.0 - accelFilterAlpha) + rawAccPitch * accelFilterAlpha;

  // Gyro is rad/s (Adafruit); integrate in degrees for complementary filter
  float rollRateStep = (float)((double)g.gyro.y * RAD_TO_DEG * dt);
  float pitchRateStep = (float)((double)g.gyro.x * RAD_TO_DEG * dt);
  angleRoll = 0.98f * (angleRoll + rollRateStep) + 0.02f * filteredAccRoll;
  anglePitch = 0.98f * (anglePitch + pitchRateStep) + 0.02f * filteredAccPitch;

  // Measured angles relative to calibration (level at power-on)
  rollAngleInput = (double)(angleRoll - rollCalibOffset);
  pitchAngleInput = (double)(anglePitch - pitchCalibOffset);

  // Body rates (deg/s) for inner loops and yaw
  rollRateDeg = (double)g.gyro.y * RAD_TO_DEG;
  pitchRateDeg = (double)g.gyro.x * RAD_TO_DEG;
  yawRateDeg = (double)g.gyro.z * RAD_TO_DEG;

  const double angleDeadband = 0.1;
  if (fabs(rollAngleInput) < angleDeadband) rollAngleInput = 0.0;
  if (fabs(pitchAngleInput) < angleDeadband) pitchAngleInput = 0.0;

  // Safety checks (same as before)
  bool currentlyUpsideDown = (abs(angleRoll) > 120 || abs(anglePitch) > 120);
  if (currentlyUpsideDown && motorsArmed) {
    if (!upsideDownDetected) {
      upsideDownDetected = true;
      upsideDownStartTime = millis();
      sendBLE("WARNING: Upside down detected!");
    } else if (millis() - upsideDownStartTime > UPSIDE_DOWN_TIMEOUT) {
      motorsArmed = false;
      manualThrottleMode = false;
      dshotArmAll();
      sendBLE("=== SAFETY DISARM ===");
    }
  } else if (!currentlyUpsideDown) {
    upsideDownDetected = false;
  }

  if (!motorsArmed) {
    dshotArmAll();
    static unsigned long lastDisarmedTelemetry = 0;
    if (millis() - lastDisarmedTelemetry > 1000) {
      sendBLE("DISARMED - Send 'ARM' command to re-enable motors");
      lastDisarmedTelemetry = millis();
    }
    delay(10);
    return;
  }

  // Handle manual throttle mode
  if (manualThrottleMode) {
    if (millis() > manualThrottleTimeout) {
      manualThrottleMode = false;
      sendBLE("Manual DSHOT mode expired - resuming stabilization");
    } else {
      dshotWriteAll(manualThrottleValue, manualThrottleValue, manualThrottleValue, manualThrottleValue);
      delay(1); // Much shorter delay possible with DSHOT
      return;
    }
  }

  // Cascade: angle -> rate setpoint -> motor torque; yaw holds zero yaw rate
  pidRollAngle.Compute();
  pidPitchAngle.Compute();
  pidRollRate.Compute();
  pidPitchRate.Compute();
  pidYawRate.Compute();

  // X-configuration + yaw (FL/BR +yaw, FR/BL -yaw)
  int motorSpeed[4];
  motorSpeed[0] = baseThrottle - (int)rollOutput + (int)pitchOutput + (int)yawOutput; // Front-Left
  motorSpeed[1] = baseThrottle + (int)rollOutput + (int)pitchOutput - (int)yawOutput; // Front-Right
  motorSpeed[2] = baseThrottle + (int)rollOutput - (int)pitchOutput + (int)yawOutput; // Back-Right
  motorSpeed[3] = baseThrottle - (int)rollOutput - (int)pitchOutput - (int)yawOutput; // Back-Left

  // Apply DSHOT commands to all motors
  dshotWriteAll(motorSpeed[0], motorSpeed[1], motorSpeed[2], motorSpeed[3]);

  // Send telemetry every 100ms (can be faster with DSHOT)
  static unsigned long lastTelemetry = 0;
  if (millis() - lastTelemetry > 100) {
    String telemetry = "DSHOT R:" + String(angleRoll, 1) + "° P:" + String(anglePitch, 1) +
                      "° out[" + String(rollOutput, 0) + "," + String(pitchOutput, 0) + "," + String(yawOutput, 0) + "]" +
                      " DSHOT[" + String(currentMotorSpeeds[0]) + "," + String(currentMotorSpeeds[1]) +
                      "," + String(currentMotorSpeeds[2]) + "," + String(currentMotorSpeeds[3]) + "]";
    
    sendBLE(telemetry);
    logToFile(telemetry);
    lastTelemetry = millis();
  }

  // BLE connection management
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }

  delay(1); // Much shorter delay possible with DSHOT's speed
}