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

// BLE UART Setup
BLEServer* pServer = NULL;
BLECharacteristic* pTxCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;

#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// --- Configuration ---
const int motorPins[4] = { 18, 5, 17, 22 }; // GPIO pins for motors
const int pwmChannels[4] = {0, 1, 2, 3};   // Use a separate PWM channel for each motor
const int pwmFrequency = 50;               // 50 Hz for standard ESCs
const int pwmResolution = 16;              // 16-bit PWM (0-65535)

// Define the throttle range based on your calibrated ESCs
const int minThrottle = 3277; // ~1000us pulse (idle/off) - for ESC arming
const int idleThrottle = 3700; // Increased from 3440 to 3700 for testing Motor 3
const int maxTestThrottle = 4915; // A safe medium throttle for testing (~1500us)

// Motor-specific minimum throttles (some motors need higher minimums)
const int motorMinThrottles[4] = {3700, 3700, 3700, 3700}; // All motors at higher idle for testing

// --- Sensor and Controller Configuration ---
Adafruit_MPU6050 mpu;

// Custom I2C pins for MPU-6050
const int SDA_PIN = 33;
const int SCL_PIN = 32;

// PID tuning parameters - More conservative values
const double Kp = 0.5, Ki = 0.1, Kd = 0.05;

// PID Controller variables for Roll
double rollSetpoint, rollInput, rollOutput;
PID pidRoll(&rollInput, &rollOutput, &rollSetpoint, Kp, Ki, Kd, DIRECT);

// PID Controller variables for Pitch
double pitchSetpoint, pitchInput, pitchOutput;
PID pidPitch(&pitchInput, &pitchOutput, &pitchSetpoint, Kp, Ki, Kd, DIRECT);

// Variables for calculating angles from sensor data
float angleRoll, anglePitch;
unsigned long lastTime;

// Safety variables
bool motorsArmed = true;
bool upsideDownDetected = false;
unsigned long upsideDownStartTime = 0;
const unsigned long UPSIDE_DOWN_TIMEOUT = 1000; // 1 second timeout

// BLE Communication Functions
void sendBLE(String message) {
  if (deviceConnected) {
    pTxCharacteristic->setValue(message.c_str());
    pTxCharacteristic->notify();
  }
  Serial.println(message); // Also send to USB serial
}

void logToFile(String message) {
  File file = SPIFFS.open("/flight_log.txt", FILE_APPEND);
  if (file) {
    String timestamp = String(millis() / 1000);
    file.println("[" + timestamp + "s] " + message);
    file.close();
  }
}

// BLE Server Callbacks
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      deviceConnected = true;
      sendBLE("=== BLE Client Connected ===");
      sendBLE("Drone Flight Stabilization Ready");
    };

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
      Serial.println("BLE Client Disconnected!");
    }
};

// BLE Command Handler
class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      std::string rxValue = pCharacteristic->getValue();

      if (rxValue.length() > 0) {
        String command = String(rxValue.c_str());
        command.trim();
        
        Serial.println("Received BLE command: " + command);
        logToFile("CMD: " + command);
        
        // Handle special commands
        if (command == "GETLOG") {
          File file = SPIFFS.open("/flight_log.txt", FILE_READ);
          if (file) {
            sendBLE("=== FLIGHT LOG START ===");
            while (file.available()) {
              String line = file.readStringUntil('\n');
              sendBLE(line);
              delay(50);
            }
            file.close();
            sendBLE("=== FLIGHT LOG END ===");
          } else {
            sendBLE("No flight log found");
          }
        } else if (command == "CLEARLOG") {
          SPIFFS.remove("/flight_log.txt");
          sendBLE("Flight log cleared");
        } else if (command == "STATUS") {
          sendBLE("Roll: " + String(angleRoll, 2) + "°, Pitch: " + String(anglePitch, 2) + "°");
          sendBLE("PID: Kp=" + String(Kp) + ", Ki=" + String(Ki) + ", Kd=" + String(Kd));
        } else if (command.startsWith("THROTTLE ")) {
          // Manual throttle control: "THROTTLE 3600"
          int newThrottle = command.substring(9).toInt();
          if (newThrottle >= minThrottle && newThrottle <= maxTestThrottle) {
            // Override the idle throttle temporarily
            for (int i = 0; i < 4; i++) {
              ledcWrite(pwmChannels[i], newThrottle);
            }
            sendBLE("Manual throttle set to: " + String(newThrottle));
            logToFile("Manual throttle: " + String(newThrottle));
          } else {
            sendBLE("Invalid throttle. Range: " + String(minThrottle) + "-" + String(maxTestThrottle));
          }
        } else if (command == "HOVER") {
          // Find hover point automatically
          sendBLE("=== HOVER POINT SEARCH ===");
          sendBLE("Gradually increasing throttle...");
          logToFile("Starting hover point search");
          
          for (int throttle = idleThrottle; throttle <= maxTestThrottle; throttle += 20) {
            for (int i = 0; i < 4; i++) {
              ledcWrite(pwmChannels[i], throttle);
            }
            sendBLE("Testing throttle: " + String(throttle));
            delay(2000); // Hold each level for 2 seconds
            
            // Check if we're close to hover (very low angles)
            if (abs(angleRoll) < 2.0 && abs(anglePitch) < 2.0) {
              sendBLE("Potential hover point found at: " + String(throttle));
            }
          }
          sendBLE("=== HOVER SEARCH COMPLETE ===");
        } else if (command == "STOP" || command == "KILL") {
          // Emergency stop - kill all motors immediately
          for (int i = 0; i < 4; i++) {
            ledcWrite(pwmChannels[i], minThrottle);
          }
          sendBLE("=== MOTORS STOPPED ===");
          sendBLE("All motors set to minimum throttle");
          logToFile("EMERGENCY STOP - Motors killed via BLE command");
        } else if (command == "START") {
          // Resume normal operation
          sendBLE("=== MOTORS RESTARTED ===");
          sendBLE("Resuming normal stabilization");
          logToFile("Motors restarted via BLE command");
        } else if (command == "ARM") {
          // Re-arm motors after safety disarm
          if (!motorsArmed) {
            motorsArmed = true;
            upsideDownDetected = false; // Reset safety state
            sendBLE("=== MOTORS RE-ARMED ===");
            sendBLE("Stabilization system re-enabled");
            sendBLE("WARNING: Ensure drone is right-side up!");
            logToFile("Motors re-armed via BLE command");
          } else {
            sendBLE("Motors already armed");
          }
        } else if (command == "DISARM") {
          // Manually disarm motors for safety
          motorsArmed = false;
          for (int i = 0; i < 4; i++) {
            ledcWrite(pwmChannels[i], minThrottle);
          }
          sendBLE("=== MOTORS DISARMED ===");
          sendBLE("Motors safely disarmed via manual command");
          sendBLE("Send 'ARM' to re-enable when ready");
          logToFile("MANUAL DISARM - Motors disarmed via BLE command");
        } else if (command.startsWith("MOTOR ")) {
          // Individual motor test: "MOTOR 3 3800" (motor index, throttle)
          int spaceIndex = command.indexOf(' ', 6);
          if (spaceIndex > 0) {
            int motorIndex = command.substring(6, spaceIndex).toInt();
            int throttle = command.substring(spaceIndex + 1).toInt();
            
            if (motorIndex >= 0 && motorIndex < 4 && throttle >= minThrottle && throttle <= maxTestThrottle) {
              // Test individual motor
              ledcWrite(pwmChannels[motorIndex], throttle);
              sendBLE("Motor " + String(motorIndex) + " (Pin " + String(motorPins[motorIndex]) + ") set to " + String(throttle));
              logToFile("Individual motor test: Motor " + String(motorIndex) + " = " + String(throttle));
            } else {
              sendBLE("Invalid motor test. Format: MOTOR <0-3> <throttle>");
              sendBLE("Example: MOTOR 3 3800");
            }
          } else {
            sendBLE("Invalid format. Use: MOTOR <0-3> <throttle>");
          }
        } else {
          sendBLE("Unknown command: " + command);
          sendBLE("Available: STOP, START, ARM, DISARM, STATUS, GETLOG, CLEARLOG, THROTTLE <value>, HOVER, MOTOR <0-3> <throttle>");
        }
      }
    }
};

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("=== Motor 4 Diagnostic Test ===");
  sendBLE("=== Motor 4 Diagnostic Starting ===");

  // Initialize SPIFFS for flight data logging
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed");
  } else {
    Serial.println("SPIFFS mounted - flight logging enabled");
  }

  // Initialize BLE
  BLEDevice::init("DroneStabilizer");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pTxCharacteristic = pService->createCharacteristic(
                                         CHARACTERISTIC_UUID_TX,
                                         BLECharacteristic::PROPERTY_NOTIFY
                                       );
                      
  pTxCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic * pRxCharacteristic = pService->createCharacteristic(
                                           CHARACTERISTIC_UUID_RX,
                                           BLECharacteristic::PROPERTY_WRITE
                                         );

  pRxCharacteristic->setCallbacks(new MyCallbacks());

  pService->start();
  pServer->getAdvertising()->start();

  Serial.println("BLE initialized - Device name: DroneStabilizer");

  // Configure and arm each motor's ESC with individual testing
  sendBLE("Initializing and testing each motor individually...");
  
  for (int i = 0; i < 4; i++) {
    ledcSetup(pwmChannels[i], pwmFrequency, pwmResolution);
    ledcAttachPin(motorPins[i], pwmChannels[i]);
    ledcWrite(pwmChannels[i], minThrottle); // Send arming signal
    
    sendBLE("Motor " + String(i) + " (Pin " + String(motorPins[i]) + ") initialized");
    delay(500);
  }
  
  sendBLE("All motors armed. Testing each motor individually...");
  delay(3000);
  
  // Test each motor individually at startup
  for (int i = 0; i < 4; i++) {
    sendBLE("Testing Motor " + String(i) + " (Pin " + String(motorPins[i]) + ") at 3600...");
    
    // Re-initialize the specific motor before testing
    ledcDetachPin(motorPins[i]);
    delay(100);
    ledcSetup(pwmChannels[i], pwmFrequency, pwmResolution);
    ledcAttachPin(motorPins[i], pwmChannels[i]);
    delay(100);
    
    ledcWrite(pwmChannels[i], 3600); // Test throttle
    delay(3000); // Longer test time
    ledcWrite(pwmChannels[i], minThrottle); // Back to minimum
    delay(1000);
    
    // Test at higher throttle for problem motors
    if (i == 0 || i == 3) { // Motor 0 and 3 had issues
      sendBLE("Re-testing Motor " + String(i) + " at higher throttle (4000)...");
      ledcWrite(pwmChannels[i], 4000);
      delay(3000);
      ledcWrite(pwmChannels[i], minThrottle);
      delay(1000);
    }
  }
  
  sendBLE("Individual motor tests complete. Waiting 2 seconds...");
  delay(2000);

  sendBLE("Motors armed. Waiting 5 seconds for ESC initialization...");
  delay(5000); // Increased from 3 to 5 seconds for slower ESCs

  // Initialize MPU-6050
  sendBLE("Initializing MPU6050 sensor...");
  Wire.begin(SDA_PIN, SCL_PIN);
  
  if (!mpu.begin()) {
    sendBLE("ERROR: MPU6050 not found!");
    Serial.println("Failed to find MPU6050 chip - halting");
    while (1) { delay(10); }
  }
  
  sendBLE("MPU6050 found and configured");
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  delay(100);

  // Initialize PID Controllers
  sendBLE("Initializing PID controllers...");
  rollSetpoint = 0;  // Target level position
  pitchSetpoint = 0;
  pidRoll.SetMode(AUTOMATIC);
  pidPitch.SetMode(AUTOMATIC);
  pidRoll.SetOutputLimits(-250, 250);
  pidPitch.SetOutputLimits(-250, 250);

  lastTime = micros();
  
  sendBLE("=== STABILIZATION SYSTEM READY ===");
  sendBLE("Commands: STATUS, GETLOG, CLEARLOG, STOP, START, ARM, DISARM, THROTTLE <value>, HOVER, MOTOR <0-3> <throttle>");
  logToFile("System initialized and ready");
}

void loop() {
  // Read Sensor Data
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Calculate Current Angle (Roll & Pitch) - Standard orientation
  // MPU board square with drone frame, VCC pointing forward
  unsigned long currentTime = micros();
  float dt = (currentTime - lastTime) / 1000000.0;
  lastTime = currentTime;

  // Standard axis mapping for square-mounted MPU
  float accRoll = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;
  float accPitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180 / PI;

  angleRoll = 0.98 * (angleRoll + g.gyro.x * dt) + 0.02 * accRoll;
  anglePitch = 0.98 * (anglePitch + g.gyro.y * dt) + 0.02 * accPitch;

  // Check if drone is upside down (both roll and pitch > 120° or < -120°)
  bool currentlyUpsideDown = (abs(angleRoll) > 120 || abs(anglePitch) > 120);
  
  if (currentlyUpsideDown && motorsArmed) {
    if (!upsideDownDetected) {
      // First time detecting upside down
      upsideDownDetected = true;
      upsideDownStartTime = millis();
      sendBLE("WARNING: Upside down detected!");
      logToFile("WARNING: Upside down position detected");
    } else if (millis() - upsideDownStartTime > UPSIDE_DOWN_TIMEOUT) {
      // Been upside down for too long - disarm motors
      motorsArmed = false;
      for (int i = 0; i < 4; i++) {
        ledcWrite(pwmChannels[i], minThrottle);
      }
      sendBLE("=== SAFETY DISARM ===");
      sendBLE("Motors disarmed - drone upside down too long");
      logToFile("SAFETY DISARM - Motors disarmed due to upside down position");
    }
  } else if (!currentlyUpsideDown) {
    // Reset upside down detection if drone is right-side up
    upsideDownDetected = false;
  }

  // Only run stabilization if motors are armed
  if (!motorsArmed) {
    // Keep motors at minimum throttle when disarmed
    for (int i = 0; i < 4; i++) {
      ledcWrite(pwmChannels[i], minThrottle);
    }
    
    // Send disarmed status in telemetry
    static unsigned long lastDisarmedTelemetry = 0;
    if (millis() - lastDisarmedTelemetry > 1000) {
      sendBLE("DISARMED - Send 'ARM' command to re-enable motors");
      lastDisarmedTelemetry = millis();
    }
    
    // Skip normal stabilization
    delay(10);
    return;
  }

  // PID Calculation
  rollInput = angleRoll;
  pitchInput = anglePitch;

  pidRoll.Compute();
  pidPitch.Compute();

  // Calculate Individual Motor Speeds
  // Motor layout: 0=Front-Left(18), 1=Front-Right(5), 2=Back-Right(17), 3=Back-Left(22)
  // X-configuration mixing for stabilization
  int motorSpeed[4];
  motorSpeed[0] = idleThrottle - rollOutput + pitchOutput; // Front-Left
  motorSpeed[1] = idleThrottle + rollOutput + pitchOutput; // Front-Right
  motorSpeed[2] = idleThrottle + rollOutput - pitchOutput; // Back-Right
  motorSpeed[3] = idleThrottle - rollOutput - pitchOutput; // Back-Left

  // Add testing boost and apply to motors with motor-specific minimums
  for (int i = 0; i < 4; i++) {
    int finalSpeed = constrain(motorSpeed[i] + 100, motorMinThrottles[i], maxTestThrottle);
    ledcWrite(pwmChannels[i], finalSpeed);
  }

  // Send telemetry data over BLE every 200ms
  static unsigned long lastTelemetry = 0;
  if (millis() - lastTelemetry > 200) {
    // Debug: Show raw motor calculations before constraints
    int rawMotorSpeeds[4];
    rawMotorSpeeds[0] = motorSpeed[0] + 100;
    rawMotorSpeeds[1] = motorSpeed[1] + 100;
    rawMotorSpeeds[2] = motorSpeed[2] + 100;
    rawMotorSpeeds[3] = motorSpeed[3] + 100;
    
    int finalMotorSpeeds[4];
    finalMotorSpeeds[0] = constrain(rawMotorSpeeds[0], motorMinThrottles[0], maxTestThrottle);
    finalMotorSpeeds[1] = constrain(rawMotorSpeeds[1], motorMinThrottles[1], maxTestThrottle);
    finalMotorSpeeds[2] = constrain(rawMotorSpeeds[2], motorMinThrottles[2], maxTestThrottle);
    finalMotorSpeeds[3] = constrain(rawMotorSpeeds[3], motorMinThrottles[3], maxTestThrottle);
    
    String telemetry = "R:" + String(angleRoll, 1) + "° P:" + String(anglePitch, 1) + 
                      "° PID[" + String(rollOutput, 1) + "," + String(pitchOutput, 1) + "]" +
                      " RAW[" + String(rawMotorSpeeds[0]) + "," + String(rawMotorSpeeds[1]) + 
                      "," + String(rawMotorSpeeds[2]) + "," + String(rawMotorSpeeds[3]) + "]" +
                      " [FL:" + String(finalMotorSpeeds[0]) + 
                      ",FR:" + String(finalMotorSpeeds[1]) + 
                      ",BR:" + String(finalMotorSpeeds[2]) + 
                      ",BL:" + String(finalMotorSpeeds[3]) + "]";
    
    // Extra debug for Motor 3 specifically
    if (finalMotorSpeeds[3] != rawMotorSpeeds[3]) {
      sendBLE("DEBUG: Motor 3 constrained from " + String(rawMotorSpeeds[3]) + " to " + String(finalMotorSpeeds[3]));
    }
    
    sendBLE(telemetry);
    logToFile(telemetry);
    lastTelemetry = millis();
  }

  // Handle BLE connection management
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    Serial.println("Restarting BLE advertising");
    oldDeviceConnected = deviceConnected;
  }

  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }

  delay(10); // Small delay to prevent loop from running too fast
}