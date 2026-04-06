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
const int motorPins[4] = { 25, 26, 27, 14 }; // Changed to consecutive pins: 0=FL(25), 1=FR(26), 2=BR(27), 3=BL(14)
const int pwmChannels[4] = {0, 1, 2, 3};   // Use a separate PWM channel for each motor
const int pwmFrequency = 50;               // 50 Hz for standard ESCs
const int pwmResolution = 16;              // 16-bit PWM (0-65535)

// Define the throttle range based on your calibrated ESCs
const int minThrottle = 3277; // ~1000us pulse (idle/off) - for ESC arming
const int idleThrottle = 3950; // Updated: motors need at least 3900 to spin
const int maxTestThrottle = 6000; // Increased from 4915 to ~1800us - much more headroom for corrections

// Motor-specific minimum throttles - updated based on actual testing
const int motorMinThrottles[4] = {3900, 3900, 3900, 3900}; // All motors need at least 3900 to spin

// Power monitoring for capacitor diagnostics
const int BATTERY_VOLTAGE_PIN = 34; // ADC pin to monitor battery voltage
const int CAPACITOR_VOLTAGE_PIN = 35; // ADC pin to monitor voltage after capacitors (if available)
float batteryVoltage = 0.0;
float capacitorVoltage = 0.0;

// --- Sensor and Controller Configuration ---
Adafruit_MPU6050 mpu;

// Custom I2C pins for MPU-6050
const int SDA_PIN = 33;
const int SCL_PIN = 32;

// PID tuning parameters - Much higher P gain for 12-inch drone with large tilts
const double Kp = 5.0, Ki = 0.00, Kd = 0.00; // Increased from 2.0 - need aggressive response for large angles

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

// Manual control variables
bool manualThrottleMode = false;
int manualThrottleValue = 0;
unsigned long manualThrottleTimeout = 0;
const unsigned long MANUAL_THROTTLE_DURATION = 10000; // 10 seconds manual control

// Base throttle for stabilization - LOWERED to provide more correction headroom
int baseThrottle = 4200; // Increased from 3950 to give more headroom above minimum while staying below max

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

// Power monitoring functions for capacitor diagnostics
float readBatteryVoltage() {
  int rawValue = analogRead(BATTERY_VOLTAGE_PIN);
  // Convert to voltage (assuming 3.3V reference and voltage divider)
  // Adjust the multiplier based on your voltage divider ratio
  return (rawValue / 4095.0) * 3.3 * 4.0; // Assuming 4:1 voltage divider for 12V battery
}

float readCapacitorVoltage() {
  int rawValue = analogRead(CAPACITOR_VOLTAGE_PIN);
  return (rawValue / 4095.0) * 3.3 * 4.0; // Same calculation
}

void monitorPowerSupply() {
  batteryVoltage = readBatteryVoltage();
  capacitorVoltage = readCapacitorVoltage();
  
  sendBLE("POWER: Battery=" + String(batteryVoltage, 2) + "V, Capacitor=" + String(capacitorVoltage, 2) + "V");
  
  // Check for voltage drops that could indicate capacitor issues
  if (abs(batteryVoltage - capacitorVoltage) > 0.5) {
    sendBLE("WARNING: Voltage difference detected - possible capacitor charging issue");
  }
  
  if (batteryVoltage < 10.5) {
    sendBLE("WARNING: Low battery voltage - " + String(batteryVoltage, 2) + "V");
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
            manualThrottleMode = true;
            manualThrottleValue = newThrottle;
            manualThrottleTimeout = millis() + MANUAL_THROTTLE_DURATION;
            for (int i = 0; i < 4; i++) {
              ledcWrite(pwmChannels[i], newThrottle);
            }
            sendBLE("Manual throttle set to: " + String(newThrottle));
            logToFile("Manual throttle: " + String(newThrottle));
          } else {
            sendBLE("Invalid throttle. Range: " + String(minThrottle) + "-" + String(maxTestThrottle));
          }
        } else if (command.startsWith("SETBASE ")) {
          // Set base throttle for stabilization: "SETBASE 4200"
          int newBaseThrottle = command.substring(8).toInt();
          if (newBaseThrottle >= motorMinThrottles[0] && newBaseThrottle <= maxTestThrottle) {
            baseThrottle = newBaseThrottle;
            sendBLE("Base stabilization throttle set to: " + String(baseThrottle));
            sendBLE("Stabilization will now hover around " + String(baseThrottle));
            logToFile("Base throttle changed to: " + String(baseThrottle));
          } else {
            sendBLE("Invalid base throttle. Range: " + String(motorMinThrottles[0]) + "-" + String(maxTestThrottle));
          }
        } else if (command.startsWith("SETPID ")) {
          // Set PID gains: "SETPID 2.5 0 0"
          int space1 = command.indexOf(' ', 7);
          int space2 = command.indexOf(' ', space1 + 1);
          
          if (space1 > 0 && space2 > 0) {
            double newKp = command.substring(7, space1).toFloat();
            double newKi = command.substring(space1 + 1, space2).toFloat();
            double newKd = command.substring(space2 + 1).toFloat();
            
            // Much more reasonable limits for larger drones
            if (newKp >= 0.0 && newKp <= 10.0 && newKi >= 0.0 && newKi <= 2.0 && newKd >= 0.0 && newKd <= 1.0) {
              pidRoll.SetTunings(newKp, newKi, newKd);
              pidPitch.SetTunings(newKp, newKi, newKd);
              sendBLE("PID gains updated: Kp=" + String(newKp, 3) + ", Ki=" + String(newKi, 3) + ", Kd=" + String(newKd, 3));
              logToFile("PID tuning: " + String(newKp, 3) + "," + String(newKi, 3) + "," + String(newKd, 3));
            } else {
              sendBLE("Invalid PID values. Kp(0.0-10.0), Ki(0.0-2.0), Kd(0.0-1.0)");
            }
          } else {
            sendBLE("Format: SETPID <Kp> <Ki> <Kd>");
            sendBLE("Example: SETPID 2.5 0 0");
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
          manualThrottleMode = false;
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
          manualThrottleMode = false;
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
        } else if (command == "POWER") {
          // Power diagnostic for capacitor issues
          sendBLE("=== POWER DIAGNOSTIC ===");
          monitorPowerSupply();
          sendBLE("Capacitor Analysis:");
          sendBLE("- Two 470µF capacitors detected in setup");
          sendBLE("- Check for voltage drops during motor startup");
          sendBLE("- Large capacitors can cause ESC arming issues");
          sendBLE("- Consider removing one capacitor as test");
        } else if (command == "SLOWSTART") {
          // Very slow motor startup to avoid capacitor inrush issues
          sendBLE("=== SLOW STARTUP TEST ===");
          sendBLE("Testing very gradual motor startup to avoid capacitor issues...");
          
          for (int i = 0; i < 4; i++) {
            sendBLE("Slow start Motor " + String(i) + "...");
            // Very gradual increase from min to test throttle
            for (int throttle = minThrottle; throttle <= 3800; throttle += 10) {
              ledcWrite(pwmChannels[i], throttle);
              delay(50); // 50ms per step = very slow ramp
            }
            delay(2000); // Hold at test throttle
            
            // Gradual decrease back to min
            for (int throttle = 3800; throttle >= minThrottle; throttle -= 10) {
              ledcWrite(pwmChannels[i], throttle);
              delay(20); // Faster decrease
            }
            delay(1000);
          }
          sendBLE("Slow startup test complete");
        } else {
          sendBLE("Unknown command: " + command);
          sendBLE("Available: STOP, START, ARM, DISARM, STATUS, GETLOG, CLEARLOG, THROTTLE <value>, SETBASE <value>, SETPID <Kp> <Ki> <Kd>, HOVER, MOTOR <0-3> <throttle>, POWER, SLOWSTART");
        }
      }
    }
};

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("=== ENHANCED Motor Initialization ===");
  sendBLE("=== ENHANCED Motor Initialization Starting ===");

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

  // ENHANCED ESC ARMING SEQUENCE
  sendBLE("Starting enhanced ESC arming sequence...");
  
  // Step 1: Configure all PWM channels first
  for (int i = 0; i < 4; i++) {
    ledcSetup(pwmChannels[i], pwmFrequency, pwmResolution);
    sendBLE("PWM Channel " + String(i) + " configured at " + String(pwmFrequency) + "Hz");
    delay(100);
  }
  
  // Step 2: Attach pins and send maximum throttle for ESC calibration detection
  sendBLE("Sending MAX throttle to all ESCs for 2 seconds (calibration detection)...");
  for (int i = 0; i < 4; i++) {
    ledcAttachPin(motorPins[i], pwmChannels[i]);
    ledcWrite(pwmChannels[i], 6553); // Maximum throttle (~2000us)
    sendBLE("Motor " + String(i) + " (Pin " + String(motorPins[i]) + ") set to MAX");
    delay(200);
  }
  delay(2000);
  
  // Step 3: Send minimum throttle for ESC arming
  sendBLE("Sending MIN throttle to all ESCs for arming...");
  for (int i = 0; i < 4; i++) {
    ledcWrite(pwmChannels[i], minThrottle);
    sendBLE("Motor " + String(i) + " armed with MIN throttle");
    delay(200);
  }
  
  sendBLE("Waiting 3 seconds for ESC arming confirmation...");
  delay(3000);
  
  // Step 4: Progressive motor testing with multiple throttle levels
  sendBLE("=== PROGRESSIVE MOTOR TESTING ===");
  
  for (int i = 0; i < 4; i++) {
    sendBLE("=== Testing Motor " + String(i) + " (Pin " + String(motorPins[i]) + ") ===");
    
    // Test at multiple throttle levels
    int testThrottles[] = {3500, 3700, 3900, 4100, 4300};
    int numTests = sizeof(testThrottles) / sizeof(testThrottles[0]);
    
    for (int t = 0; t < numTests; t++) {
      sendBLE("  Testing at throttle " + String(testThrottles[t]) + "...");
      ledcWrite(pwmChannels[i], testThrottles[t]);
      delay(2000); // 2 seconds per test level
      ledcWrite(pwmChannels[i], minThrottle);
      delay(500); // Short pause between levels
    }
    
    sendBLE("Motor " + String(i) + " testing complete");
    delay(1000);
  }
  
  // Step 5: All motors simultaneous test
  sendBLE("=== ALL MOTORS SIMULTANEOUS TEST ===");
  sendBLE("Testing all 4 motors together at 3800...");
  for (int i = 0; i < 4; i++) {
    ledcWrite(pwmChannels[i], 3800);
  }
  delay(5000); // 5 seconds all together
  
  // Return to minimum
  for (int i = 0; i < 4; i++) {
    ledcWrite(pwmChannels[i], minThrottle);
  }
  
  sendBLE("=== MOTOR TESTING COMPLETE ===");
  sendBLE("All motors should have spun. If not, check ESC connections and power.");
  delay(2000);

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
  pidRoll.SetOutputLimits(-6000, 6000); // Significantly increased from -200, 200 for larger drone corrections
  pidPitch.SetOutputLimits(-6000, 6000); // Much more authority to generate torque on larger frame

  lastTime = micros();
  
  sendBLE("=== STABILIZATION SYSTEM READY ===");
  sendBLE("Commands: STATUS, GETLOG, CLEARLOG, STOP, START, ARM, DISARM, THROTTLE <value>, SETBASE <value>, HOVER, MOTOR <0-3> <throttle>, POWER, SLOWSTART, SETPID <Kp> <Ki> <Kd>");
  logToFile("System initialized and ready");
}

void loop() {
  // Read Sensor Data
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Calculate Current Angle (Roll & Pitch) - SWAPPED for rotated sensor mounting
  // MPU board is rotated 90 degrees from expected orientation
  unsigned long currentTime = micros();
  float dt = (currentTime - lastTime) / 1000000.0;
  lastTime = currentTime;

  // SWAPPED AXES: What was roll is now pitch, what was pitch is now roll
  float accRoll = atan2(a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180 / PI; // Was pitch calculation
  float accPitch = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI; // Was roll calculation

  // Apply complementary filter with swapped gyro axes too
  angleRoll = 0.98 * (angleRoll + g.gyro.y * dt) + 0.02 * accRoll; // Swapped gyro.y for roll
  anglePitch = 0.98 * (anglePitch + g.gyro.x * dt) + 0.02 * accPitch; // Swapped gyro.x for pitch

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
      manualThrottleMode = false;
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

  // Handle manual throttle mode
  if (manualThrottleMode) {
    if (millis() > manualThrottleTimeout) {
      manualThrottleMode = false; // Disable manual mode after timeout
      sendBLE("Manual throttle mode expired - resuming stabilization");
      logToFile("Manual throttle mode expired");
    } else {
      // Keep motors at manual throttle value
      for (int i = 0; i < 4; i++) {
        ledcWrite(pwmChannels[i], manualThrottleValue);
      }
      delay(10);
      return;
    }
  }

  // PID Calculation with deadband for stability
  rollInput = angleRoll;
  pitchInput = anglePitch;

  // Add deadband to prevent corrections for tiny tilts
  const float deadband = 0.5; // Ignore tilts smaller than 1.5 degrees
  if (abs(rollInput) < deadband) rollInput = 0;
  if (abs(pitchInput) < deadband) pitchInput = 0;

  pidRoll.Compute();
  pidPitch.Compute();

  // Calculate Individual Motor Speeds for X-Configuration
  // Motor layout: 0=Front-Left(25), 1=Front-Right(26), 2=Back-Right(27), 3=Back-Left(14)
  // 
  // For corner tilts (e.g., bottom-right down), we need BOTH roll and pitch corrections:
  // - Roll correction: right motors up, left motors down
  // - Pitch correction: front motors up, back motors down
  // - Combined: front-right gets BOTH corrections (strongest response)
  //
  // X-configuration mixing - VERIFIED FOR CORNER STABILIZATION
  int motorSpeed[4];
  
  // DEBUG: Add diagnostic output for corner tilt analysis
  static unsigned long lastCornerDebug = 0;
  if (millis() - lastCornerDebug > 1000 && (abs(angleRoll) > 5 && abs(anglePitch) > 5)) {
    sendBLE("CORNER TILT DETECTED: R=" + String(angleRoll, 1) + "° P=" + String(anglePitch, 1) + 
           "° RollOut=" + String(rollOutput, 1) + " PitchOut=" + String(pitchOutput, 1));
    lastCornerDebug = millis();
  }
  
  motorSpeed[0] = baseThrottle - rollOutput + pitchOutput; // Front-Left: -Roll +Pitch
  motorSpeed[1] = baseThrottle + rollOutput + pitchOutput; // Front-Right: +Roll +Pitch (strongest for BR-down tilt)
  motorSpeed[2] = baseThrottle + rollOutput - pitchOutput; // Back-Right: +Roll -Pitch  
  motorSpeed[3] = baseThrottle - rollOutput - pitchOutput; // Back-Left: -Roll -Pitch (weakest for BR-down tilt)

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
    
    sendBLE(telemetry);
    logToFile(telemetry);
    lastTelemetry = millis();
    
    // Monitor power supply only occasionally to avoid interference
    static unsigned long lastPowerCheck = 0;
    if (millis() - lastPowerCheck > 5000) { // Every 5 seconds instead of every loop
      monitorPowerSupply();
      lastPowerCheck = millis();
    }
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