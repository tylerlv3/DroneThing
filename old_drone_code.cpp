#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <PID_v1.h>
#include <BluetoothSerial.h>

// Create a BluetoothSerial object
BluetoothSerial SerialBT;

// --- Configuration ---
// All your settings are now in one place for easy changes.

const int motorPins[4] = { 18, 5, 17, 22 }; // GPIO pins for motors
const int pwmChannels[4] = {0, 1, 2, 3};   // Use a separate PWM channel for each motor
const int pwmFrequency = 50;               // 50 Hz for standard ESCs
const int pwmResolution = 16;              // 16-bit PWM (0-65535)

// Define the throttle range based on your calibrated ESCs
// These values are calculated for a 50Hz signal and 16-bit resolution
const int minThrottle = 3277; // ~1000us pulse (idle/off) - for ESC arming
const int idleThrottle = 3440; // ~1050us pulse (motors spinning at minimum speed)
const int maxTestThrottle = 4915; // A safe medium throttle for testing (~1500us)

// How smoothly to ramp the speed. Smaller numbers are smoother but slower.
const int rampStep = 5;       // Throttle increment/decrement step
const int rampDelay = 20;     // Delay in ms between each step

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

// --- Setup Function ---
// This runs once to initialize and arm the motors.
void setup() {
  Serial.begin(115200);
  SerialBT.begin("DroneThing"); // Bluetooth device name
  delay(1000);

  SerialBT.println("=== BLUETOOTH TEST MODE ===");
  SerialBT.println("ESP32 Started Successfully!");
  Serial.println("=== BLUETOOTH TEST MODE ===");
  Serial.println("Bluetooth Serial Monitor Initialized as 'DroneThing'");

  SerialBT.println("Starting 60-second Bluetooth test...");
  Serial.println("Starting 60-second Bluetooth test...");

  // 60-second countdown test
  for (int countdown = 60; countdown > 0; countdown--) {
    SerialBT.print("Bluetooth Test - Countdown: ");
    SerialBT.print(countdown);
    SerialBT.println(" seconds remaining");
    
    Serial.print("USB Serial Test - Countdown: ");
    Serial.print(countdown);
    Serial.println(" seconds remaining");
    
    delay(1000); // Wait 1 second
  }

  SerialBT.println("=== BLUETOOTH TEST COMPLETE ===");
  SerialBT.println("Bluetooth is working! Now initializing drone systems...");
  Serial.println("=== BLUETOOTH TEST COMPLETE ===");
  Serial.println("Now proceeding with drone initialization...");

  SerialBT.println("=== DRONE DIAGNOSTIC MODE ===");
  SerialBT.println("ESP32 Started Successfully!");
  Serial.println("=== DRONE DIAGNOSTIC MODE ===");
  Serial.println("Bluetooth Serial Monitor Initialized as 'DroneThing'");

  SerialBT.println("--- Drone Flight Stabilization ---");
  SerialBT.println("Initializing and arming all motors...");
  Serial.println("--- Drone Flight Stabilization ---");
  Serial.println("Bluetooth Serial Monitor Initialized as 'DroneThing'");

  // Configure and arm each motor's ESC
  for (int i = 0; i < 4; i++) {
    ledcSetup(pwmChannels[i], pwmFrequency, pwmResolution);
    ledcAttachPin(motorPins[i], pwmChannels[i]);
    // Send the minimum throttle signal to arm the ESCs
    ledcWrite(pwmChannels[i], minThrottle);
  }

  SerialBT.println("\nArming sequence complete. Waiting 3 seconds...");
  Serial.println("\nArming sequence complete. Waiting 3 seconds...");
  delay(3000); // Give ESCs time to beep and confirm they are armed

  SerialBT.println("Motors armed, starting I2C initialization...");
  Serial.println("Motors armed, starting I2C initialization...");

  Wire.begin(SDA_PIN, SCL_PIN);
  SerialBT.println("I2C bus initialized on pins SDA=33, SCL=32");

  // Initialize MPU-6050 with detailed error reporting
  SerialBT.print("Attempting MPU6050 initialization... ");
  if (!mpu.begin()) {
    SerialBT.println("FAILED!");
    SerialBT.println("MPU6050 not found - continuing without stabilization");
    Serial.println("Failed to find MPU6050 chip - continuing without stabilization");
    
    // Continue without MPU - just spin motors at idle
    while (true) {
      for (int i = 0; i < 4; i++) {
        ledcWrite(pwmChannels[i], idleThrottle);
      }
      SerialBT.println("Motors running at idle - MPU6050 not connected");
      delay(1000);
    }
  }
  
  SerialBT.println("SUCCESS!");
  SerialBT.println("MPU6050 Found and initialized!");
  Serial.println("MPU6050 Found!");
  
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  delay(100);

  // Initialize PID Controllers
  rollSetpoint = 0;
  pitchSetpoint = 0;
  pidRoll.SetMode(AUTOMATIC);
  pidPitch.SetMode(AUTOMATIC);
  pidRoll.SetOutputLimits(-250, 250);
  pidPitch.SetOutputLimits(-250, 250);

  lastTime = micros();

  SerialBT.println("Stabilization system initialized. Starting flight control loop.");
}

// --- Loop Function ---
// This runs repeatedly, creating the acceleration/deceleration effect.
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

  // PID Calculation
  rollInput = angleRoll;
  pitchInput = anglePitch;

  pidRoll.Compute();
  pidPitch.Compute();

  // Calculate Individual Motor Speeds
  // Motor layout: 0=Front-Left(18), 1=Front-Right(5), 2=Back-Right(17), 3=Back-Left(22)
  // X-configuration mixing for stabilization
  int motorSpeed[4];
  motorSpeed[0] = idleThrottle - rollOutput + pitchOutput; // Front-Left: reduce for right roll, increase for forward pitch
  motorSpeed[1] = idleThrottle + rollOutput + pitchOutput; // Front-Right: increase for right roll, increase for forward pitch
  motorSpeed[2] = idleThrottle + rollOutput - pitchOutput; // Back-Right: increase for right roll, reduce for forward pitch
  motorSpeed[3] = idleThrottle - rollOutput - pitchOutput; // Back-Left: reduce for right roll, reduce for forward pitch

  for (int i = 0; i < 4; i++) {
    int finalSpeed = constrain(motorSpeed[i], idleThrottle, maxTestThrottle);
    ledcWrite(pwmChannels[i], finalSpeed);
  }

  // Optional: Send telemetry data over Bluetooth every 100ms
  static unsigned long lastTelemetry = 0;
  if (millis() - lastTelemetry > 100) {
    SerialBT.print("Roll: ");
    SerialBT.print(angleRoll, 2);
    SerialBT.print("°, Pitch: ");
    SerialBT.print(anglePitch, 2);
    SerialBT.print("°, Motor Speeds: [");
    for (int i = 0; i < 4; i++) {
      int finalSpeed = constrain(motorSpeed[i], idleThrottle, maxTestThrottle);
      SerialBT.print(finalSpeed);
      if (i < 3) SerialBT.print(", ");
    }
    SerialBT.println("]");
    lastTelemetry = millis();
  }

  // Check for Bluetooth commands
  if (SerialBT.available()) {
    String command = SerialBT.readString();
    command.trim();
    SerialBT.println("Received command: " + command);
    // You can add command handling here later
  }

  // Small delay to prevent loop from running too fast
  delay(10);
}