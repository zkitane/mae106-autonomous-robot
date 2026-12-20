#include <Servo.h>
#include <Wire.h>
#include <LIS3MDL.h>
#include <LSM6.h>

// ============================================================
// PIN DEFINITIONS — MATCHED TO YOUR DIAGRAM
// ============================================================
const int PIN_PISTON       = 2;  // MOSFET gate → solenoid valve (Pin 2)
const int PIN_LIMIT_SWITCH = 4;  // Reed switch input (Pin 4 — No Interrupts)
const int PIN_SERVO        = 3;  // Steering servo output (Pin 3)

// ============================================================
// WHEEL GEOMETRY & PHYSICAL CONVERSION
// ============================================================
const float WHEEL_DIAMETER_MM  = 69.0; 
// Circumference = pi * diameter / 1000 to convert mm -> meters
const float DISTANCE_PER_TICK  = (PI * WHEEL_DIAMETER_MM) / 1000.0; // ~0.21677 meters

// ============================================================
// TUNING PARAMETERS — adjust these for your course
// ============================================================
const float METERS_BEFORE_TURN = 2.5;   // <--- Enter your desired straight-line travel distance in METERS
const float TURN_DEGREES       = 90.0;  // How many degrees to turn (+ = CW, - = CCW)
const float HEADING_DEADBAND   = 3.0;   // ±° tolerance to exit TURNING state

const float Kp                 = 2.8;   // Proportional gain
const float Ki                 = 0.05;  // Integral gain
const float KI_WINDUP_LIMIT    = 30.0;  // Anti-windup clamp on integral accumulator

// ============================================================
// SERVO GEOMETRY — calibrate SERVO_CENTER first on flat ground
// ============================================================
const int SERVO_CENTER    = 90;  // PWM value for straight-ahead (tune this!)
const int SERVO_LEFT_MAX  = 55;  // Hard left limit
const int SERVO_RIGHT_MAX = 125; // Hard right limit

// ============================================================
// PISTON / HOPPER TIMING
// ============================================================
const unsigned long PISTON_ON_MS  = 180; // ms solenoid stays energized
const unsigned long PISTON_OFF_MS = 480; // ms solenoid rests between fires

// ============================================================
// POLOLU SENSOR OBJECTS & INTEGRATED LAB CALIBRATION VALUES
// ============================================================
LIS3MDL mag;
LSM6 imu;

// Applied your hard-won calibration values directly here
LIS3MDL::vector<int16_t> m_min = {+4148, -4633, +5411};
LIS3MDL::vector<int16_t> m_max = {+5525, -3186, +6392};

// ============================================================
// ROBOT STATE MACHINE
// ============================================================
enum RobotState { STRAIGHT, TURNING, HOLD };
RobotState robotState = STRAIGHT;

// ============================================================
// GLOBAL VARIABLES
// ============================================================
Servo steeringServo;

int tickCount = 0;                 // Distance tracker (Now updated via loop polling)
byte lastSwitchState = HIGH;       // Keeps track of previous reed switch state

bool pistonFiring         = false;
unsigned long lastPistonTime = 0;

float baselineHeading = 0.0;       // Compass heading locked at startup
float targetHeading   = 0.0;       // Absolute heading to reach after turn
float integralError   = 0.0;       // PI controller integral accumulator
unsigned long lastLoopTime = 0;    // For dt calculation in PI controller

// Serial telemetry throttle (print every 200ms, not every loop tick)
unsigned long lastSerialPrint = 0;
const unsigned long SERIAL_INTERVAL_MS = 200;

// Forward declarations
float getCalibratedHeading();
float computeHeadingInternal(LIS3MDL::vector<int> from);
void managePiston();
void printTelemetry(float heading, float distance);
float wrapAngle(float a);
float wrapAngle360(float a);

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(9600);

  // --- Actuator setup ---
  pinMode(PIN_PISTON, OUTPUT);
  digitalWrite(PIN_PISTON, LOW);

  steeringServo.attach(PIN_SERVO);
  steeringServo.write(SERVO_CENTER); // Start pointing straight

  // --- Sensor setup ---
  pinMode(PIN_LIMIT_SWITCH, INPUT_PULLUP); 

  // Initialize I2C communication
  Wire.begin();
  
  Serial.println("=== MAE 106 Robot Initializing ===");
  
  // Initialize and check Pololu library devices
  if (!mag.init()) {
    Serial.println("Error: Failed to detect LIS3MDL magnetometer!");
    while (1);
  }
  mag.enableDefault();

  if (!imu.init()) {
    Serial.println("Error: Failed to detect LSM6 IMU!");
    while (1);
  }
  imu.enableDefault();

  // Give sensors a moment to stabilize, then sample baseline heading
  delay(200);
  mag.read();
  imu.read();
  
  // Lock in starting heading as our straight-line reference using calibration calculations
  baselineHeading = getCalibratedHeading();
  targetHeading   = wrapAngle360(baselineHeading + TURN_DEGREES);

  Serial.print("Baseline heading: "); Serial.print(baselineHeading); Serial.println(" deg");
  Serial.print("Target heading:   "); Serial.print(targetHeading);   Serial.println(" deg");
  Serial.println("State: STRAIGHT (Closed-Loop Tracking)");
  Serial.println("---------------------------------");

  lastLoopTime = millis();
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  unsigned long now = millis();
  float dt = (now - lastLoopTime) / 1000.0; // seconds since last loop
  lastLoopTime = now;

  // Protect against division-by-zero or giant time gaps if code hangs briefly
  if (dt <= 0.0) dt = 0.001;

  // --- 1. PROPULSION: always firing, non-blocking ---
  managePiston();

  // --- 2. MANUAL POLL FOR REED SWITCH (FALLING EDGE TRIGGER) ---
  byte currentSwitchState = digitalRead(PIN_LIMIT_SWITCH);
  
  if (lastSwitchState == HIGH && currentSwitchState == LOW) {
    tickCount++; 
  }
  lastSwitchState = currentSwitchState;

  // --- 3. READ COMPASS SENSORS & UPDATE HEADING ---
  mag.read();
  imu.read();
  float currentHeading   = getCalibratedHeading();
  int   currentTicks     = tickCount; 
  float distanceTraveled = currentTicks * DISTANCE_PER_TICK; // Convert raw ticks directly to meters

  // --- 4. SERIAL TELEMETRY (throttled) ---
  if (now - lastSerialPrint >= SERIAL_INTERVAL_MS) {
    lastSerialPrint = now;
    printTelemetry(currentHeading, distanceTraveled);
  }

  // ============================================================
  // 5. STATE MACHINE (WITH WORKING SERVO DRIVES)
  // ============================================================
  switch (robotState) {

    case STRAIGHT:
    {
      // Active PI line-tracking to keep the wheels moving straight towards target distance
      float error = wrapAngle(baselineHeading - currentHeading); 

      integralError = constrain(integralError + error * dt, -KI_WINDUP_LIMIT, KI_WINDUP_LIMIT);
      int servoCmd  = SERVO_CENTER + (int)(Kp * error + Ki * integralError);
      servoCmd      = constrain(servoCmd, SERVO_LEFT_MAX, SERVO_RIGHT_MAX);
      steeringServo.write(servoCmd);

      if (distanceTraveled >= METERS_BEFORE_TURN) {
        integralError = 0.0; // Reset integration accumulation for the actual turn
        Serial.println(">> TURNING state entered");
        robotState = TURNING;
      }
      break;
    }

    case TURNING:
    {
      float error = wrapAngle(targetHeading - currentHeading); // shortest-path error

      integralError = constrain(integralError + error * dt, -KI_WINDUP_LIMIT, KI_WINDUP_LIMIT);
      int servoCmd  = SERVO_CENTER + (int)(Kp * error + Ki * integralError);
      servoCmd      = constrain(servoCmd, SERVO_LEFT_MAX, SERVO_RIGHT_MAX);
      steeringServo.write(servoCmd);

      if (abs(error) <= HEADING_DEADBAND) {
        integralError = 0.0;
        Serial.println(">> HOLD state entered — turn complete");
        robotState = HOLD;
      }
      break;
    }

    case HOLD:
    {
      float error = wrapAngle(targetHeading - currentHeading);

      integralError = constrain(integralError + error * dt, -KI_WINDUP_LIMIT, KI_WINDUP_LIMIT);
      int servoCmd  = SERVO_CENTER + (int)(Kp * error + Ki * integralError);
      servoCmd      = constrain(servoCmd, SERVO_LEFT_MAX, SERVO_RIGHT_MAX);
      steeringServo.write(servoCmd);
      break;
    }
  }
}

// ============================================================
// PISTON: Non-blocking solenoid fire/rest cycle
// ============================================================
void managePiston() {
  unsigned long now = millis();

  if (pistonFiring) {
    if (now - lastPistonTime >= PISTON_ON_MS) {
      digitalWrite(PIN_PISTON, LOW);
      pistonFiring    = false;
      lastPistonTime  = now;
    }
  } else {
    if (now - lastPistonTime >= PISTON_OFF_MS) {
      digitalWrite(PIN_PISTON, HIGH);
      pistonFiring    = true;
      lastPistonTime  = now;
    }
  }
}

// ============================================================
// INTEGRATED POLOLU TILT-COMPENSATION COMPUTE ALGORITHMS
// ============================================================
float getCalibratedHeading() {
  return computeHeadingInternal((LIS3MDL::vector<int>){1, 0, 0});
}

float computeHeadingInternal(LIS3MDL::vector<int> from) {
  // Convert and copy vectors using explicit types 
  LIS3MDL::vector<int32_t> temp_m = {mag.m.x, mag.m.y, mag.m.z};
  LIS3MDL::vector<int16_t> a = {imu.a.x, imu.a.y, imu.a.z};

  // Subtract calibrated hard-iron dynamic offset maps
  temp_m.x -= ((int32_t)m_min.x + m_max.x) / 2;
  temp_m.y -= ((int32_t)m_min.y + m_max.y) / 2;
  temp_m.z -= ((int32_t)m_min.z + m_max.z) / 2;

  // Establish standard plane vector translations 
  LIS3MDL::vector<float> E;
  LIS3MDL::vector<float> N;
  LIS3MDL::vector_cross(&temp_m, &a, &E);
  LIS3MDL::vector_normalize(&E);
  LIS3MDL::vector_cross(&a, &E, &N);
  LIS3MDL::vector_normalize(&N);

  float heading = atan2(LIS3MDL::vector_dot(&E, &from), LIS3MDL::vector_dot(&N, &from)) * 180.0 / PI;
  if (heading < 0) heading += 360.0;
  return heading;
}

// ============================================================
// OUTPUT LOGGING & FORMAT WRAPPERS
// ============================================================
void printTelemetry(float heading, float distance) {
  const char* stateLabel;
  switch (robotState) {
    case STRAIGHT: stateLabel = "STRAIGHT"; break;
    case TURNING:  stateLabel = "TURNING";  break;
    case HOLD:     stateLabel = "HOLD";     break;
    default:       stateLabel = "UNKNOWN";
  }

  Serial.print("State: ");     Serial.print(stateLabel);
  Serial.print(" | Hdg: ");   Serial.print(heading, 1);  Serial.print(" deg");
  Serial.print(" | Target: ");Serial.print(targetHeading, 1); Serial.print(" deg");
  Serial.print(" | Dist: ");   Serial.print(distance, 2); Serial.print(" / ");
  Serial.print(METERS_BEFORE_TURN, 2); Serial.println(" m");
}

float wrapAngle(float a) {
  while (a >  180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

float wrapAngle360(float a) {
  while (a >= 360.0) a -= 360.0;
  while (a <    0.0) a += 360.0;
  return a;
}