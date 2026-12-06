#include <Servo.h>

//#define ENABLE_TELEMETRY      // Prints encoder, us & PWM data
//#define INDEFINITE_STOP_MODE  // Complete Stop or Allow turns when commented out

// Turn angle
const float TURN_ANGLE_DEG = 180.0;

// Assign Pins
// Left Motor
const int LEFT_ENC_A = 2;       // Hardware Interrupt
const int LEFT_ENC_B = 4;
const int LEFT_VICTOR_PIN = 9;

// Right Motor
const int RIGHT_ENC_A = 3;      // Hardware Interrupt
const int RIGHT_ENC_B = 5;
const int RIGHT_VICTOR_PIN = 10;

// Ultrasonic Sensors (Left/Sensor 1 & Right/Sensor 2)
const int US1_TRIG = 6;
const int US1_ECHO = 7;
const int US2_TRIG = 8;
const int US2_ECHO = 11;

// Motor Speed & Ramp (1500 = Neutral, 2000 = Full Forward)
// L Motor Speeds
const int LEFT_START_US = 1590;
//const int LEFT_FULL_US = 1880;
const int LEFT_FULL_US = 1888;

// R Motor Speeds
const int RIGHT_START_US = 1590;
//const int RIGHT_FULL_US = 1900;
const int RIGHT_FULL_US = 1920;

// Ramp Duration
const unsigned long RAMP_DURATION_MS = 1500; //1.5 ms

// Turn Speed offset
const int LEFT_TURN_OFFSET = 170;
const int RIGHT_TURN_OFFSET = 130;

// ROBOT PHYSICAL CONSTANTS (Measure & adjust TRACK_WIDTH_MM!)
const float PULSES_PER_REV = 498.15;      // 7 PPR * 71.165 PG71 ratio
const float WHEEL_DIAMETER_MM = 152.4;    // 6-inch wheels
const float MM_PER_PULSE = (PI * WHEEL_DIAMETER_MM) / PULSES_PER_REV; // ~0.9611 mm
// Distance between the center of the wheels either side of bot
const float TRACK_WIDTH_MM = 730.0;       // 570mm between both drive sides + 40% (798mm for 90 deg)
// track width as 730mm for 180 degree turn, both deg turns are with L motor forward only,
// due to R motor issues when attempting reverse.
const float STOP_THRESHOLD_CM = 60.0;     // Trigger distance in cm

// GLOBAL VARIABLES
volatile long leftPulses = 0;
volatile long rightPulses = 0;

unsigned long driveStartTime = 0;
bool isDrivingForward = false;

#ifdef ENABLE_TELEMETRY
  long lastLeftPulses = 0;
  long lastRightPulses = 0;
  unsigned long lastPrintTime = 0;
  int lastSentLeftUs = 1500;
  int lastSentRightUs = 1500;
#endif

Servo leftVictor;
Servo rightVictor;

// Interrupt Service Routines
void readLeftEncoder() {
  if (digitalRead(LEFT_ENC_B) == HIGH) leftPulses++;
  else leftPulses--;
}

void readRightEncoder() {
  if (digitalRead(RIGHT_ENC_B) == HIGH) rightPulses--;
  else rightPulses++;
}

// Helper: Read distance in cm from an ultrasonic sensor
float readUltrasonicCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // 25,000 us timeout (~4.3m max range) prevents loop freezing
  long duration = pulseIn(echoPin, HIGH, 25000);
  if (duration == 0) return 999.0; // No echo / out of range
  return (duration * 0.0343) / 2.0;
}

// Drive command
void setMotors(int leftUs, int rightUs) {
  #ifdef ENABLE_TELEMETRY
    lastSentLeftUs = leftUs;
    lastSentRightUs = rightUs;
  #endif
  
  leftVictor.writeMicroseconds(leftUs);
  rightVictor.writeMicroseconds(rightUs);
}

// Smoothly ramps the motors
void driveForwardWithRamp() {
  if (!isDrivingForward) {
    driveStartTime = millis();
    isDrivingForward = true;
  }

  unsigned long elapsed = millis() - driveStartTime;
  float progress = (float)elapsed / (float)RAMP_DURATION_MS;
  if (progress > 1.0) progress = 1.0;

  int currentLeftUs = LEFT_START_US + (int)(progress * (LEFT_FULL_US - LEFT_START_US));
  int currentRightUs = RIGHT_START_US + (int)(progress * (RIGHT_FULL_US - RIGHT_START_US));

  setMotors(currentLeftUs, currentRightUs);
}

void stopMotors() {
  setMotors(1500, 1500);
  isDrivingForward = false; //ensures smooth ramp again
}

// Helper: Execute a point-turn right using encoder feedback
void turnRightDegrees(float degrees) {
  // Arc length each wheel must travel for an in-place pivot turn:
  // Arc = (PI * TrackWidth) * (degrees / 360)
  float targetArcMM = (PI * TRACK_WIDTH_MM) * (degrees / 360.0);
  long targetPulses = (long)(targetArcMM / MM_PER_PULSE);
  //unsigned long t0 = millis();

  noInterrupts();
  long startLeft = leftPulses;
  long startRight = rightPulses;
  interrupts();

  while (true) {
    noInterrupts();
    long dLeft = abs(leftPulses - startLeft);
    long dRight = abs(rightPulses - startRight);
    interrupts();

    // Average progress of both sides
    if ((dLeft + dRight) / 2 >= targetPulses) {
      break;
    }

    // Pivot Right: Left wheels forward, Right wheels backward
    //setMotors(1500 + LEFT_TURN_OFFSET, 1500 - RIGHT_TURN_OFFSET);
    setMotors(1500 + LEFT_TURN_OFFSET, 1500);
    delay(50);

    //#ifdef ENABLE_TELEMETRY
    //  Serial.println("Turn L: " + String((dLeft * MM_PER_PULSE) / ((millis() - t0) / 1000.0), 1) + " mm/s | R: " + String((dRight * MM_PER_PULSE) / ((millis() - t0) / 1000.0), 1) + " mm/s");
    //#endif
  }

  stopMotors(); // Stop after turn
  delay(300);
}

#ifdef ENABLE_TELEMETRY
void printTelemetry(float dist1, float dist2) {
  unsigned long now = millis();
  if (now - lastPrintTime >= 200) {
    float dt = (now - lastPrintTime) / 1000;
    if (dt <= 0.0) return; // Prevent division by zero

    noInterrupts();
    long curLeft = leftPulses;
    long curRight = rightPulses;
    interrupts();

    float leftDistM = (curLeft * MM_PER_PULSE) / 1000;
    float rightDistM = (curRight * MM_PER_PULSE) / 1000;
    float leftSpdMS = (((curLeft - lastLeftPulses) * MM_PER_PULSE) / 1000) / dt;
    float rightSpdMS = (((curRight - lastRightPulses) * MM_PER_PULSE) / 1000) / dt;

    Serial.println("Left Encoder:");
    Serial.print(" Counts: "); Serial.println(curLeft);
    Serial.print(" Distance: "); Serial.print(leftDistM, 2); Serial.println(" m");
    Serial.print(" Speed: "); Serial.print(leftSpdMS, 2); Serial.println(" m/s");

    Serial.println("Right Encoder:");
    Serial.print(" Counts: "); Serial.println(curRight);
    Serial.print(" Distance: "); Serial.print(rightDistM, 2); Serial.println(" m");
    Serial.print(" Speed: "); Serial.print(rightSpdMS, 2); Serial.println(" m/s");

    Serial.println("Ultrasonics:");
    Serial.print(" US1: "); Serial.print(dist1, 1); Serial.println(" cm");
    Serial.print(" US2: "); Serial.print(dist2, 1); Serial.println(" cm");

    Serial.println("Motor PWM:");
    Serial.print(" Left: "); Serial.print(lastSentLeftUs); Serial.println(" us");
    Serial.print(" Right: "); Serial.print(lastSentRightUs); Serial.println(" us");
    Serial.println();

    lastLeftPulses = curLeft;
    lastRightPulses = curRight;
    lastPrintTime = now;
  }
}
#endif

void setup() {
  #ifdef ENABLE_TELEMETRY
    Serial.begin(115200);
    delay(500);
    Serial.println("System Initialised - Starting Telemetry...");
  #endif

  // Encoders
  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), readLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), readRightEncoder, RISING);

  // Ultrasonics
  pinMode(US1_TRIG, OUTPUT);
  pinMode(US1_ECHO, INPUT);
  pinMode(US2_TRIG, OUTPUT);
  pinMode(US2_ECHO, INPUT);

  // Victor 888s
  leftVictor.attach(LEFT_VICTOR_PIN);
  rightVictor.attach(RIGHT_VICTOR_PIN);
  stopMotors();
  delay(1000);
}

void loop() {
  // 1. Read both ultrasonic sensors sequentially (with brief gap to prevent crosstalk)
  float dist1 = readUltrasonicCM(US1_TRIG, US1_ECHO);
  delay(15);
  float dist2 = readUltrasonicCM(US2_TRIG, US2_ECHO);

  // 2. Check if BOTH sensors see the object within 60 cm
  bool objectDetectedByBoth = (dist1 > 0 && dist1 <= STOP_THRESHOLD_CM) &&
                              (dist2 > 0 && dist2 <= STOP_THRESHOLD_CM);

  if (objectDetectedByBoth) {
    // Immediately stop both motors
    stopMotors();
    #ifdef ENABLE_TELEMETRY
      printTelemetry(dist1, dist2);
    #endif

    #ifdef INDEFINITE_STOP_MODE
      // CASE 1: Complete Stop when object seen
      #ifdef ENABLE_TELEMETRY
        Serial.println(" Complete Stop Triggered ");
      #endif
      while (true) {
        stopMotors();
        delay(100);
      }
    #else
      // CASE 2: Stop, Turn Right (90 or 180 deg), and Continue
      #ifdef ENABLE_TELEMETRY
        Serial.println(" Executing Turn ");
      #endif
      delay(400); // Let vehicle come to a full physical rest
      
      turnRightDegrees(TURN_ANGLE_DEG);
      
      #ifdef ENABLE_TELEMETRY
        Serial.println(" Turn Complete - Resuming Drive ");
      #endif
    #endif
  } 
  else {
    // 3. Path is clear: Drive forward
    driveForwardWithRamp();
    #ifdef ENABLE_TELEMETRY
      printTelemetry(dist1, dist2);
    #endif
  }

  delay(20); // ~50Hz main control loop
}
