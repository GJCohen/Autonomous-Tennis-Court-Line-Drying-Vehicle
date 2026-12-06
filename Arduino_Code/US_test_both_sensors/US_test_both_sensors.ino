const int leftTrigPin = 6;
const int leftEchoPin = 7;

const int rightTrigPin = 8;
const int rightEchoPin = 11;

const unsigned long echoTimeout = 30000UL; // 30 ms; about 5 m maximum range

void setup() {
  pinMode(leftTrigPin, OUTPUT);
  pinMode(leftEchoPin, INPUT);
  digitalWrite(leftTrigPin, LOW);

  pinMode(rightTrigPin, OUTPUT);
  pinMode(rightEchoPin, INPUT);
  digitalWrite(rightTrigPin, LOW);

  Serial.begin(9600);
}

void loop() {
  long leftCm = readDistanceCm(leftTrigPin, leftEchoPin);
  delay(30); // Ensures ultrasonics don't interfere with each other

  long rightCm = readDistanceCm(rightTrigPin, rightEchoPin);
  delay(30);

  Serial.print("Left: ");
  if (leftCm == -1) {
    Serial.print("no echo");
  } else {
    Serial.print(leftCm);
    Serial.print(" cm");
  }

  Serial.print(" | Right: ");
  if (rightCm == -1) {
    Serial.println("no echo");
  } else {
    Serial.print(rightCm);
    Serial.println(" cm");
  }

  delay(100);
}

long readDistanceCm(int trigPin, int echoPin) {
  // Clear trigger
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  // Send a 10 microsecond trigger pulse
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, echoTimeout);

  if (duration == 0) {
    return -1; // No echo / out of range
  }

  // Distance in cm
  return duration / 58;
}