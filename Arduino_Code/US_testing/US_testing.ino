// Ultrasonic sensors

const int trigPin = 6;
const int echoPin = 7;

void setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);

  Serial.begin(9600);
}

void loop() {
  // Send a 10 microsecond trigger pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);

  if (duration == 0) {
    Serial.println("No echo received");
  } else {
    long inches = microsecondsToInches(duration);
    long cm = microsecondsToCentimeters(duration);

    Serial.print(inches);
    Serial.print(" in, ");
    Serial.print(cm);
    Serial.println(" cm");
  }

  delay(100);
}

long microsecondsToInches(unsigned long microseconds) {
  return microseconds / 148;
}

long microsecondsToCentimeters(unsigned long microseconds) {
  return microseconds / 58;
}