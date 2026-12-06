#include <Servo.h>

Servo motorController_L;
Servo motorController_R;

void setup() {
  motorController_L.attach(9, 1000, 2000);
  motorController_R.attach(10, 1000, 2000);

  motorController_L.writeMicroseconds(1500);  // Start neutral
  motorController_R.writeMicroseconds(1500);  // Start neutral
  
  delay(2000);
}

void loop() {
  //motorController.writeMicroseconds(1500);  // Neutral
  //delay(3000);

  motorController_L.writeMicroseconds(1880);  // Forward
  motorController_R.writeMicroseconds(1900);  // Forward
  delay(3000);

  //motorController.writeMicroseconds(1500);  // Neutral
  //delay(3000);

  //motorController.writeMicroseconds(1000);  // Full reverse
  //delay(3000);
}