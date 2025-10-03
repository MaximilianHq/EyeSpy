#include <Servo.h>
#include <math.h>

#define SERVO1 2
#define SERVO2 3
#define SERVO3 4

class CustomServo {
  public:
    Servo servo;
    float angle_offset;
    float angle_current;
    float angle_max;
    float angle_min;

    CustomServo(float angle_min, float angle_max, float angle_offset = 0, float angle = 90) 
      : angle_offset(angle_offset), angle_current(angle), angle_max(angle_max), angle_min(angle_min) {}

    void attach(int pin)  {
      servo.attach(pin);
      write(angle_current); // startläge
    }

    void write(float ang) {
      angle_current = constrain(ang, angle_min, angle_max);
      servo.write(angle_current + angle_offset);
    }

    float get_angle(){
      return angle_current;
    }
};

CustomServo s1(0,180); // bas
CustomServo s2(0,180); // axel
CustomServo s3(0,180); // arm

float L1 = 20.0;
float L2 = 20.0;

void setup() {
  Serial.begin(9600);

  s1.attach(SERVO1);
  s2.attach(SERVO2);
  s3.attach(SERVO3);
}

void loop() {
  // Målpunkt
  float x = 12.0;
  float y = 5.0;
  float z = 30.0;

  float theta0 = atan2(y, x);
  float r = sqrt(x * x + y * y);

  float d = (r*r + z*z - L1*L1 - L2*L2) / (2 * L1 * L2);
  if (d < -1.0 || d > 1.0) {
    Serial.println("Target out of reach!");
    delay(1000);
    return;
  }

  float theta2 = acos(d);
  float theta1 = atan2(z, r) - atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));

  // Radian → grader
  theta0 = theta0 * 180.0 / PI;
  theta1 = theta1 * 180.0 / PI;
  theta2 = theta2 * 180.0 / PI;

  // Map till servo-orientering:
  // Bas rakt av i grader
  float servo0 = constrain(theta0, 0, 180);
  // Axel och arm (90° = rakt upp, <90° = framåt)
  float servo1 = constrain(90 - theta1, 0, 180);
  float servo2 = constrain(90 - theta2, 0, 180);

  s1.write(servo0);
  s2.write(servo1);
  s3.write(servo2);

  Serial.print("Servo0: "); Serial.println(servo0);
  Serial.print("Servo1: "); Serial.println(servo1);
  Serial.print("Servo2: "); Serial.println(servo2);
  Serial.println("----");

  delay(2000);
}
