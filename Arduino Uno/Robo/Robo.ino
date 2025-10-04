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
      write(angle_current);
    }

    void write(float ang) {
      angle_current = constrain(ang, angle_min, angle_max);
      servo.write(angle_current + angle_offset);
    }

    float get_angle() {
      return angle_current;
    }
};

CustomServo s1(0, 180);
CustomServo s2(0, 180);
CustomServo s3(0, 180);

float L1 = 20.0;
float L2 = 20.0;

struct Angles {
  float s1;
  float s2;
  float s3;
};

// ==========================
// Beräknar vinklarna i grader
// ==========================
Angles get_angles(float x, float y, float z) {
  Angles angles;

  float r = sqrt(x*x + y*y);
  float h = sqrt(r*r + z*z);
  float a = atan2(z, r);

  float arg = h / (2 * L1);
  if (arg > 1.0) arg = 1.0;
  if (arg < -1.0) arg = -1.0;

  float b = acos(arg);

  angles.s1 = atan2(y, x) * 180.0 / PI;
  if (fabs(angles.s1) < 1e-3)
    angles.s1 = 90;

  angles.s2 = (a + b) * 180.0 / PI;
  angles.s3 = (PI/2 - 2*b) * 180.0 / PI;

  return angles;
}

// ==========================
// Flytta mellan två punkter i 5 steg
// ==========================
void move_between_points() {
  // Nåbara testpunkter (justera fritt)
  float x1 = 10, y1 = 20, z1 = 25;
  float x2 = -10, y2 = 15, z2 = 30;
  const int steps = 5;
  const int delay_time = 500; // ms per steg

  Serial.println("Startar fram-och-tillbaka-rörelse...");

  while (true) {  // kör konstant
    // Framåt (A → B)
    for (int i = 0; i <= steps; i++) {
      float t = (float)i / steps;
      float x = x1 + t * (x2 - x1);
      float y = y1 + t * (y2 - y1);
      float z = z1 + t * (z2 - z1);

      Angles a = get_angles(x, y, z);
      s1.write(a.s1);
      s2.write(a.s2);
      s3.write(a.s3);

      Serial.print("Steg "); Serial.print(i);
      Serial.print(": X="); Serial.print(x);
      Serial.print(" Z="); Serial.print(z);
      Serial.print("  S1="); Serial.print(a.s1);
      Serial.print("  S2="); Serial.print(a.s2);
      Serial.print("  S3="); Serial.println(a.s3);

      delay(delay_time);
    }

    // Tillbaka (B → A)
    for (int i = steps; i >= 0; i--) {
      float t = (float)i / steps;
      float x = x1 + t * (x2 - x1);
      float y = y1 + t * (y2 - y1);
      float z = z1 + t * (z2 - z1);

      Angles a = get_angles(x, y, z);
      s1.write(a.s1);
      s2.write(a.s2);
      s3.write(a.s3);

      delay(delay_time);
    }
  }
}

// ==========================

void setup() {
  Serial.begin(9600);
  s1.attach(SERVO1);
  s2.attach(SERVO2);
  s3.attach(SERVO3);

  Serial.println("Ange x y z på en rad, eller skriv 'h' för pendelrörelse:");
}

void loop() {
  if (Serial.available() > 0) {
    // Starta rörelse med 'h'
    if (Serial.peek() == 'h' || Serial.peek() == 'H') {
      Serial.read(); // ta bort tecknet
      move_between_points();
      return;
    }

    // Manuell styrning
    float x = Serial.parseFloat();
    float y = Serial.parseFloat();
    float z = Serial.parseFloat();

    if (Serial.read() == '\n' || Serial.read() == '\r') {
      Serial.print("Mottaget X="); Serial.print(x);
      Serial.print(" Y="); Serial.print(y);
      Serial.print(" Z="); Serial.println(z);

      Angles angles = get_angles(x, y, z);

      Serial.print("S1="); Serial.print(angles.s1);
      Serial.print("  S2="); Serial.print(angles.s2);
      Serial.print("  S3="); Serial.println(angles.s3);

      s1.write(angles.s1);
      s2.write(angles.s2);
      s3.write(angles.s3);
    }
  }
}
