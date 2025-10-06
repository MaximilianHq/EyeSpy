#include <Servo.h>
#include <math.h>
#include <ServoEasing.hpp>

#define SERVO1 2
#define SERVO2 3
#define SERVO3 4
#define SERVO4 5

// ====== Servo-klass ======
class CustomServo : public ServoEasing {
  public:
    //Servo servo;
    float angle_offset;
    float angle_current;
    float angle_max;
    float angle_min;

    CustomServo(float angle_min, float angle_max, float angle_offset = 0, float angle = 90)
      : angle_offset(angle_offset), angle_current(angle),
        angle_max(angle_max), angle_min(angle_min) {}

    void attach(int pin) {
      //servo.attach(pin);
      attach(pin);
      write(angle_current);
    }

    void write(float ang) {
      float output = ang + angle_offset;          // lägg till offset först
      output = constrain(output, angle_min, angle_max); // begränsa inom servoområdet
      easeTo(output,40);
      angle_current = ang;  // spara “logiskt” värde (utan offset)
    }
};

CustomServo s1(0, 180);
CustomServo s2(0, 180, 10);
CustomServo s3(0, 180, 45);
CustomServo s4(0,180);

float L1 = 20.0;
float L2 = 20.0;

struct Angles {
  float s1;
  float s2;
  float s3;
  float s4;
};

struct Point {
  float x;
  float y;
  float z;
};

// ==== rörelseparametrar ====
const int MAX_STEPS = 20;
Point currentStart, currentEnd;
Point currentPos; // <- där vi faktiskt befinner oss just nu
int stepCount = MAX_STEPS;
int currentStep = 0;
bool motionActive = false;
unsigned long lastStepTime = 0;
const unsigned long STEP_DELAY = 20; // 0.05 s mellan steg
unsigned long lastPathUpdate = 0;
const unsigned long PATH_INTERVAL = 1000; // ny bana var 0.5 s

// ===== hjälpfunktioner =====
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
  if (fabs(angles.s1) < 1e-3) angles.s1 = 90;
  angles.s2 = (a + b) * 180.0 / PI;
  angles.s3 = (PI/2 - 2*b) * 180.0 / PI;
  float ang_s4 = 180-angles.s2-angles.s3;
  angles.s4 = map(ang_s4, 0, 180, 180, 0); // inverted
  return angles;
}

// ===== generera bana (från aktuell position!) =====
void generatePath(Point end) {
  currentStart = currentPos; // börja där vi faktiskt är
  currentEnd   = end;
  currentStep  = 0;
  motionActive = true;

  Serial.print("Ny bana -> ");
  Serial.print("("); Serial.print(currentStart.x);
  Serial.print(", "); Serial.print(currentStart.y);
  Serial.print(", "); Serial.print(currentStart.z);
  Serial.print(") → ("); Serial.print(end.x);
  Serial.print(", "); Serial.print(end.y);
  Serial.print(", "); Serial.print(end.z);
  Serial.println(")");
}

// ===== kör kontinuerlig rörelse =====
void updateMotion() {
  if (!motionActive) return;

  unsigned long now = millis();
  if (now - lastStepTime < STEP_DELAY) return; // 50 ms mellan steg
  lastStepTime = now;

  float t = (float)currentStep / (stepCount - 1);
  currentPos.x = currentStart.x + t * (currentEnd.x - currentStart.x);
  currentPos.y = currentStart.y + t * (currentEnd.y - currentStart.y);
  currentPos.z = currentStart.z + t * (currentEnd.z - currentStart.z);

  Angles a = get_angles(currentPos.x, currentPos.y, currentPos.z);
  s1.write(a.s1);
  s2.write(a.s2);
  s3.write(a.s3);
  s4.write(a.s4);

  Serial.print("Steg "); Serial.print(currentStep);
  Serial.print(": X="); Serial.print(currentPos.x);
  Serial.print(" Y="); Serial.print(currentPos.y);
  Serial.print(" Z="); Serial.print(currentPos.z);
  Serial.print(" | S1="); Serial.print(a.s1);
  Serial.print(" S2="); Serial.print(a.s2);
  Serial.print(" S3="); Serial.println(a.s3);
  Serial.print(" S4="); Serial.println(a.s4);

  currentStep++;
  if (currentStep >= stepCount) {
    // sluta inte helt — håll positionen tills nästa bana kommer
    motionActive = false;
  }
}

void setup() {
  Serial.begin(9600);
  s1.attach(SERVO1);
  s2.attach(SERVO2);
  s3.attach(SERVO3);
  s4.attach(SERVO4);
  
  s1.setEasingType(EASE_CUBIC_IN_OUT);
  s2.setEasingType(EASE_CUBIC_IN_OUT);
  s3.setEasingType(EASE_CUBIC_IN_OUT);
  s4.setEasingType(EASE_CUBIC_IN_OUT);

  // initposition
  currentPos = {0, 20, 25};
  currentStart = currentPos;
  currentEnd = currentPos;

  Serial.println("Reaktiv rörelse redo (ny bana = direkt ny riktning)");
}

void loop() {
  unsigned long now = millis();
  updateMotion();

  // generera ny bana var 0.5 s (test)
  if (now - lastPathUpdate > PATH_INTERVAL) {
    lastPathUpdate = now;

    // skapa slumpmässig ny målpunkt
    Point B;
    B.x = random(-20, 20);
    B.y = random(0,30);
    B.z = random(15, 35);

    generatePath(B);
  }
}
