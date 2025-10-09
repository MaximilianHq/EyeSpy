//#include <Servo.h>
#include <math.h>
#include <ServoEasing.hpp>

#define SERVO1 2
#define SERVO2 3
#define SERVO3 4
#define SERVO4 5

// ====== Servo-klass ======

ServoEasing s1;
ServoEasing s2;
ServoEasing s3;
ServoEasing s4;
//ServoEasing s5;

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
  angles.s2 = (a + b) * 180.0 / PI + 10;
  angles.s3 = (PI/2 - 2*b) * 180.0 / PI  + 45;
  float ang_s4 = 180-angles.s2-angles.s3;
  angles.s4 = map(ang_s4, 0, 180, 180, 0); // inverted
  return angles;
}

void move_servos(Point P){
  Angles ang = get_angles(P.x, P.y, P.z);
  s1.setEaseTo(ang.s1, 50);
  s2.setEaseTo(ang.s2, s1.mMillisForCompleteMove);
  s3.setEaseTo(ang.s3, s1.mMillisForCompleteMove);
  s4.setEaseTo(ang.s4, s1.mMillisForCompleteMove);
  //s5.startEaseTo(ang.s5);
  // starta alla samtidigt
  synchronizeAllServosAndStartInterrupt();

  Serial.println(s1.getCurrentAngle());
  Serial.println(s2.getCurrentAngle());
  Serial.println(s3.getCurrentAngle());
  Serial.println(s4.getCurrentAngle());
  //Serial.Println(s5.getCurrentAngle())
}

void setup() {
  Serial.begin(9600);
  Serial.println("Attaching Servos...");
  s1.attach(SERVO1, 90);
  s2.attach(SERVO2, 90);
  s3.attach(SERVO3, 90);
  s4.attach(SERVO4, 90);
  //s5.attach(SERVO5,90);
  
  s1.setEasingType(EASE_CUBIC_IN_OUT);
  s2.setEasingType(EASE_CUBIC_IN_OUT);
  s3.setEasingType(EASE_CUBIC_IN_OUT);
  s4.setEasingType(EASE_CUBIC_IN_OUT);
  //s5.setEasingType(EASE_CUBIC_IN_OUT);
  enableServoEasingInterrupt();

  // initposition
  currentPos = {0, 20, 25};
  currentStart = currentPos;
  currentEnd = currentPos;

  move_servos(currentPos);
}

void loop() {
  // Exempel: byt mål hela tiden utan att vänta
  Point P1 = {5, 5, 30};
  move_servos(P1);
  delay(2000);   // kort delay, men rörelsen kommer avbrytas om nästa kommando ges

  Point P3 = {-10, 10, 25};
  move_servos(P3);
  delay(2000);

}
