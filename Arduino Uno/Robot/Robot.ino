#include <Wire.h>
#include <math.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
//leg 0, front right. Then moving counter clockwise

#define SERVOMIN 110
#define SERVOMAX 500
#define SERVO_FREQ 50
#define DELAY 10

struct Servo{
  int servo_num;
  float curr_ang;
  float prev_ang;
  int angle_adjust = 0;
};

struct Coords{
  int x = 0;
  int y = 0;
  int z = 0;
};

struct Leg{
  int leg_num;
  Servo s1;
  Servo s2;
  Servo s3;
  Coords curr_pos;
  Coords prev_pos;
};

Leg leg[4];
float J1L = 39;
float J2L = 43;
float J3L = 80;

void setup() {
  Serial.begin(9600);
  Serial.flush();
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  pwm.setOscillatorFrequency(27000000);

  int pinnumber = -1;
  for(int i = 0; i < 4; i++){
    leg[i].leg_num = i;
    leg[i].s1.servo_num = ++pinnumber;
    leg[i].s2.servo_num = ++pinnumber;
    leg[i].s3.servo_num = ++pinnumber;
  }

  //adjustments to all servos
  leg[0].s1.angle_adjust = 0;
  leg[0].s2.angle_adjust = 0;
  leg[0].s3.angle_adjust = 0;

  leg[1].s1.angle_adjust = 0;
  leg[1].s2.angle_adjust = 0;
  leg[1].s3.angle_adjust = 0;

  leg[2].s1.angle_adjust = 0;
  leg[2].s2.angle_adjust = 0;
  leg[2].s3.angle_adjust = 0;

  leg[3].s1.angle_adjust = 90;
  leg[3].s2.angle_adjust = 90;
  leg[3].s3.angle_adjust = 16;

  testfunk(leg[0]);
}

void get_angles(Leg& leg, float x, float y, float z){

  //caculate angle for servo 1 given the position
  leg.s1.curr_ang = atan2f(y,x);
  float l = sqrt(y*y+x*x);
  float l2 = l - J1L;
  float r3 = sqrt(l2*l2+z*z);

  //caculate angle for servo 2 given the position
  double phi2 = atan2f(z,l2);
  double phi1 = acosf(constrain((pow(r3,2) + pow(J2L,2) - pow(J3L,2)) / (2*r3*J2L),-1,1));
  leg.s2.curr_ang = phi1 + phi2;

  //caculate angle for servo 3 given the position
  float phi3 = acos((pow(J2L, 2) + pow(J3L, 2) - pow(r3, 2)) / (2 * J2L * J3L));
  leg.s3.curr_ang = M_PI - phi3;

  //add angle adjustment to the servo angles
  leg.s1.curr_ang += leg.s1.angle_adjust;
  leg.s2.curr_ang += leg.s2.angle_adjust;
  leg.s3.curr_ang += leg.s3.angle_adjust;

  if(!leg.leg_num%2) //map angle for servo 2 in leg 1 and 3 because inverted
    leg.s2.curr_ang = map(leg.s2.curr_ang, 0, 180, 180, 0);

  else{ //map angle for servo 1 and 3 in leg 0 and 2 because inverted
    leg.s1.curr_ang = map(leg.s1.curr_ang , 0, 180, 180, 0);
    leg.s3.curr_ang = map(leg.s3.curr_ang , 0, 180, 180, 0); 
  }

  //ranges for the servos as a saftey
  if(leg.s1.curr_ang >= 139)
    leg.s1.curr_ang = 140;
  
  if(leg.s2.curr_ang >= 135)
    leg.s2.curr_ang = 135;

  if(leg.s3.curr_ang >= 160)
    leg.s3.curr_ang = 160;

  if(leg.s3.curr_ang <= 20)
    leg.s3.curr_ang = 20;
}

//translate given angle for the servo and moves the leg
void move_servo(Servo& servo){
  int pulse= map(servo.curr_ang, 180, 0, SERVOMIN, SERVOMAX);
  pwm.setPWM(servo.servo_num, 0, pulse);
}

void move_leg(Leg& leg, float x, float y, float z){
  //move a leg to a given position
  get_angles(leg, x, y, z);
  move_servo(leg.s1);
  move_servo(leg.s2);
  move_servo(leg.s3);
}

void starting_pos(){
  
  for(int i = -100; i <= 100; i++){
    get_angles(leg[3],i,0,0);
    delay(20);
    Serial.println(i);
    Serial.println(leg[3].s1.curr_ang);
    Serial.println(leg[3].s2.curr_ang);
    Serial.println(leg[3].s3.curr_ang);
    Serial.println("");
  }
}

void movelegstraight(Leg& leg, float x, float y, float z){
  //move a leg in a staight line
  float ix, iy, iz;

  //save current position to previus position
  leg.prev_pos.x = leg.curr_pos.x;
  leg.prev_pos.y = leg.curr_pos.y;
  leg.prev_pos.z = leg.curr_pos.z;

  //calculate the distance from point a to point b in a stait line
  float line_distance = sqrt(pow(leg.curr_pos.x - leg.prev_pos.x, 2) + pow(leg.curr_pos.y - leg.prev_pos.y, 2) + pow(leg.curr_pos.z - leg.prev_pos.z, 2));

  //calculate the next point on the line and calculate the servo angles
  for(double b = 0; b <= line_distance; b+=0,1){
    ix = x + b * (x - leg.prev_pos.x);
    iy = y + b * (y - leg.prev_pos.y);
    iz = z + b * (z - leg.prev_pos.z);
    move_leg(leg, ix, iy, iz);
    //new current position
    leg.curr_pos.x = ix;
    leg.curr_pos.y = iy;
    leg.curr_pos.z = iz;
  }
}

void testfunk(Leg& leg){
  for(int i = 20; i < 160; i++){
    leg.s3.curr_ang = i;
    move_servo(leg.s3);
    Serial.println(i);
    delay(200);
  }
}

void legwalk(){
  
}

void loop() {
}
