#include <Servo.h>
#include <math.h>

//Define the servo data pins on the board
#define SERVO1 2
#define SERVO2 3
#define SERVO3 4
#define SERVO4 5
#define SERVO5 6

//Defines fysical lengths of the arm (cm)
double L1 = 6.8;
double L2 = 20;
double L3 = 20;

Servo servo[5];
const int NUM_SERVOS = 5;
const int servoPins[NUM_SERVOS] = {SERVO1, SERVO2, SERVO3, SERVO4, SERVO5};

//Current angles of eatch servo
double curr_angle[5];
double prev_angle[5];


//Current and previos position
double curr_pos[3];
double prev_pos[3];


//Function to calculate the angle of eatch servo based on the given coordinate using invers kinematics
void servo_angles(double x, double y, double z){
  
  //move current angle to previos angle
  for(int i = 0; i <= NUM_SERVOS-1; i++)
    prev_angle[i] = curr_angle[i];
  
  //invers kinematics
  double z2 = z-L1;
  double r = sqrt(x*x + y*y);
  double s = sqrt(r*r + z*z);
  curr_angle[0] = atan2(y,x);
  curr_angle[2] = acos((s*s-L2*L2-L3*L3)/(2*L2*L3));
  curr_angle[1] = atan2(z2,r) - acos((s*s-L2*L2-L3*L3)/(2*s*L2));

  //some protection, might be redundant
  for(int j = 0; j <= NUM_SERVOS-1; j++){
    if(curr_angle[j] > 180)
      curr_angle[j] = 180;
    if(curr_angle[j] < 0)
      curr_angle[j] = 0;
  }

  //move to new position
  move_servo();
}

//Uses wirte() to move servo to current angle
void move_servo(){
  //OBS! write() har the form write(int angle) so the precistion isnt the greatest
  for(int i = 0; i < 3; i++){
    prev_pos[i] = curr_pos[i];
    servo[i].write(curr_angle);
  }
}

void setup() {
  Serial.begin(9600);

  //Attatches eath servo to its corespondng pin
  for(int i = 0; i < NUM_SERVOS; i++)
    servo[i].attatch(servoPins[i]);
}

void loop() {
  // put your main code here, to run repeatedly:

}
