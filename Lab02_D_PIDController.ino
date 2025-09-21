// WHEEL MOTORS initializing
#include "DFRobotMotorShield.h"
DFRobotMotorShield motors;

// motor speed parameters
int Lspeed, Rspeed;
const int SETPOINT = 3;
float sensorLocation;
const float L_normalSpeed = 150.00;
const float R_normalSpeed = 160.00;
float L_Delta = 0.0;
float R_Delta = 0.0;
const int max_speed = 255;

// PID constants. mess with P then D
const float KP_L = 55.0;
const float KI_L = 18.0;
const float KD_L = 45.0;
const float KP_R = 60.0;
const float KI_R = 25.0;
const float KD_R = 55.0;
float Delta_T = .001; // time in seconds

// PID variables
float error = 0.0;
float prevError = 0.0;
float leftIntegral = 0.0;
float leftDeriv = 0.0;
float rightIntegral = 0.0;
float rightDeriv = 0.0;

//time variables/conversions
long currentMillis = 0;
long prevMillis = 0;

// SERVO MOTOR initializing
#include <Servo.h>
Servo myservo;
#define SERVO_PIN 42  // can also be pins 44 or 46 on sensor shield
int pos = 90; 


//INFRARED SENSOR initializing
#define IR1_PIN A11
#define IR2_PIN A12
#define IR3_PIN A13
#define IR4_PIN A14
#define IR5_PIN A15

int IR1Val, IR2Val, IR3Val, IR4Val, IR5Val;

//IR SENSOR maxes, mins, and ranges
int ir1_max = 978, ir2_max = 978, ir3_max = 981, ir4_max = 980, ir5_max = 980; //max vals

int ir1_min = 437, ir2_min = 427, ir3_min = 566, ir4_min = 529, ir5_min = 538; //min vals

const float ir1_range = ir1_max - ir1_min;
const float ir2_range = ir2_max - ir2_min;
const float ir3_range = ir3_max - ir3_min;
const float ir4_range = ir4_max - ir4_min;
const float ir5_range = ir5_max - ir5_min;

float ir1, ir2, ir3, ir4, ir5;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
}

void loop() {
  
  currentMillis = millis();

  //read all values from IR sensors
  IR1Val = analogRead(IR1_PIN);
  IR2Val = analogRead(IR2_PIN);
  IR3Val = analogRead(IR3_PIN);
  IR4Val = analogRead(IR4_PIN);
  IR5Val = analogRead(IR5_PIN);

  //compute normalized channel vals
  ir1 = normalized(IR1Val, ir1_min, ir1_range);
  ir2 = normalized(IR2Val, ir2_min, ir2_range);
  ir3 = normalized(IR3Val, ir3_min, ir3_range);
  ir4 = normalized(IR4Val, ir4_min, ir4_range);
  ir5 = normalized(IR5Val, ir5_min, ir5_range);

  // compute weighted location of the line
  sensorLocation = sensLocation(ir1, ir2, ir3, ir4, ir5);

  //use PID controller to compute new motor speeds every Delta_T
  if (currentMillis - prevMillis >= Delta_T) {
    
    PIDCodeM1(sensorLocation);
    PIDCodeM2(sensorLocation);
    motors.setM1Speed(Rspeed);
    motors.setM2Speed(Lspeed);

    prevMillis = currentMillis;
  }

}

float normalized(float sensVal, float min, float range) {
  float normVal = (sensVal-min)/range;
  return (1.001-constrain(normVal, 0, 1));
}

float sensLocation (float i1, float i2, float i3, float i4, float i5) {
  float numerator = (i1*1) + (i2*2) + (i3*3) + (i4*4) + (i5*5);
  float denominator = i1 + i2 + i3 + i4 + i5;

  float xcoord = numerator/denominator;
  return xcoord;
}

// RIGHT motor speed PID
void PIDCodeM1(float sensorLocation) {
  error = SETPOINT - sensorLocation;

  // integral
  rightIntegral += (error * Delta_T);
  if (((KI_R * rightIntegral) > max_speed) && (KI_R != 0.0)) {
    rightIntegral = max_speed / KI_R;
  }
  else if (((KI_R * rightIntegral) < -max_speed) && (KI_R != 0.0)) {
    rightIntegral = -max_speed / KI_R;
  }
  else {
    rightIntegral = 0.0;
  }

  // derivative
  rightDeriv = (error - prevError)/Delta_T;

  // PID
  R_Delta = KP_R * error + KI_R * rightIntegral + KD_R * rightDeriv;
  Rspeed = R_normalSpeed + R_Delta; // + or -

  // check overall saturation gain
  if (Rspeed > max_speed) {
    Rspeed = max_speed;
  }
  else if (Rspeed < -max_speed) {
    Rspeed = -max_speed;
  }

  prevError = error;
} 


// LEFT motor speed PID
void PIDCodeM2(float sensorLocation) {
  error = SETPOINT - sensorLocation;

  // integral
  leftIntegral += (error * Delta_T);
  if (((KI_L * leftIntegral) > max_speed) && (KI_L != 0.0)) {
    leftIntegral = max_speed / KI_L;
  }
  else if (((KI_L * leftIntegral) < -max_speed) && (KI_L != 0.0)) {
    leftIntegral = -max_speed / KI_L;
  }
  else {
    leftIntegral = 0.0;
  }

  // derivative
  leftDeriv = (error - prevError)/0.001;

  // PID
  L_Delta = (KP_L * error) + (KI_L * leftIntegral) + (KD_L * leftDeriv);
  Lspeed = L_normalSpeed - L_Delta; // + or -

  // check overall saturation gain
  if (Lspeed > max_speed) {
    Lspeed = max_speed;
  }
  else if (Lspeed < -max_speed) {
    Lspeed = -max_speed;
  }

  prevError = error;
} 