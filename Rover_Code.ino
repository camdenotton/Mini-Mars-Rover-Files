//Import servo function library
#include <Servo.h>
#include <math.h>

//Rover body constants (length in mm)
int const L = 350;
int const W = 343; // need to account for suspension

//Servo motor pins (PWM)
const int FL = 45; //Front Left
const int RL = 44; //Rear Left
const int FR = 4; //Front Right
const int RR = 7; //Rear Right

//DC motor pins (EN: PWM, IN: Digital)
//Pin numbers for front right motor (OUT3, OUT4 of left driver)
const int FR_ENB = 3;
const int FR_IN3 = 30;
const int FR_IN4 = 32;

//Pin numbers for center right motor (OUT1, OUT2 of center driver)
const int CR_ENA = 5;
const int CR_IN1 = 38;
const int CR_IN2 = 40;

//Pin numbers for rear right motor (OUT3, OUT4 of right driver)
const int RR_ENB = 9;
const int RR_IN3 = 52;
const int RR_IN4 = 46;

//Left Motors
//Pin numbers for front left motor (OUT1, OUT2 of right driver)
const int FL_ENA = 8;
const int FL_IN1 = 53;
const int FL_IN2 = 47;

//Pin numbers for center left motor (OUT3, OUT4 of center driver)
const int CL_ENB = 6;
const int CL_IN3 = 39;
const int CL_IN4 = 41;

//Pin numbers for rear left motor (OUT1, OUT2 of left driver)
const int RL_ENA = 2;
const int RL_IN1 = 31;
const int RL_IN2 = 33;

//Pin numbers for RC input (PWM)
const int ch1 = 13; //Servo control
const int ch3 = 12; //DC speed
const int ch6 = 11; //DC direction

//Set servo dead zone values (Range: 1000-2000ms)
const int deadMin = 1450;
const int deadMax = 1550;
const int deadMid = 1500;

//Create readChannelDC function to map channel inputs (1000-2000ms) to set range of values
int readChannelDC(int channelInput, int minLimit, int maxLimit, int defaultValue) {
  int inputValue = pulseIn(channelInput, HIGH, 100000);
  if (inputValue < 100) return defaultValue;
  
  //Constrain input to 1000-2000 range
  inputValue = constrain(inputValue, 1050, 1950);

  return map(inputValue, 1050, 1950, minLimit, maxLimit);
}

//Create readChannelServo function to map channel inputs (1000-2000ms) to set range of values
//Constrains values based on set dead zone (default value is in middle of range)
int readChannelServo(int channelInput, int minLimit, int maxLimit, int defaultValue) {
  int inputValue = pulseIn(channelInput, HIGH, 100000);
  if (inputValue < 100) return defaultValue;
  
  //Constrain input to 1000-2000 range
  inputValue = constrain(inputValue, 1050, 1950);

  //Set inputValue to median value if within dead zone
  if (inputValue >= deadMin && inputValue <= deadMax) {
    inputValue = deadMid;
  }

  return map(inputValue, 1050, 1950, minLimit, maxLimit);
}

//Create readSwitch function to map channel inputs (1000-2000ms) to either HIGH (1) or LOW (0)
int readSwitch(int channelInput, int defaultValue) {
  int inputValue = pulseIn(channelInput, HIGH, 100000);
  if (inputValue < 100) return defaultValue;

  //Sets input values less than 1500 (middle of range) to LOW, all other values to HIGH
  if (inputValue < 1500) {
    return LOW;
  }
  else {
    return HIGH;
  }
  
}

//Use Ackermann steering geometry to calculate outside (front) wheel angle given inside (front) wheel angle input
int calculateOutsideAngle(int insideAngle, int wheelbaseLength, int trackWidth) {
  float insideAngleRad = insideAngle * (M_PI / 180);
  int outsideAngle = atan(1 / ((1 / tan(insideAngleRad)) + ((2.0*trackWidth)/ wheelbaseLength))) * (180 / M_PI); //MUST have 2.0 to force float math operation
  return outsideAngle;
}

//Create servo objects
Servo servoFL; //Front Left
Servo servoRL; //Rear Left
Servo servoFR; //Front Right
Servo servoRR; //Rear Right

void setup() {
  //Set serial baud rate to 115,200 bits/s
  Serial.begin(115200);
  
  //Attach servo pins
  servoFL.attach(FL);
  servoRL.attach(RL);
  servoFR.attach(FR);
  servoRR.attach(RR);

  //Set DC motor pins to OUTPUT
  //Right motors
  pinMode(FR_ENB, OUTPUT);
  pinMode(FR_IN3, OUTPUT);
  pinMode(FR_IN4, OUTPUT);

  pinMode(CR_ENA, OUTPUT);
  pinMode(CR_IN1, OUTPUT);
  pinMode(CR_IN2, OUTPUT);

  pinMode(RR_ENB, OUTPUT);
  pinMode(RR_IN3, OUTPUT);
  pinMode(RR_IN4, OUTPUT);

  //Left motors
  pinMode(FL_ENA, OUTPUT);
  pinMode(FL_IN1, OUTPUT);
  pinMode(FL_IN2, OUTPUT);

  pinMode(CL_ENB, OUTPUT);
  pinMode(CL_IN3, OUTPUT);
  pinMode(CL_IN4, OUTPUT);

  pinMode(RL_ENA, OUTPUT);
  pinMode(RL_IN1, OUTPUT);
  pinMode(RL_IN2, OUTPUT);

  //Set RC reciever pins to INPUT
  pinMode(ch1, INPUT);
  pinMode(ch3, INPUT);
  pinMode(ch6, INPUT);
}

//Declare varaibles for input values from RC reciever
int ch1Value;
int ch3Value;
int ch6Value;

void loop() {
  //ch3Value = pulseIn(ch3, HIGH, 100000); for testing purposes, to get raw input values
  //ch6Value = pulseIn(ch6, HIGH, 100000);

  //Get RC receiver inputs and map/constrain to expected range
  ch1Value = readChannelServo(ch1, 0, 180, 90); //Servo steering angle input, maps to 0-180
  ch3Value = readChannelDC(ch3, 0, 255, 0); //DC throttle input, maps to 0-255
  ch6Value = readSwitch(ch6, LOW); //DC direction input, mapos to 0/1

  //Display serial data to serial monitor
  Serial.print("Ch1: ");
  Serial.print(ch1Value);
  Serial.print(" ");

  Serial.print("Ch3: ");
  Serial.print(ch3Value);
  Serial.print(" ");

  Serial.print("Ch6: ");
  Serial.print(ch6Value);
  Serial.print("\n");

  //Set steering angles
  int inputAngle = ch1Value;
  
  //Declare servo angle variables and set to default value (90 degrees)
  int FL_angle = 90;
  int RL_angle = 90;
  int FR_angle = 90;
  int RR_angle = 90;

  //Case 1: steering input is to the left (left wheels are inside, right wheels are outside)
  if (inputAngle < 90) {
    int insideAngle = inputAngle;
    int outsideAngle = 90 - calculateOutsideAngle(90 - insideAngle, L, W);

    FL_angle = insideAngle;
    RL_angle = map(insideAngle, 0, 180, 180, 0); //Opposite angle of front wheel
    FR_angle = outsideAngle;
    RR_angle = map(outsideAngle, 0, 180, 180, 0); //Opposite angle of front wheel
  }
  //Case 2: steering input is to the right (right wheels are inside, left wheels are outside)
  else if (inputAngle > 90) {
    int insideAngle = inputAngle;
    int outsideAngle = 90 + calculateOutsideAngle(insideAngle - 90, L, W);

    FL_angle = outsideAngle;
    RL_angle = map(outsideAngle, 0, 180, 180, 0);
    FR_angle = insideAngle;
    RR_angle = map(insideAngle, 0, 180, 180, 0);
  }
  //Case 3: not steering input, all wheels stay straight (no change to angle variables)

  //Write servo angles to servo objects
  servoFL.write(FL_angle);
  servoRL.write(RL_angle);
  servoFR.write(FR_angle);
  servoRR.write(RR_angle);
  Serial.print(" Input Angle: ");
  Serial.print(inputAngle);

  Serial.print(" FL: ");
  Serial.print(FL_angle);
  Serial.print(" RL: ");
  Serial.print(RL_angle);
  Serial.print(" FR: ");
  Serial.print(FR_angle);
  Serial.print(" RR: ");
  Serial.print(RR_angle);
  Serial.print("\n");

  //Set direction of right motors
  digitalWrite(FR_IN3, !ch6Value);
  digitalWrite(FR_IN4, ch6Value);

  digitalWrite(CR_IN1, !ch6Value);
  digitalWrite(CR_IN2, ch6Value);

  digitalWrite(RR_IN3, !ch6Value);
  digitalWrite(RR_IN4, ch6Value);

  //Set direction of left motors
  digitalWrite(FL_IN1, ch6Value);
  digitalWrite(FL_IN2, !ch6Value);

  digitalWrite(CL_IN3, ch6Value);
  digitalWrite(CL_IN4, !ch6Value);

  digitalWrite(RL_IN1, ch6Value);
  digitalWrite(RL_IN2, !ch6Value);

  //Set speed of motors
  //Right motors
  analogWrite(FR_ENB, ch3Value);
  analogWrite(CR_ENA, ch3Value);
  analogWrite(RR_ENB, ch3Value);

  //Left motors
  analogWrite(FL_ENA, ch3Value);
  analogWrite(CL_ENB, ch3Value);
  analogWrite(RL_ENA, ch3Value);

  //1ms delay in looping
  delay(100);
}

