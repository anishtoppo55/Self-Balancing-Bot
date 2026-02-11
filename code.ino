
/* Refrences:
      PID: https://github.com/br3ttb/Arduino-PID-Library/tree/master
      MPU: https://github.com/jrowberg/i2cdevlib/tree/master/Arduino/MPU6050
      I2CDev: https://github.com/jrowberg/i2cdevlib
*/

//PID library
#include <PID_v1.h>

//Servo setup
#include <Servo.h>
Servo servo1; //hand
Servo servo2; //shoulder

//These are needed for MPU
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <Wire.h>

MPU6050 mpu;

// MPU control/status vars
bool dmpReady = false;  // set true if DMP init was successful
uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
uint16_t fifoCount;     // count of all bytes currently in FIFO
uint8_t fifoBuffer[64]; // FIFO storage buffer

// orientation/motion vars
Quaternion q;           // [w, x, y, z]         quaternion container
VectorFloat gravity;    // [x, y, z]            gravity vector
float ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector
VectorInt16 gy;         // [x, y, z]            gyro sensor measurements

volatile bool mpuInterrupt = false; // indicates whether MPU interrupt pin has gone high
void dmpDataReady() {
    mpuInterrupt = true;
}


// PID limits and sample times
#define PID_MIN_LIMIT -255  //Min limit for Yaw & Pitch PID
#define PID_MAX_LIMIT 255  //Max limit for Yaw & Pitch PID 
#define PID_SAMPLE_TIME_IN_MILLI 10  //This is PID sample time in milliseconds

#define PID_SETPOINT_MIN_LIMIT -3 //Min limit for Setpoint PID 
#define PID_SETPOINT_MAX_LIMIT 3 //Max limit for Setpoint PID 
#define PID_SETPOINT_SAMPLE_TIME_IN_MILLI 10  //This is PID sample time in milliseconds

// Angle correction to keep the robot vertical
#define SETPOINT_PITCH_ANGLE_OFFSET -1.19 // Offset for pitch angle setpoint
double setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET;
#define MIN_ABSOLUTE_SPEED 30  //Min motor speed 


// PID variables
double setpointWheelDotAvg = 0.0;  // Desired average wheel speed (setpoint for setpoint PID)
double wheel_dot_avg = 0.0;        // Measured average wheel speed

double pitchGyroAngle = 0;         // Measured pitch angle from MPU6050
double pitchPIDOutput = 0;         // Output of pitch PID controller

double setpointYawRate = 0;        // Desired yaw rate (setpoint for yaw PID)
double yawGyroRate = 0;            // Measured yaw rate from MPU6050
double yawPIDOutput = 0;           // Output of yaw PID controller


// PID tuning parameters
double PID_SETPOINT_KP = 0.14;     // Proportional gain for setpoint PID
double PID_SETPOINT_KI = 2.0;      // Integral gain for setpoint PID
double PID_SETPOINT_KD = 0.00002;  // Derivative gain for setpoint PID

double PID_PITCH_KP = 22.5;        // Proportional gain for pitch PID
double PID_PITCH_KI = 275;         // Integral gain for pitch PID
double PID_PITCH_KD = 1.1;         // Derivative gain for pitch PID

double PID_YAW_KP = 1.2;           // Proportional gain for yaw PID
double PID_YAW_KI = 3.00;          // Integral gain for yaw PID
double PID_YAW_KD = 0;             // Derivative gain for yaw PID

// PID controller instances
PID setpointPID(&wheel_dot_avg, &setpointPitchAngle, &setpointWheelDotAvg,PID_SETPOINT_KP, PID_SETPOINT_KI, PID_SETPOINT_KD, DIRECT);
PID pitchPID(&pitchGyroAngle, &pitchPIDOutput, &setpointPitchAngle, PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, DIRECT);
PID yawPID(&yawGyroRate, &yawPIDOutput, &setpointYawRate, PID_YAW_KP, PID_YAW_KI, PID_YAW_KD, DIRECT);

// Motor control pins
int enableMotor1 = 6;              // Enable pin for motor 1
int motor1Pin1 = A2;               // Control pin 1 for motor 1
int motor1Pin2 = A3;               // Control pin 2 for motor 1

int motor2Pin1 = 4;                // Control pin 1 for motor 2
int motor2Pin2 = 9;                // Control pin 2 for motor 2
int enableMotor2 = 5;              // Enable pin for motor 2

// // Encoder Pins
// #define encodPinAR 7  // Right Encoder A
// #define encodPinBR 2  // Right Encoder B
// #define encodPinAL 8  // Left Encoder A
// #define encodPinBL 3  // Left Encoder B

// Encoder Pins
#define encodPinAR 8  // Right Encoder A
#define encodPinBR 3  // Right Encoder B
#define encodPinAL 2  // Left Encoder A
#define encodPinBL 7  // Left Encoder B

// Encoder variables
volatile int wheel_pulse_count_left = 0;  // Pulse count for left encoder
volatile int wheel_pulse_count_right = 0; // Pulse count for right encoder
double wheel_angle_left = 0.0;            // Current angle of left wheel
double wheel_angle_old_left = 0.0;        // Previous angle of left wheel
double wheel_dot_left = 0.0;              // Speed of left wheel
double wheel_angle_right = 0.0;           // Current angle of right wheel
double wheel_angle_old_right = 0.0;       // Previous angle of right wheel
double wheel_dot_right = 0.0;             // Speed of right wheel
const double pulses_per_revolution = 720.0; // Pulses per revolution for encoders

// Servo Variables
int servo1angle = 15;      // Initial angle for servo 1 (hand)
int servo1target = 15;     // Target angle to reach to grab the box

int servo2angle = 77;     // Initial angle for servo 2 (shoulder)
float command_vel = 1;    // Target velocity

// Function Name: setupPID
// Input: None
// Output: None
// Logic: Configures the PID controllers with their respective limits, modes, and sample times.
// Example Call: setupPID();
void setupPID()
{
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetMode(AUTOMATIC);
  pitchPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);

  yawPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  yawPID.SetMode(AUTOMATIC);
  yawPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);

  setpointPID.SetOutputLimits(PID_SETPOINT_MIN_LIMIT, PID_SETPOINT_MAX_LIMIT);
  setpointPID.SetMode(AUTOMATIC);
  setpointPID.SetSampleTime(PID_SETPOINT_SAMPLE_TIME_IN_MILLI);
    
}

// Function Name: setupMotors
// Input: None
// Output: None
// Logic: Initializes motor control pins and sets motors to stop.
// Example Call: setupMotors();
void setupMotors()
{
  pinMode(enableMotor1,OUTPUT);
  pinMode(motor1Pin1,OUTPUT);
  pinMode(motor1Pin2,OUTPUT);
  
  pinMode(enableMotor2,OUTPUT);
  pinMode(motor2Pin1,OUTPUT);
  pinMode(motor2Pin2,OUTPUT);

  rotateMotor(0,0); // Stop motors initially
}


// Function Name: setupMPU
// Input: None
// Output: None
// Logic: Initializes the MPU6050 sensor and configures its offsets and DMP.
// Example Call: setupMPU();
void setupMPU()
{
  // join I2C bus (I2Cdev library doesn't do this automatically)
  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
      Wire.begin();
      Wire.setClock(400000); // 400kHz I2C clock.
  #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
      Fastwire::setup(400, true);
  #endif
  
  mpu.initialize();
  devStatus = mpu.dmpInitialize();

  // Set MPU6050 offsets
  // mpu.setXAccelOffset(-4556); 
  // mpu.setYAccelOffset(-3169); 
  // mpu.setZAccelOffset(688);   
  // mpu.setXGyroOffset(116);
  // mpu.setYGyroOffset(8);
  // mpu.setZGyroOffset(-2);  
  
  mpu.setXAccelOffset(0); 
  mpu.setYAccelOffset(0); 
  mpu.setZAccelOffset(0);   
  mpu.setXGyroOffset(0);
  mpu.setYGyroOffset(0);
  mpu.setZGyroOffset(0);  
  if (devStatus == 0) 
  {
      // turn on the DMP, now that it's ready
      mpu.setDMPEnabled(true);
      mpuIntStatus = mpu.getIntStatus();
      dmpReady = true;
      // get expected DMP packet size for later comparison
      packetSize = mpu.dmpGetFIFOPacketSize();
  } 
  else 
  {
      // ERROR!
  }
}

// Function Name: setup
// Input: None
// Output: None
// Logic: Initializes motors, MPU6050, PID controllers, servos, and encoders.
// Example Call: setup();
void setup()
{
  //This is to set up motors
  setupMotors();   
  
  //This is to set up MPU6050 sensor
  setupMPU();
  
  //This is to set up PID 
  setupPID();

  // Servo setup
  servo1.attach(11); //hand       // Attach servo 1 to pin 11
  servo2.attach(13); // shoulder  // Attach servo 2 to pin 13
  servo1.write(servo1angle);
  servo2.write(servo2angle);

  // Encoder Interrupt Setup
  pinMode(encodPinAL, INPUT_PULLUP);
  pinMode(encodPinBL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encodPinBL), mot_rencoder_left, RISING);

  pinMode(encodPinAR, INPUT_PULLUP);
  pinMode(encodPinBR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encodPinBR), mot_rencoder_right, RISING);

  Serial.begin(9600); // Initialize serial communication

}

unsigned long previousMillis = 0;  // Stores the last time the code ran
const unsigned long interval = 1; // Interval in milliseconds, for computing setpoint

// Function Name: loop
// Input: None
// Output: None
// Logic: Main control loop that reads MPU6050 data, computes PID outputs, and controls motors.
// Example Call: Automatically called by Arduino framework.
void loop()
{
  // if programming failed, don't try to do anything
  if (!dmpReady) return;  // Exit if MPU6050 is not ready

  // Read and process serial commands
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n'); // Read the command
    command.trim(); // Remove any leading/trailing whitespace
    processCommand(command);
  }

  // read a packet from FIFO data of MPU6050 . Get the Latest packet
  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) 
  {  
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    mpu.dmpGetGyro(&gy, fifoBuffer);

    yawGyroRate = gy.z;                    // Yaw rotation rate in degrees per second
    pitchGyroAngle = ypr[1] * 180/M_PI;   // Pitch angle in degrees
    
    calculateWheelMetrics();  // Calculate wheel speeds and angles
    unsigned long currentMillis = millis(); // Get the current time

    // Check if the time interval has passed
    if (currentMillis - previousMillis >= interval) {
        previousMillis = currentMillis;  // Update the last run time      
          setpointPID.Compute();
    }
    pitchPID.Compute();
    yawPID.Compute();

    // Control motors based on PID outputs
    rotateMotor(pitchPIDOutput+yawPIDOutput, pitchPIDOutput-yawPIDOutput);

    // This continuously reduces/increases servo1angle to grab or release the box, when target is set, in processCommand
    if(servo1angle > servo1target) {
      servo1angle -= 1;
    }
    else if(servo1angle < servo1target) {
      servo1angle += 1;
    }
    servo1.write(servo1angle);
  }
}

// Function Name: processCommand
// Input: command - The command received via bluetooth
// Output: None
// Logic: Processes commands to adjust setpoints, servo angles, beep, and move the bot.
// Example Call: processCommand("K1");
void processCommand(String command) {
  char parameter = command.charAt(0); // First character indicates the parameter to control
  int value = command.substring(1).toInt(); //(in some cases) Second character indicates the value of parameter

  switch(parameter) {
    case 'M': //up
      servo2angle -= 10; // Decrease servo 1 angle
      servo2.write(servo2angle);
      break;
    case 'N': //down
      servo2angle += 10; // Increase servo 1 angle
      servo2.write(servo2angle);
      break;
    case 'X': // grab
      servo1target = 110; 
      break;
    case 'Y': // release
      servo1target = 15;
      break;
    case 'J':
      if (value == 0){
        tone(12, 1500); // Play a tone
      }
      else{
        noTone(12); // Stop the tone
      }
      break;
    case 'S': // stop the bot (linear and angular motion both)
      setpointWheelDotAvg = 0; // linear speed set to zero
      setpointYawRate = 0; // yaw rate (angular speed) set to zero
      break;
    case 'K': // parameter to set level of bot speed
      //At first stop the bot
      setpointWheelDotAvg = 0;
      setpointYawRate = 0;
      if(value == 0) {
        command_vel = 1; // target speed of bot set to 1
      }
      else if(value == 1) {
        command_vel = 2;
      }
      else if(value == 2) {
        command_vel = 3;
      }
      else if(value == 3) {
        command_vel = 4;
      }
      else if(value == 4) {
        command_vel = 5;
      }
      else if(value == 5) {
        command_vel = 6;
      }
    case 'F': // Move Forward 
      setpointWheelDotAvg = command_vel; // target speed of bot is applied
      setpointYawRate = 0;
      break;
    case 'B': // Move Backward
      setpointWheelDotAvg = -command_vel;// target speed of bot is applied
      setpointYawRate = 0;
      break;
    case 'R': // Turn Right
      setpointWheelDotAvg = 0;
      setpointYawRate = -10;
      break;
    case 'L': // Turn Left
      setpointWheelDotAvg = 0;
      setpointYawRate = 10;
      break;
    case 'E': // Move Forward while turning Right
      setpointWheelDotAvg = command_vel;
      setpointYawRate = -10;
      break;
    case 'C': // Move Backward while turning Right
      setpointWheelDotAvg = -command_vel;
      setpointYawRate = -10;
      break;
    case 'Z': // Move Backward while turning Left
      setpointWheelDotAvg = -command_vel;
      setpointYawRate = 10;
      break;
    case 'Q': // Move Forward while turning Left
      setpointWheelDotAvg = command_vel;
      setpointYawRate = 10;
      break;
    default: // By Default stop, the bot, where it is
      setpointWheelDotAvg = 0;
      setpointYawRate = 0;
      break;
  }
}


// Function: rotateMotor
// Input: Left motor speed, Right motor speed
// Output: None
// Logic: Controls the motor speeds and direction based on input values.
// Example Call: rotateMotor(167, 168)
void rotateMotor(int speed1, int speed2)
{
  // Left Motor Direction Control
  if (speed1 < 0)
  {
    digitalWrite(motor1Pin1,LOW);
    digitalWrite(motor1Pin2,HIGH);    
  }
  else if (speed1 >= 0)
  {
    digitalWrite(motor1Pin1,HIGH);
    digitalWrite(motor1Pin2,LOW);      
  }

  // Right Motor Direction Control
  if (speed2 > 0)
  {
    digitalWrite(motor2Pin1,LOW);
    digitalWrite(motor2Pin2,HIGH);    
  }
  else if (speed2 <= 0)
  {
    digitalWrite(motor2Pin1,HIGH);
    digitalWrite(motor2Pin2,LOW);      
  }


  // Constraining speed to its limits i.e from 30 to 255
  // MIN_ABSOLUTE_SPEED is added to overcome Motor Deadzone
  speed1 = abs(speed1) + MIN_ABSOLUTE_SPEED;
  speed2 = abs(speed2) + MIN_ABSOLUTE_SPEED;

  speed1 = constrain(speed1, MIN_ABSOLUTE_SPEED, 255);
  speed2 = constrain(speed2, MIN_ABSOLUTE_SPEED, 255);

  // Setting Motor Speed  
  analogWrite(enableMotor1,speed1);
  analogWrite(enableMotor2,speed2);    
}

// ISR for Left Encoder
// Function: mot_rencoder_left
// Input: None
// Output: None
// Logic: Updates the left wheel pulse count based on encoder signals.
void mot_rencoder_left() {
  if (digitalRead(encodPinBL) > digitalRead(encodPinAL)) wheel_pulse_count_left++;
  else wheel_pulse_count_left--;
}

// ISR for Right Encoder
// Function: mot_rencoder_right
// Input: None
// Output: None
// Logic: Updates the right wheel pulse count based on encoder signals.
void mot_rencoder_right() {
  if (digitalRead(encodPinBR) > digitalRead(encodPinAR)) wheel_pulse_count_right--;
  else wheel_pulse_count_right++;
}


// Function: calculateWheelMetrics
// Input: None
// Output: None
// Logic: Computes the angular speed of the left and right wheels based on encoder pulses.
// Example Call: calculateWheelMetrics()
void calculateWheelMetrics() {
  wheel_angle_left = wheel_pulse_count_left * (360.0 / pulses_per_revolution);   //wheel angle is calculated from pulse_coutn
  wheel_angle_right = wheel_pulse_count_right * (360.0 / pulses_per_revolution);

  // wheel_dot = (change in angle) per unit time, we have assumed time to be constant
  wheel_dot_left = (wheel_angle_left - wheel_angle_old_left); 
  wheel_dot_right = (wheel_angle_right - wheel_angle_old_right); 

  wheel_dot_avg = wheel_dot_left + wheel_dot_right;

  wheel_angle_old_left = wheel_angle_left;
  wheel_angle_old_right = wheel_angle_right;
}