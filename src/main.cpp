#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <math.h>
#include <Servo.h>
#include "MotorControl.h"
#include "PIDController.h"


//// Define Servos ////////////////////////////////////////////////////////////////////////////////////////////////////
Servo pitchServo;
Servo rollServo;

//// Accelerometer ////////////////////////////////////////////////////////////////////////////////////////////////////
float rollM;
float pitchM;
float g = 9.807;

//// Define Quaternion [q0, q1, q2, q3] ///////////////////////////////////////////////////////////////////////////////
float q0, q1, q2, q3;

//// Roll & Pitch Targets and Servo States ///////////////////////////////////////////////////////////////////////////////////////////////////
float rollTarget = 0;     // Sets target to be 0 deg (stabilized)
float rollActual;         // Real Roll angle measured by IMU
float rollServoVal = 90;  // This sets the initial position of servo to 90 deg and is +/- by a # 

float pitchTarget = 0;      // Sets target to be 0 deg (stabilized)
float pitchActual;          // Real Roll angle measured by IMU
float pitchServoVal = 90;   // This sets the initial position of servo to 90 deg and is +/- by a # 

// PID Gains
float kp = 1.2f;
float ki = 0.0001f;
float kd = 0.01f;

// Two Controllers
PIDController rollPID(kp, ki, kd);
PIDController pitchPID(kp, ki, kd);

//// Update ////////////////////////////////////////////////////////////////////////////////////////////////////////////
unsigned long previousTime = 0;
const int loopInterval = 20;      // Loops every 20 ms = 50 Hz
unsigned long milliOld;
unsigned long milliNew;
const float dt = 0.02;

Adafruit_BNO055 myIMU = Adafruit_BNO055();

void setup() 
{
  Serial.begin(115200);
  myIMU.begin();
  delay(1000);

  myIMU.setExtCrystalUse(true);

  rollServo.attach(2);
  pitchServo.attach(3);

  rollServo.write(rollServoVal);
  pitchServo.write(pitchServoVal);

  delay(1000);

}

void loop() 
{
    unsigned long currentTime = millis();
    if (currentTime - previousTime >= loopInterval) {
        previousTime = currentTime;
     
        uint8_t system, gyro, accel, mg = 0;
        myIMU.getCalibration(&system, &gyro, &accel, &mg); 

        imu::Vector<3> acc = myIMU.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
        imu::Vector<3> gyr = myIMU.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
        imu::Vector<3> mag = myIMU.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);

        // Get pitch and roll from accelerometer
        pitchM  = atan2(-1*acc.x() / g,  sqrt(pow(acc.y(),2) + pow(acc.z(),2)) / g);
        rollM   = atan2(acc.y() / g, acc.z() / g);

        // Extract Quaternions from IMU //
        imu::Quaternion quat = myIMU.getQuat();
        q0 = quat.w();
        q1 = quat.x();
        q2 = quat.y();
        q3 = quat.z();

        // Calculate Roll and Pitch from Quaternion //
        rollActual = atan2(2 * (q0*q1 + q2*q3), 1 - 2 * (q1*q1 + q2*q2)) * 180/3.14;
        pitchActual = asin(2 * (q0*q2 - q3*q1)) * 180/3.14;

        // Deadband //
        if (abs(rollTarget - rollActual) < 0.1f) rollActual = rollTarget;
        if (abs(pitchTarget - pitchActual) < 0.1f) pitchActual = pitchTarget;

        // PID Controller //
        float rollCorrection = rollPID.calculate(rollTarget, rollActual, dt);
        float pitchCorrection = pitchPID.calculate(pitchTarget, pitchActual, dt);

        // Apply corrections to servos
        rollServoVal = smoothMove(rollServo.read(), 90 - rollCorrection, 2);
        rollServo.write(rollServoVal);
    
        pitchServoVal = smoothMove(pitchServo.read(), 90 + pitchCorrection, 2);
        pitchServo.write(pitchServoVal);

    }
}
