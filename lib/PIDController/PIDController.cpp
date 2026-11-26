#include "PIDController.h"

PIDController::PIDController(float kp, float ki, float kd)
    : kp(kp), ki(ki), kd(kd),
    errorOld(0.0f), errorArea(0.0f)
{
}

float PIDController::calculate(float target, float actual, float dt)
{
    float error = target - actual;

    float errorSlope = (error - errorOld) / dt;

    errorArea += error * dt;

    float output = kp*error + ki*errorArea + kd*errorSlope;

    errorOld = error;

    return output;
}

void PIDController::reset()
{
    errorOld  = 0.0f;
    errorArea = 0.0f;
}