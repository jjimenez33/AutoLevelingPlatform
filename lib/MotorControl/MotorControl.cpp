#include "MotorControl.h"

float smoothMove(float current, float target, float maxStep) 
{
    if (target > current + maxStep) return current + maxStep;
    if (target < current - maxStep) return current - maxStep;
    return target;
}