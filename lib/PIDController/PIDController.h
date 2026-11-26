#pragma once

class PIDController {
    private:
        float kp;
        float ki;
        float kd;

        float errorOld;
        float errorArea;
    public:
        PIDController(float kp, float ki, float kd);

        float calculate(float target, float actual, float dt);
        void reset();
};