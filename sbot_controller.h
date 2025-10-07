#ifndef SBOT_CONTROLLER_H
#define SBOT_CONTROLLER_H

#include <mujoco/mujoco.h>
#include <iostream>

class SBotController {
private:
    mjModel* m;
    mjData* d;

    // Actuator indices (not joint indices!)
    int left_wheel_act_idx;
    int right_wheel_act_idx;

public:
    SBotController(mjModel* model, mjData* data)
        : m(model), d(data) 
    {
        std::cout << "SBot Controller initialized" << std::endl;
        std::cout << "Number of actuators in model: " << m->nu << std::endl;

        // Assume the first two actuators in XML are the left and right wheels
        left_wheel_act_idx  = 1;
        right_wheel_act_idx = 4;

        if (m->nu < 2) {
            std::cerr << "Error: not enough actuators in model (expected at least 2)" << std::endl;
        }
    }

    // Drive straight
    void driveForward(double speed) {
        d->ctrl[left_wheel_act_idx]  = speed;
        d->ctrl[right_wheel_act_idx] = speed;
    }

    // Turn left (right wheel forward, left wheel backward)
    void turnLeft(double speed) {
        d->ctrl[left_wheel_act_idx]  = -speed;
        d->ctrl[right_wheel_act_idx] =  speed;
    }

    // Turn right (left wheel forward, right wheel backward)
    void turnRight(double speed) {
        d->ctrl[left_wheel_act_idx]  =  speed;
        d->ctrl[right_wheel_act_idx] = -speed;
    }

    // Stop
    void stop() {
        d->ctrl[left_wheel_act_idx]  = 0.0;
        d->ctrl[right_wheel_act_idx] = 0.0;
    }
};

#endif
