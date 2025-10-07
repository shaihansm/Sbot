v#ifndef SBOT_CONTROLLER_H
#define SBOT_CONTROLLER_H

#include <mujoco/mujoco.h>
#include <cmath>
#include <iostream>
#include <vector>

class SBotController {
private:
    mjModel* m;
    mjData* d;
    
    // Control parameters
    double phase;
    double frequency;
    double amplitude;
    
    // Target tracking
    double target_distance;
    double target_angle;  // For turning
    double initial_x_pos;
    double initial_y_pos;
    double initial_quat[4];  // Store initial orientation
    bool movement_started;
    bool target_reached;
    
    // Movement mode
    enum MovementMode {
        STOPPED,
        STRAIGHT,
        TURN_LEFT,
        TURN_RIGHT
    };
    MovementMode current_mode;
    
    // Joint indices
    static constexpr int LEFT_YAW_IDX = 0;
    static constexpr int LEFT_PITCH_IDX = 1;
    static constexpr int LEFT_ROLL_IDX = 2;
    static constexpr int RIGHT_YAW_IDX = 3;
    static constexpr int RIGHT_PITCH_IDX = 4;
    static constexpr int RIGHT_ROLL_IDX = 5;
    
public:
    SBotController(mjModel* model, mjData* data) : 
        m(model), d(data), phase(0.0), frequency(1.5), amplitude(1.5),
        target_distance(0.0), target_angle(0.0), initial_x_pos(0.0), initial_y_pos(0.0),
        movement_started(false), target_reached(false), current_mode(STOPPED) {
        
        std::cout << "SBot Controller initialized" << std::endl;
        std::cout << "Expected actuator count: " << m->nu << std::endl;
        
        // Store initial orientation
        for (int i = 0; i < 4; i++) {
            initial_quat[i] = d->qpos[i+3];  // qpos[3-6] are orientation quaternion
        }
        
        // Verify we have the expected number of actuators
        if (m->nu != 6) {
            std::cout << "WARNING: Expected 6 actuators, found " << m->nu << std::endl;
        }
    }
    
    void setMovementTarget(double distance) {
        target_distance = distance;
        target_angle = 0.0;  // Straight movement
        initial_x_pos = d->qpos[0];  // Root body x position
        initial_y_pos = d->qpos[1];  // Root body y position
        
        // Store initial orientation
        for (int i = 0; i < 4; i++) {
            initial_quat[i] = d->qpos[i+3];
        }
        
        movement_started = true;
        target_reached = false;
        current_mode = STRAIGHT;
        phase = 0.0;
        
        std::cout << "Straight movement target set: " << distance << " meters" << std::endl;
        std::cout << "Starting position: " << initial_x_pos << ", " << initial_y_pos << std::endl;
    }
    
    void setTurnTarget(double angle_degrees) {
        target_angle = angle_degrees * M_PI / 180.0;  // Convert to radians
        target_distance = 0.0;  // Only turning, no forward movement
        
        // Store initial orientation
        for (int i = 0; i < 4; i++) {
            initial_quat[i] = d->qpos[i+3];
        }
        
        movement_started = true;
        target_reached = false;
        current_mode = (angle_degrees > 0) ? TURN_LEFT : TURN_RIGHT;
        phase = 0.0;
        
        std::cout << "Turn target set: " << angle_degrees << " degrees" << std::endl;
    }
    
    void setGaitParameters(double freq, double amp) {
        frequency = freq;
        amplitude = amp;
        std::cout << "Gait parameters: freq=" << freq << ", amp=" << amp << std::endl;
    }
    
    void update(double dt) {
        if (!movement_started || target_reached) {
            stopMovement();
            return;
        }
        
        // Check if target is reached based on current mode
        bool reached = false;
        
        switch (current_mode) {
            case STRAIGHT:
                reached = checkStraightTargetReached();
                break;
            case TURN_LEFT:
            case TURN_RIGHT:
                reached = checkTurnTargetReached();
                break;
            case STOPPED:
                return;
        }
        
        if (reached) {
            target_reached = true;
            std::cout << "Target reached!" << std::endl;
            stopMovement();
            return;
        }
        
        // Update phase for continuous rolling motion
        phase += 2.0 * M_PI * frequency * dt;
        if (phase > 2.0 * M_PI) {
            phase -= 2.0 * M_PI;
        }
        
        // Generate appropriate motion based on mode
        switch (current_mode) {
            case STRAIGHT:
                generateStraightMotion();
                break;
            case TURN_LEFT:
                generateTurnLeftMotion();
                break;
            case TURN_RIGHT:
                generateTurnRightMotion();
                break;
            case STOPPED:
                stopMovement();
                break;
        }
        
        // Print progress occasionally
        static int print_counter = 0;
        if (++print_counter % 500 == 0) {
            printProgress();
        }
    }
    
    bool checkStraightTargetReached() {
        double current_x = d->qpos[0];
        double current_y = d->qpos[1];
        double dx = current_x - initial_x_pos;
        double dy = current_y - initial_y_pos;
        double traveled_distance = sqrt(dx*dx + dy*dy);
        
        return traveled_distance >= target_distance;
    }
    
    bool checkTurnTargetReached() {
        // Calculate current angle from initial orientation
        // This is a simplified approach - for precise turning you might need more complex quaternion math
        double current_angle = getCurrentAngle();
        double angle_diff = fabs(current_angle - target_angle);
        
        return angle_diff < 0.1;  // Within 0.1 radians (~5.7 degrees)
    }
    
    double getCurrentAngle() const {
        // Simplified: use the yaw component of the orientation
        // For precise turning, you'd need proper quaternion to Euler conversion
        return atan2(2.0*(d->qpos[3]*d->qpos[4] + d->qpos[5]*d->qpos[6]), 
                    1.0 - 2.0*(d->qpos[4]*d->qpos[4] + d->qpos[5]*d->qpos[5]));
    }
    
    void generateStraightMotion() {
        // Safety check
        if (m->nu < 6) {
            std::cout << "Not enough actuators!" << std::endl;
            return;
        }
        
        // For straight motion: both arms roll forward
        double roll_speed = amplitude;
        
        // Left arm - rolling forward
        d->ctrl[LEFT_YAW_IDX] = 0.0;      // Keep yaw fixed
        d->ctrl[LEFT_PITCH_IDX] = 0.0;    // Keep pitch fixed
        d->ctrl[LEFT_ROLL_IDX] = roll_speed * sin(phase);  // Rolling motion
        
        // Right arm - rolling forward (same phase)
        d->ctrl[RIGHT_YAW_IDX] = 0.0;     // Keep yaw fixed
        d->ctrl[RIGHT_PITCH_IDX] = 0.0;   // Keep pitch fixed
        d->ctrl[RIGHT_ROLL_IDX] = roll_speed * sin(phase); // Rolling motion
    }
    
    void generateTurnLeftMotion() {
        // Safety check
        if (m->nu < 6) {
            std::cout << "Not enough actuators!" << std::endl;
            return;
        }
        
        // For turning left: only left arm rolls, right arm stops or rolls backward
        double roll_speed = amplitude;
        
        // Left arm - rolling forward (but slower or backward for sharper turn)
        d->ctrl[LEFT_YAW_IDX] = 0.0;
        d->ctrl[LEFT_PITCH_IDX] = 0.0;
        d->ctrl[LEFT_ROLL_IDX] = roll_speed * 0.3 * sin(phase);  // Reduced speed
        
        // Right arm - rolling forward (normal speed)
        d->ctrl[RIGHT_YAW_IDX] = 0.0;
        d->ctrl[RIGHT_PITCH_IDX] = 0.0;
        d->ctrl[RIGHT_ROLL_IDX] = roll_speed * sin(phase);  // Normal speed
    }
    
    void generateTurnRightMotion() {
        // Safety check
        if (m->nu < 6) {
            std::cout << "Not enough actuators!" << std::endl;
            return;
        }
        
        // For turning right: only right arm rolls, left arm stops or rolls backward
        double roll_speed = amplitude;
        
        // Left arm - rolling forward (normal speed)
        d->ctrl[LEFT_YAW_IDX] = 0.0;
        d->ctrl[LEFT_PITCH_IDX] = 0.0;
        d->ctrl[LEFT_ROLL_IDX] = roll_speed * sin(phase);  // Normal speed
        
        // Right arm - rolling forward (but slower or backward for sharper turn)
        d->ctrl[RIGHT_YAW_IDX] = 0.0;
        d->ctrl[RIGHT_PITCH_IDX] = 0.0;
        d->ctrl[RIGHT_ROLL_IDX] = roll_speed * 0.3 * sin(phase);  // Reduced speed
    }
    
    void stopMovement() {
        // Stop all actuators
        for (int i = 0; i < m->nu && i < 6; i++) {
            d->ctrl[i] = 0.0;
        }
        current_mode = STOPPED;
        movement_started = false;
    }
    
    void printProgress() {
        switch (current_mode) {
            case STRAIGHT: {
                double current_x = d->qpos[0];
                double current_y = d->qpos[1];
                double dx = current_x - initial_x_pos;
                double dy = current_y - initial_y_pos;
                double traveled_distance = sqrt(dx*dx + dy*dy);
                std::cout << "Straight progress: " << traveled_distance << "/" << target_distance 
                          << " meters (" << (traveled_distance/target_distance)*100 << "%)" << std::endl;
                break;
            }
            case TURN_LEFT:
            case TURN_RIGHT: {
                double current_angle = getCurrentAngle() * 180.0 / M_PI;
                double target_angle_deg = target_angle * 180.0 / M_PI;
                std::cout << "Turn progress: " << current_angle << "/" << target_angle_deg 
                          << " degrees" << std::endl;
                break;
            }
            case STOPPED:
                std::cout << "Robot stopped" << std::endl;
                break;
        }
    }
    
    // Preset gaits
    void setSlowGait() {
        setGaitParameters(1.0, 0.2);
    }
    
    void setNormalGait() {
        setGaitParameters(1.5, 0.3);
    }
    
    void setFastGait() {
        setGaitParameters(2.5, 0.4);
    }
    
    // New turning functions
    void turnLeft(double angle_degrees) {
        setTurnTarget(fabs(angle_degrees));
    }
    
    void turnRight(double angle_degrees) {
        setTurnTarget(-fabs(angle_degrees));
    }
    
    // Status functions
    bool isTargetReached() const { return target_reached; }
    MovementMode getCurrentMode() const { return current_mode; }
    
    double getDistanceTraveled() const { 
        if (!movement_started || current_mode != STRAIGHT) return 0.0;
        
        double current_x = d->qpos[0];
        double current_y = d->qpos[1];
        double dx = current_x - initial_x_pos;
        double dy = current_y - initial_y_pos;
        return sqrt(dx*dx + dy*dy);
    }
    
    double getAngleTurned() const {
        if (!movement_started || (current_mode != TURN_LEFT && current_mode != TURN_RIGHT)) 
            return 0.0;
        
        return getCurrentAngle() * 180.0 / M_PI;  // Return in degrees
    }
    
    // Test functions
    void testActuator(int index, double value) {
        if (index >= 0 && index < m->nu) {
            d->ctrl[index] = value;
            std::cout << "Set actuator " << index << " to " << value << std::endl;
        }
    }
    
    void printStatus() {
        std::cout << "Controller Status:" << std::endl;
        std::cout << "  Movement started: " << movement_started << std::endl;
        std::cout << "  Target reached: " << target_reached << std::endl;
        std::cout << "  Current mode: ";
        switch (current_mode) {
            case STOPPED: std::cout << "STOPPED"; break;
            case STRAIGHT: std::cout << "STRAIGHT"; break;
            case TURN_LEFT: std::cout << "TURN_LEFT"; break;
            case TURN_RIGHT: std::cout << "TURN_RIGHT"; break;
        }
        std::cout << std::endl;
        
        if (current_mode == STRAIGHT) {
            std::cout << "  Distance traveled: " << getDistanceTraveled() << std::endl;
        } else if (current_mode == TURN_LEFT || current_mode == TURN_RIGHT) {
            std::cout << "  Angle turned: " << getAngleTurned() << " degrees" << std::endl;
        }
        
        std::cout << "  Current controls: ";
        for (int i = 0; i < m->nu && i < 6; i++) {
            std::cout << d->ctrl[i] << " ";
        }
        std::cout << std::endl;
    }
};

#endif // SBOT_CONTROLLER_H