/*
 * Robot.h
 * Robot class for visualization and control integration
 */

#ifndef ROBOT_H
#define ROBOT_H

#include <vector>

struct Pose {
    double x, y, theta;
};

class Robot {
public:
    Robot(double wheelbase, double dt);
    
    void update(double v_left, double v_right);
    void reset(double x, double y, double theta);
    
    Pose getPose() const { return pose; }
    std::vector<double> getState() const;
    
    void setWheelSpeeds(double v_left, double v_right);
    void getWheelSpeeds(double& v_left, double& v_right) const;
    
private:
    Pose pose;
    double L;   // Wheelbase
    double dt;  // Time step
    double current_v_left;
    double current_v_right;
};

#endif // ROBOT_H
