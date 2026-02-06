/*
 * Robot.cpp
 * Robot implementation
 */

#include "Robot.h"
#include <cmath>

Robot::Robot(double wheelbase, double dt)
    : L(wheelbase), dt(dt), current_v_left(0.0), current_v_right(0.0) {
    pose = {0.0, 0.0, 0.0};
}

void Robot::update(double v_left, double v_right) {
    current_v_left = v_left;
    current_v_right = v_right;
    
    // Differential drive kinematics
    double v = (v_left + v_right) / 2.0;
    double w = (v_right - v_left) / L;
    
    pose.x += v * std::cos(pose.theta) * dt;
    pose.y += v * std::sin(pose.theta) * dt;
    pose.theta += w * dt;
    
    // Normalize theta
    while (pose.theta > M_PI) pose.theta -= 2 * M_PI;
    while (pose.theta < -M_PI) pose.theta += 2 * M_PI;
}

void Robot::reset(double x, double y, double theta) {
    pose.x = x;
    pose.y = y;
    pose.theta = theta;
    current_v_left = 0.0;
    current_v_right = 0.0;
}

std::vector<double> Robot::getState() const {
    return std::vector<double>{pose.x, pose.y, pose.theta};
}

void Robot::setWheelSpeeds(double v_left, double v_right) {
    current_v_left = v_left;
    current_v_right = v_right;
}

void Robot::getWheelSpeeds(double& v_left, double& v_right) const {
    v_left = current_v_left;
    v_right = current_v_right;
}
