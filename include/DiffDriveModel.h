/*
 * DiffDriveModel.h
 * Differential drive robot model for MPC
 */

#ifndef DIFFDRIVE_MODEL_H
#define DIFFDRIVE_MODEL_H

#include "SystemModel.h"
#include <cmath>

class DiffDriveModel : public SystemModel {
private:
    double L;           // Wheelbase (distance between wheels)
    double v_max;       // Maximum wheel speed
    double wheel_radius;
    
public:
    DiffDriveModel(double wheelbase = 0.35, 
                   double max_speed = 2.0,
                   double radius = 0.05);
    
    ~DiffDriveModel() {}
    
    int get_state_size() const override;
    int get_control_size() const override;
    
    std::vector<double> dynamics(const std::vector<double>& state,
                                const std::vector<double>& control,
                                double dt) override;
    
    void get_control_bounds(std::vector<double>& u_min,
                           std::vector<double>& u_max) const override;
    
    void get_state_bounds(std::vector<double>& x_min,
                         std::vector<double>& x_max) const override;
    
    // Helper function: convert cmd_vel to wheel speeds
    void cmdVelToWheels(double v, double w, double& v_left, double& v_right) const;
    
    // Helper function: convert wheel speeds to cmd_vel
    void wheelsToCmdVel(double v_left, double v_right, double& v, double& w) const;
};

#endif // DIFFDRIVE_MODEL_H
