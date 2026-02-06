/*
 * DiffDriveModel.cpp
 * Implementation of differential drive robot dynamics
 */

#include "DiffDriveModel.h"
#include <iostream>

DiffDriveModel::DiffDriveModel(double wheelbase, double max_speed, double radius)
    : L(wheelbase), v_max(max_speed), wheel_radius(radius)
{
    std::cout << "DiffDriveModel initialized:" << std::endl;
    std::cout << "  Wheelbase: " << L << " m" << std::endl;
    std::cout << "  Max wheel speed: " << v_max << " m/s" << std::endl;
}

int DiffDriveModel::get_state_size() const
{
    return 3; // [x, y, theta]
}

int DiffDriveModel::get_control_size() const
{
    return 2; // [v_left, v_right, v_linear, v_angular]
}

std::vector<double> DiffDriveModel::dynamics(const std::vector<double> &state,
                                             const std::vector<double> &control,
                                             double dt)
{
    /*
     * Differential drive kinematics:
     * v = (v_left + v_right) / 2
     * w = (v_right - v_left) / L
     *
     * x_dot = v * cos(theta)
     * y_dot = v * sin(theta)
     * theta_dot = w
     */

    double x = state[0];
    double y = state[1];
    double theta = state[2];

    double v_left = control[0];
    double v_right = control[1];

    // Calculate robot velocities
    double v = (v_left + v_right) / 2.0;
    double w = (v_right - v_left) / L;

    double v_linear = v;
    double v_angular = w;

    // Update state
    double x_next = x + v * std::cos(theta) * dt;
    double y_next = y + v * std::sin(theta) * dt;
    double theta_next = theta + w * dt;

    // Normalize theta to [-pi, pi]
    while (theta_next > M_PI)
        theta_next -= 2 * M_PI;
    while (theta_next < -M_PI)
        theta_next += 2 * M_PI;

    return std::vector<double>{x_next, y_next, theta_next};
}

void DiffDriveModel::get_control_bounds(std::vector<double> &u_min,
                                        std::vector<double> &u_max) const
{
    // Wheel speed limits [m/s]
    u_min = std::vector<double>{-v_max, -v_max};
    u_max = std::vector<double>{v_max, v_max};

    
}

void DiffDriveModel::get_state_bounds(std::vector<double> &x_min,
                                      std::vector<double> &x_max) const
{
    // State bounds: [x, y, theta]
    x_min = std::vector<double>{-10.0, -10.0, -M_PI};
    x_max = std::vector<double>{10.0, 10.0, M_PI};
}

void DiffDriveModel::cmdVelToWheels(double v, double w,
                                    double &v_left, double &v_right) const
{
    v_left = v - (w * L / 2.0);
    v_right = v + (w * L / 2.0);
}

void DiffDriveModel::wheelsToCmdVel(double v_left, double v_right,
                                    double &v, double &w) const
{
    v = (v_left + v_right) / 2.0;
    w = (v_right - v_left) / L;
}
