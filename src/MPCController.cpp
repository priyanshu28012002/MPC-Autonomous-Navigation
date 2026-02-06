/*
 * MPCController.cpp
 * Implementation of MPC controller for navigation
 */

#include "MPCController.h"
#include <iostream>
#include <cmath>
#include <limits>
#include <algorithm>

MPCController::MPCController(std::shared_ptr<SystemModel> system_model,
                             double timestep,
                             int horizon)
    : model(system_model), dt(timestep), N(horizon), last_cost(0.0) {
    
    // Default weights
    Q_pos = 100.0;
    Q_heading = 100.0;
    R = 0.5;
    
    // Get system properties
    n_states = model->get_state_size();
    n_controls = model->get_control_size();
    model->get_control_bounds(u_min, u_max);
    model->get_state_bounds(x_min, x_max);
    
    // Control sampling
    n_samples = 50;  // Per dimension
    
    std::cout << "MPCController initialized:" << std::endl;
    std::cout << "  States: " << n_states << std::endl;
    std::cout << "  Controls: " << n_controls << std::endl;
    std::cout << "  Horizon: " << N << " steps (" << N*dt << "s)" << std::endl;
}

void MPCController::set_weights(double Q_position, double Q_head, double R_control) {
    Q_pos = Q_position;
    Q_heading = Q_head;
    R = R_control;
    std::cout << "MPC weights: Q_pos=" << Q_pos 
              << ", Q_heading=" << Q_heading 
              << ", R=" << R << std::endl;
}

std::vector<double> MPCController::compute_control(
    const std::vector<double>& current_state,
    const std::vector<double>& target_position) {
    
    // Generate control candidates
    std::vector<std::vector<double>> candidates = generate_control_candidates();
    
    std::vector<double> best_control(n_controls, 0.0);
    double best_cost = std::numeric_limits<double>::infinity();
    
    // Evaluate each control candidate
    for (const auto& control : candidates) {
        double cost = evaluate_control(current_state, target_position, control);
        
        if (cost < best_cost) {
            best_cost = cost;
            best_control = control;
        }
    }
    
    last_cost = best_cost;
    return best_control;
}

std::vector<std::vector<double>> MPCController::generate_control_candidates() {
    std::vector<std::vector<double>> candidates;
    
    if (n_controls == 2) {
        // 2D control: grid sampling for differential drive
        // [v_left, v_right]
        
        for (int i = 0; i < n_samples; i++) {
            double v_left = u_min[0] + (u_max[0] - u_min[0]) * i / (n_samples - 1);
            for (int j = 0; j < n_samples; j++) {
                double v_right = u_min[1] + (u_max[1] - u_min[1]) * j / (n_samples - 1);
                candidates.push_back(std::vector<double>{v_left, v_right});
            }
        }
    }
    
    return candidates;
}

double MPCController::evaluate_control(
    const std::vector<double>& initial_state,
    const std::vector<double>& target_pos,
    const std::vector<double>& control) {
    
    double total_cost = 0.0;
    std::vector<double> state = initial_state;
    
    double target_x = target_pos[0];
    double target_y = target_pos[1];
    
    // Simulate forward for N steps
    for (int step = 0; step < N; step++) {
        // Predict next state
        state = model->dynamics(state, control, dt);
        
        double x = state[0];
        double y = state[1];
        double theta = state[2];
        
        // Position error
        double dist_to_target = compute_distance(x, y, target_x, target_y);
        double position_cost = Q_pos * dist_to_target * dist_to_target;
        
        // Heading error (point towards target)
        double desired_heading = std::atan2(target_y - y, target_x - x);
        double heading_error = normalize_angle(desired_heading - theta);
        double heading_cost = Q_heading * heading_error * heading_error;
        
        // Control effort
        double control_cost = 0.0;
        for (int i = 0; i < n_controls; i++) {
            control_cost += R * control[i] * control[i];
        }
        
        // Constraint penalties
        double constraint_penalty = compute_constraint_penalty(state, control);
        
        // Total step cost
        double step_cost = position_cost + heading_cost + control_cost + constraint_penalty;
        total_cost += step_cost;
        
        // Early termination if close to target
        if (dist_to_target < 0.1) {
            break;
        }
    }
    
    return total_cost;
}

double MPCController::compute_constraint_penalty(
    const std::vector<double>& state,
    const std::vector<double>& control) {
    
    double penalty = 0.0;
    
    // State constraints
    for (int i = 0; i < n_states; i++) {
        if (state[i] < x_min[i]) {
            double violation = x_min[i] - state[i];
            penalty += 1000.0 * violation * violation;
        }
        if (state[i] > x_max[i]) {
            double violation = state[i] - x_max[i];
            penalty += 1000.0 * violation * violation;
        }
    }
    
    // Control constraints
    for (int i = 0; i < n_controls; i++) {
        if (control[i] < u_min[i]) {
            double violation = u_min[i] - control[i];
            penalty += 1000.0 * violation * violation;
        }
        if (control[i] > u_max[i]) {
            double violation = control[i] - u_max[i];
            penalty += 1000.0 * violation * violation;
        }
    }
    
    return penalty;
}

double MPCController::compute_distance(double x1, double y1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    return std::sqrt(dx * dx + dy * dy);
}

double MPCController::normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2 * M_PI;
    while (angle < -M_PI) angle += 2 * M_PI;
    return angle;
}
