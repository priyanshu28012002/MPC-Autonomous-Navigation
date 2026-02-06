/*
 * MPCController.h
 * Model Predictive Controller for autonomous navigation
 */

#ifndef MPC_CONTROLLER_H
#define MPC_CONTROLLER_H

#include "SystemModel.h"
#include <memory>
#include <vector>

class MPCController {
private:
    std::shared_ptr<SystemModel> model;
    double dt;
    int N;  // Prediction horizon
    
    // Cost function weights
    double Q_pos;      // Position tracking weight
    double Q_heading;  // Heading alignment weight
    double R;          // Control effort weight
    
    // System properties
    int n_states;
    int n_controls;
    std::vector<double> u_min;
    std::vector<double> u_max;
    std::vector<double> x_min;
    std::vector<double> x_max;
    
    // Control sampling
    int n_samples;
    
    // Private methods
    std::vector<std::vector<double>> generate_control_candidates();
    
    double evaluate_control(const std::vector<double>& initial_state,
                           const std::vector<double>& target_pos,
                           const std::vector<double>& control);
    
    double compute_constraint_penalty(const std::vector<double>& state,
                                     const std::vector<double>& control);
    
    double compute_distance(double x1, double y1, double x2, double y2);
    double normalize_angle(double angle);
    
public:
    MPCController(std::shared_ptr<SystemModel> system_model,
                  double timestep,
                  int horizon = 10);
    
    ~MPCController() {}
    
    void set_weights(double Q_position, double Q_head, double R_control);
    
    std::vector<double> compute_control(const std::vector<double>& current_state,
                                       const std::vector<double>& target_position);
    
    // Get current cost for diagnostics
    double get_last_cost() const { return last_cost; }
    
private:
    double last_cost;
};

#endif // MPC_CONTROLLER_H
