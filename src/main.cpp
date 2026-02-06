/*
 * main.cpp
 * Autonomous navigation with MPC
 */

#include <GL/glut.h>
#include <iostream>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <vector>

#include "SystemModel.h"
#include "DiffDriveModel.h"
#include "MPCController.h"
#include "Robot.h"
#include "Visualization.h"

// Global constants
constexpr double WORLD_X_MIN = -5.0;
constexpr double WORLD_X_MAX = 5.0;
constexpr double WORLD_Y_MIN = -5.0;
constexpr double WORLD_Y_MAX = 5.0;

// Global objects
std::unique_ptr<Robot> robot;
std::shared_ptr<DiffDriveModel> drive_model;
std::unique_ptr<MPCController> mpc;

// Target
double target_x = 2.0;
double target_y = 1.0;
const double target_radius = 0.15;
const double target_threshold = 0.2;

// Trajectory history
std::vector<Pose> trajectory;
const size_t max_trajectory_points = 500;

// Control mode
bool autonomous_mode = true;
bool show_prediction = true;

// Statistics
int targets_reached = 0;
double total_distance = 0.0;

// Utility functions
double randomInRange(double min, double max) {
    return min + (max - min) * (double(rand()) / RAND_MAX);
}


double computeDistance(double x1, double y1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    return std::sqrt(dx * dx + dy * dy);
}

bool isNearTarget(const Pose& pose) {
    return computeDistance(pose.x, pose.y, target_x, target_y) < target_threshold;
}

void generateNewTarget() {
    target_x = randomInRange(WORLD_X_MIN + 0.5, WORLD_X_MAX - 0.5);
    target_y = randomInRange(WORLD_Y_MIN + 0.5, WORLD_Y_MAX - 0.5);

}

// Prediction visualization helper
std::vector<std::vector<double>> getPredictedTrajectory(
    const std::vector<double>& state,
    const std::vector<double>& control,
    int steps) {
    
    std::vector<std::vector<double>> predicted;
    std::vector<double> current_state = state;
    
    for (int i = 0; i < steps; i++) {
        current_state = drive_model->dynamics(current_state, control, 0.05);
        predicted.push_back(current_state);
    }
    
    return predicted;
}

// OpenGL display function
void display() {
    glClear(GL_COLOR_BUFFER_BIT);
    
    // Draw grid
    Visualization::drawGrid(1.0);
    
    // Draw trajectory
    if (trajectory.size() > 1) {
        Visualization::drawTrajectory(trajectory);
    }
    
    // Get current state
    Pose pose = robot->getPose();
    double v_left, v_right;
    robot->getWheelSpeeds(v_left, v_right);
    
    // Draw prediction if enabled
    if (show_prediction && autonomous_mode) {
        std::vector<double> state = robot->getState();
        std::vector<double> control = {v_left, v_right};
        auto predicted = getPredictedTrajectory(state, control, 15);
        Visualization::drawPrediction(predicted);
    }
    
    // Draw target
    bool reached = isNearTarget(pose);
    Visualization::drawTarget(target_x, target_y, target_radius, reached);
    
    // Draw robot
    Visualization::drawRobot(pose);
    
    // Draw info panel
    double distance = computeDistance(pose.x, pose.y, target_x, target_y);
    Visualization::drawInfo(pose, target_x, target_y, v_left, v_right, distance);
    
    glutSwapBuffers();
}

// Timer callback for control loop
void timer(int) {
    static bool was_near_target = false;
    
    if (autonomous_mode) {
        // Get current state
        std::vector<double> current_state = robot->getState();
        std::vector<double> target_pos = {target_x, target_y};
        
        // Compute optimal control with MPC
        std::vector<double> control = mpc->compute_control(current_state, target_pos);
        
        // Apply control to robot
        robot->update(control[0], control[1]);
        
        // Add to trajectory
        trajectory.push_back(robot->getPose());
        if (trajectory.size() > max_trajectory_points) {
            trajectory.erase(trajectory.begin());
        }
        
        // Check if reached target
        bool near_target = isNearTarget(robot->getPose());
        
        if (near_target && !was_near_target) {
            targets_reached++;
            std::cout << "\n✓ TARGET REACHED! (Total: " << targets_reached << ")" << std::endl;
            
            Pose current = robot->getPose();
            std::cout << "  Final position: (" << current.x << ", " << current.y << ")" << std::endl;
            std::cout << "  Final heading: " << current.theta * 180.0 / M_PI << "°" << std::endl;
            
            // Generate new target
            generateNewTarget();
            trajectory.clear();
        }
        
        was_near_target = near_target;
    }
    
    glutPostRedisplay();
    // 0.05 20 hz
    // 0.01 100 hz

    glutTimerFunc(100, timer, 0);  // 20 Hz control loop
}

// Keyboard callback
void keyboard(unsigned char key, int x, int y) {
    switch (key) {
        case 'a':
        case 'A':
            autonomous_mode = !autonomous_mode;
            std::cout << "\nAutonomous mode: " << (autonomous_mode ? "ON" : "OFF") << std::endl;
            if (!autonomous_mode) {
                robot->setWheelSpeeds(0.0, 0.0);
            }
            break;
            
        case 'p':
        case 'P':
            show_prediction = !show_prediction;
            std::cout << "Prediction display: " << (show_prediction ? "ON" : "OFF") << std::endl;
            break;
            
        case 'n':
        case 'N':
            generateNewTarget();
            trajectory.clear();
            break;
            
        case 'r':
        case 'R':
            robot->reset(0.0, 0.0, 0.0);
            trajectory.clear();
            targets_reached = 0;
            std::cout << "\n=== RESET ===" << std::endl;
            generateNewTarget();
            break;
            
        case 's':
        case 'S':
            robot->setWheelSpeeds(0.0, 0.0);
            std::cout << "Robot stopped" << std::endl;
            break;
            
        case 'q':
        case 'Q':
        case 27:  // ESC
            std::cout << "\n=== STATISTICS ===" << std::endl;
            std::cout << "Targets reached: " << targets_reached << std::endl;
            std::cout << "Exiting..." << std::endl;
            exit(0);
            break;
    }
}

// Print instructions
void printInstructions() {
    std::cout << "\n";
    std::cout << "╔════════════════════════════════════════════════════════════╗\n";
    std::cout << "║     MPC AUTONOMOUS NAVIGATION - DIFFERENTIAL DRIVE         ║\n";
    std::cout << "╚════════════════════════════════════════════════════════════╝\n";
    std::cout << "\n";
    std::cout << "CONTROLS:\n";
    std::cout << "  A - Toggle autonomous mode ON/OFF\n";
    std::cout << "  P - Toggle prediction display\n";
    std::cout << "  N - Generate new random target\n";
    std::cout << "  R - Reset robot to origin\n";
    std::cout << "  S - Stop robot\n";
    std::cout << "  Q/ESC - Quit\n";
    std::cout << "\n";
    std::cout << "STATUS:\n";
    std::cout << "  Autonomous mode: " << (autonomous_mode ? "ON" : "OFF") << "\n";
    std::cout << "  Initial target: (" << target_x << ", " << target_y << ")\n";
    std::cout << "\n";
    std::cout << "Starting simulation...\n";
    std::cout << "════════════════════════════════════════════════════════════\n\n";
}

// Initialize everything
void initialize() {
    // Create robot
    robot = std::make_unique<Robot>(0.35, 0.05);
    
    // Create differential drive model
    drive_model = std::make_shared<DiffDriveModel>(0.35, 2.0);
    
    // Create MPC controller
    mpc = std::make_unique<MPCController>(drive_model, 0.05, 15);
    
    // Tune MPC weights
    // Q_pos: position tracking (higher = more aggressive)
    // Q_heading: heading alignment (higher = point more directly at target)
    // R: control smoothness (higher = smoother motion)
    // mpc->set_weights(100.0, 20.0, 0.5);
    
    std::cout << "\n=== INITIALIZATION COMPLETE ===" << std::endl;
}

// Main function
int main(int argc, char** argv) {
    // Seed random number generator
    srand(time(nullptr));
    
    // Initialize
    initialize();
    
    // Print instructions
    printInstructions();
    
    // Initialize GLUT
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(800, 800);
    glutCreateWindow("MPC Autonomous Navigation - Differential Drive");
    
    // Set up OpenGL
    glClearColor(1.0, 1.0, 1.0, 1.0);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluOrtho2D(WORLD_X_MIN, WORLD_X_MAX, WORLD_Y_MIN, WORLD_Y_MAX);
    glMatrixMode(GL_MODELVIEW);
    
    // Register callbacks
    glutDisplayFunc(display);
    glutTimerFunc(50, timer, 0);
    glutKeyboardFunc(keyboard);
    
    // Start main loop
    glutMainLoop();
    
    return 0;
}
