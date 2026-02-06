/*
 * Visualization.h
 * OpenGL visualization for robot navigation
 */

#ifndef VISUALIZATION_H
#define VISUALIZATION_H

#include "Robot.h"
#include <vector>

class Visualization {
public:
    static void drawRobot(const Pose& pose, double radius = 0.2);
    static void drawTarget(double x, double y, double radius = 0.1, bool reached = false);
    static void drawTrajectory(const std::vector<Pose>& trajectory);
    static void drawPrediction(const std::vector<std::vector<double>>& predicted_states);
    static void drawGrid(double step = 1.0);
    static void drawInfo(const Pose& pose, double target_x, double target_y, 
                        double v_left, double v_right, double distance);
};

#endif // VISUALIZATION_H
