/*
 * Visualization.cpp
 * OpenGL visualization implementation
 */

#include "Visualization.h"
#include <GL/glut.h>
#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>

void Visualization::drawRobot(const Pose& pose, double radius) {
    glPushMatrix();
    glTranslated(pose.x, pose.y, 0);
    glRotated(pose.theta * 180.0 / M_PI, 0, 0, 1);
    
    // Robot body (blue circle)
    glColor3f(0.2f, 0.6f, 1.0f);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(0, 0);
    for (int i = 0; i <= 360; i += 10) {
        double angle = i * M_PI / 180.0;
        glVertex2f(radius * std::cos(angle), radius * std::sin(angle));
    }
    glEnd();
    
    // Direction indicator (red line)
    glColor3f(1.0f, 0.0f, 0.0f);
    glLineWidth(3.0);
    glBegin(GL_LINES);
    glVertex2f(0, 0);
    glVertex2f(radius, 0);
    glEnd();
    glLineWidth(1.0);
    
    // Wheels (black rectangles)
    glColor3f(0.0f, 0.0f, 0.0f);
    double wheel_width = 0.05;
    double wheel_length = 0.15;
    double wheel_offset = radius * 0.6;
    
    // Left wheel
    glBegin(GL_QUADS);
    glVertex2f(-wheel_width/2, wheel_offset);
    glVertex2f(wheel_width/2, wheel_offset);
    glVertex2f(wheel_width/2, wheel_offset + wheel_length);
    glVertex2f(-wheel_width/2, wheel_offset + wheel_length);
    glEnd();
    
    // Right wheel
    glBegin(GL_QUADS);
    glVertex2f(-wheel_width/2, -wheel_offset);
    glVertex2f(wheel_width/2, -wheel_offset);
    glVertex2f(wheel_width/2, -wheel_offset - wheel_length);
    glVertex2f(-wheel_width/2, -wheel_offset - wheel_length);
    glEnd();
    
    glPopMatrix();
}

void Visualization::drawTarget(double x, double y, double radius, bool reached) {
    // Target circle
    if (reached) {
        glColor3f(0.0f, 0.8f, 0.0f); // Green when reached
    } else {
        glColor3f(1.0f, 0.0f, 0.0f); // Red when not reached
    }
    
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(x, y);
    for (int i = 0; i <= 360; i += 10) {
        double angle = i * M_PI / 180.0;
        glVertex2f(x + radius * std::cos(angle), 
                   y + radius * std::sin(angle));
    }
    glEnd();
    
    // Target cross
    glColor3f(1.0f, 1.0f, 1.0f);
    glLineWidth(2.0);
    glBegin(GL_LINES);
    glVertex2f(x - radius, y);
    glVertex2f(x + radius, y);
    glVertex2f(x, y - radius);
    glVertex2f(x, y + radius);
    glEnd();
    glLineWidth(1.0);
}

void Visualization::drawTrajectory(const std::vector<Pose>& trajectory) {
    if (trajectory.size() < 2) return;
    
    glColor3f(0.5f, 0.5f, 0.5f);
    glLineWidth(2.0);
    glBegin(GL_LINE_STRIP);
    for (const auto& pose : trajectory) {
        glVertex2f(pose.x, pose.y);
    }
    glEnd();
    glLineWidth(1.0);
}

void Visualization::drawPrediction(const std::vector<std::vector<double>>& predicted_states) {
    if (predicted_states.size() < 2) return;
    
    // Draw predicted path in yellow
    glColor4f(1.0f, 1.0f, 0.0f, 0.6f);
    glLineWidth(2.0);
    glBegin(GL_LINE_STRIP);
    for (const auto& state : predicted_states) {
        glVertex2f(state[0], state[1]);
    }
    glEnd();
    
    // Draw predicted positions as small circles
    for (const auto& state : predicted_states) {
        glBegin(GL_TRIANGLE_FAN);
        glVertex2f(state[0], state[1]);
        for (int i = 0; i <= 360; i += 30) {
            double angle = i * M_PI / 180.0;
            glVertex2f(state[0] + 0.05 * std::cos(angle),
                      state[1] + 0.05 * std::sin(angle));
        }
        glEnd();
    }
    glLineWidth(1.0);
}

void Visualization::drawGrid(double step) {
    glColor3f(0.9f, 0.9f, 0.9f);
    glLineWidth(1.0);
    
    glBegin(GL_LINES);
    for (double x = -10.0; x <= 10.0; x += step) {
        glVertex2f(x, -10.0);
        glVertex2f(x, 10.0);
    }
    for (double y = -10.0; y <= 10.0; y += step) {
        glVertex2f(-10.0, y);
        glVertex2f(10.0, y);
    }
    glEnd();
}

void Visualization::drawInfo(const Pose& pose, double target_x, double target_y,
                            double v_left, double v_right, double distance) {
    // Switch to 2D orthographic projection for text
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0, 800, 0, 800);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    
    // Background panel
    glColor4f(0.0f, 0.0f, 0.0f, 0.7f);
    glBegin(GL_QUADS);
    glVertex2f(10, 720);
    glVertex2f(350, 720);
    glVertex2f(350, 790);
    glVertex2f(10, 790);
    glEnd();
    
    // Text color
    glColor3f(1.0f, 1.0f, 1.0f);
    
    // Helper lambda for text rendering
    auto renderText = [](float x, float y, const std::string& text) {
        glRasterPos2f(x, y);
        for (char c : text) {
            glutBitmapCharacter(GLUT_BITMAP_9_BY_15, c);
        }
    };
    
    // Format and display information
    std::ostringstream oss;
    
    oss << std::fixed << std::setprecision(2);
    oss << "Pos: (" << pose.x << ", " << pose.y << ") theta: " << pose.theta;
    renderText(20, 770, oss.str());
    oss.str("");
    
    oss << "Target: (" << target_x << ", " << target_y << ") Dist: " << distance;
    renderText(20, 750, oss.str());
    oss.str("");
    
    oss << "Wheels: L=" << v_left << " R=" << v_right;


    renderText(20, 730, oss.str());
    
    // Restore projection
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
}
