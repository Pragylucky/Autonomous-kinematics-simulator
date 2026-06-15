// =============================================================================
//  main.cpp  —  Autonomous Systems & Kinematics Simulator
//  Entry Point  |  3-DOF RRR Robotic Arm Demonstration
//
//  Build:
//    g++ -std=c++17 -O2 -o kinematics_sim \
//        src/main.cpp src/RoboticArm.cpp src/Visualizer.cpp
//
//  Run:
//    ./kinematics_sim              ← Interactive mode
//    ./kinematics_sim --stream     ← Streaming animation mode
//    ./kinematics_sim --demo       ← Single static demo frame
// =============================================================================

#include "../include/RoboticArm.h"
#include "../include/Visualizer.h"
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>
#include <thread>
#include <iomanip>
#include <algorithm>
#include <stdexcept>

// ── Utility: parse command-line flags ────────────────────────────────────────
static bool hasFlag(int argc, char** argv, const std::string& flag) {
    for (int i = 1; i < argc; ++i)
        if (std::string(argv[i]) == flag) return true;
    return false;
}

// ── Build the default 3-DOF RRR arm ─────────────────────────────────────────
//
//  Mimics a standard 3R planar manipulator with these DH parameters:
//
//  Joint   │  a     │  α   │  d   │  θ  (initial)
//  ────────┼────────┼──────┼──────┼────────────────
//  J1 Base │ 0.30m  │  0°  │ 0.15 │  30°
//  J2 Elbow│ 0.25m  │  0°  │ 0.0  │  45°
//  J3 Wrist│ 0.20m  │  0°  │ 0.0  │ -30°
//
static RoboticArm buildDefaultArm()
{
    RoboticArm arm("3-DOF RRR Manipulator");

    // DHLink(name, type, a[m], alpha[deg], d[m], theta[deg], min[deg], max[deg])
    arm.addLink(DHLink("Base-Shoulder", JointType::Revolute, 0.30, 0.0,  0.15,  30.0, -180.0, 180.0));
    arm.addLink(DHLink("Shoulder-Elbow", JointType::Revolute, 0.25, 0.0, 0.00,  45.0, -135.0, 135.0));
    arm.addLink(DHLink("Elbow-Wrist",   JointType::Revolute, 0.20, 0.0,  0.00, -30.0, -135.0, 135.0));

    return arm;
}

// ── Mode 1: Static demonstration ─────────────────────────────────────────────
static void runDemo()
{
    RoboticArm arm = buildDefaultArm();
    Visualizer  viz;

    arm.solve();
    viz.render(arm, 0, 0.0);

    std::cout << "  Static demo complete.\n\n";
}

// ── Mode 2: Streaming animation (sinusoidal joint sweep) ─────────────────────
static void runStreaming(int numFrames = 120, double dtMs = 80.0)
{
    RoboticArm arm = buildDefaultArm();
    Visualizer  viz;
    viz.clearScreen = true;   // Overwrite terminal each frame
    viz.showMatrices = false; // Hide matrices for streaming readability

    const double omega   = 0.8;  // Angular frequency [rad/s]
    const auto   tStart  = std::chrono::steady_clock::now();

    for (int frame = 0; frame < numFrames; ++frame) {
        const auto now = std::chrono::steady_clock::now();
        const double t = std::chrono::duration<double>(now - tStart).count();

        // Sinusoidal joint trajectories
        arm.setJointAngle(0, 60.0  * std::sin(omega * t));
        arm.setJointAngle(1, 45.0  * std::sin(omega * t + 0.5));
        arm.setJointAngle(2, 30.0  * std::cos(omega * t * 1.3));

        arm.solve();
        viz.render(arm, static_cast<std::size_t>(frame), t);

        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(dtMs)));
    }
}

// ── Mode 3: Interactive REPL ─────────────────────────────────────────────────
static void runInteractive()
{
    RoboticArm arm = buildDefaultArm();
    Visualizer  viz;

    // Solve initial pose
    arm.solve();
    viz.render(arm, 0, 0.0);

    std::cout << "  ╔══════════════════════════════════════════════════╗\n"
              << "  ║       INTERACTIVE CONTROL MODE                   ║\n"
              << "  ╠══════════════════════════════════════════════════╣\n"
              << "  ║  Commands:                                        ║\n"
              << "  ║    set <joint> <angle_deg>  — Set joint angle    ║\n"
              << "  ║    all <θ1> <θ2> <θ3>       — Set all joints    ║\n"
              << "  ║    reset                     — Home position     ║\n"
              << "  ║    info                      — Show DH table     ║\n"
              << "  ║    matrices on/off           — Toggle matrices   ║\n"
              << "  ║    ascii on/off              — Toggle ASCII arm  ║\n"
              << "  ║    quit / exit               — Exit simulator    ║\n"
              << "  ╚══════════════════════════════════════════════════╝\n\n";

    std::size_t frameIdx = 1;
    std::string line;

    while (true) {
        std::cout << "\033[36m  sim> \033[0m";
        if (!std::getline(std::cin, line)) break;

        // Trim leading whitespace
        auto first = line.find_first_not_of(" \t");
        if (first == std::string::npos) continue;
        line = line.substr(first);

        if (line == "quit" || line == "exit") {
            std::cout << "\n  Simulator shutdown.\n\n";
            break;
        }

        bool needSolve = false;

        try {
            if (line.substr(0, 3) == "set") {
                std::istringstream ss(line.substr(3));
                int    jointIdx; double angleDeg;
                ss >> jointIdx >> angleDeg;
                if (ss.fail() || jointIdx < 1 || jointIdx > (int)arm.dof())
                    throw std::invalid_argument("Usage: set <1.." + std::to_string(arm.dof()) + "> <angle>");
                arm.setJointAngle(static_cast<std::size_t>(jointIdx - 1), angleDeg);
                needSolve = true;
            }
            else if (line.substr(0, 3) == "all") {
                std::istringstream ss(line.substr(3));
                std::vector<double> angles;
                double v;
                while (ss >> v) angles.push_back(v);
                if (angles.size() != arm.dof())
                    throw std::invalid_argument("Provide exactly " + std::to_string(arm.dof()) + " angles");
                arm.setJointAngles(angles);
                needSolve = true;
            }
            else if (line == "reset") {
                arm.setJointAngles({30.0, 45.0, -30.0});
                needSolve = true;
            }
            else if (line == "info") {
                viz.printJointTable(arm);
            }
            else if (line.substr(0, 8) == "matrices") {
                std::string sub = line.substr(8);
                sub.erase(0, sub.find_first_not_of(' '));
                viz.showMatrices = (sub == "on");
                std::cout << "  Matrices display: " << (viz.showMatrices ? "ON" : "OFF") << "\n";
            }
            else if (line.substr(0, 5) == "ascii") {
                std::string sub = line.substr(5);
                sub.erase(0, sub.find_first_not_of(' '));
                viz.showASCIIArm = (sub == "on");
                std::cout << "  ASCII arm display: " << (viz.showASCIIArm ? "ON" : "OFF") << "\n";
            }
            else {
                std::cout << "  Unknown command. Type 'quit' to exit.\n";
            }
        }
        catch (const std::exception& e) {
            std::cout << "\033[31m  Error: " << e.what() << "\033[0m\n";
        }

        if (needSolve) {
            arm.solve();
            viz.render(arm, frameIdx++, static_cast<double>(frameIdx) * 0.1);
        }
    }
}

// ── Entry Point ───────────────────────────────────────────────────────────────

int main(int argc, char** argv)
{
    // Print header
    std::cout << "\n\033[1m\033[36m"
              << "  ╔══════════════════════════════════════════════════════════╗\n"
              << "  ║       AUTONOMOUS SYSTEMS & KINEMATICS SIMULATOR          ║\n"
              << "  ║       Rigid-Body FK Engine  │  C++17  │  DH Convention   ║\n"
              << "  ╚══════════════════════════════════════════════════════════╝\n"
              << "\033[0m\n";

    if (hasFlag(argc, argv, "--stream")) {
        std::cout << "  Starting streaming animation (120 frames)…\n\n";
        runStreaming(120, 80.0);
    }
    else if (hasFlag(argc, argv, "--demo")) {
        runDemo();
    }
    else {
        // Default: interactive REPL
        runInteractive();
    }

    return 0;
}
