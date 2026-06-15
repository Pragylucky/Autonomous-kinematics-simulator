#pragma once
// =============================================================================
//  Visualizer.h  —  CLI Visualisation & Telemetry Dashboard
// =============================================================================

#include "RoboticArm.h"
#include <string>

class Visualizer
{
public:
    static constexpr const char* RESET   = "\033[0m";
    static constexpr const char* BOLD    = "\033[1m";
    static constexpr const char* CYAN    = "\033[36m";
    static constexpr const char* GREEN   = "\033[32m";
    static constexpr const char* YELLOW  = "\033[33m";
    static constexpr const char* MAGENTA = "\033[35m";
    static constexpr const char* RED     = "\033[31m";
    static constexpr const char* BLUE    = "\033[34m";
    static constexpr const char* DIM     = "\033[2m";

    bool showMatrices  = true;
    bool showASCIIArm  = true;
    bool colourEnabled = true;
    bool clearScreen   = false;

    void render(const RoboticArm& arm, std::size_t frameIndex = 0, double timestampSec = 0.0) const;
    void printBanner    (const std::string& armName)     const;
    void printJointTable(const RoboticArm& arm)          const;
    void printMatrixChain(const RoboticArm& arm)         const;
    void printEndEffector(const KinematicState& state)   const;
    void printASCIIArm  (const RoboticArm& arm)          const;
    void printSeparator (const std::string& ch, int width = 72) const;
    void printFooter    (std::size_t frame, double t)    const;

private:
    [[nodiscard]] std::string col(const char* code, const std::string& text) const;
    [[nodiscard]] std::string col(const char* code, double value, int w=9, int p=4) const;
};
