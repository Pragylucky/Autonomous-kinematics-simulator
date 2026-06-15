// =============================================================================
//  Visualizer.cpp  —  CLI Telemetry Dashboard Implementation
// =============================================================================

#include "../include/Visualizer.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

// ── Colour helper ─────────────────────────────────────────────────────────────
std::string Visualizer::col(const char* code, const std::string& text) const {
    if (!colourEnabled) return text;
    return std::string(code) + text + RESET;
}

std::string Visualizer::col(const char* code, double value, int w, int p) const {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(p) << std::setw(w) << value;
    return col(code, oss.str());
}

// ── Separator ─────────────────────────────────────────────────────────────────
void Visualizer::printSeparator(const std::string& ch, int width) const {
    if (colourEnabled) std::cout << DIM;
    for (int i = 0; i < width; ++i) std::cout << ch;
    if (colourEnabled) std::cout << RESET;
    std::cout << "\n";
}

// ── Banner ────────────────────────────────────────────────────────────────────
void Visualizer::printBanner(const std::string& armName) const {
    printSeparator("=");
    std::cout << col(BOLD, col(CYAN, "  [*] AUTONOMOUS SYSTEMS & KINEMATICS SIMULATOR")) << "\n";
    std::cout << col(DIM,  "      Rigid-Body Forward Kinematics Engine  |  DH Convention\n");
    std::cout << "  " << col(YELLOW, " Robot : ") << col(BOLD, armName) << "\n";
    printSeparator("=");
}

// ── Joint parameter table ─────────────────────────────────────────────────────
void Visualizer::printJointTable(const RoboticArm& arm) const {
    std::cout << col(BOLD, col(GREEN, "\n  +-- JOINT-SPACE CONFIGURATION VECTOR\n"));
    std::cout << col(DIM,
        "  |   Joint           Type    a [m]    alpha[deg]   d [m]   theta[deg]\n"
        "  +------------------------------------------------------------------\n");

    for (std::size_t i = 0; i < arm.dof(); ++i) {
        const DHLink& lk = arm.link(i);
        std::cout << "  |   "
                  << std::left  << std::setw(16) << col(CYAN, lk.name)
                  << std::right
                  << (lk.type == JointType::Revolute ? " Rev    " : " Pri    ")
                  << col(YELLOW, lk.a,              7, 4) << "    "
                  << col(YELLOW, lk.alpha*RAD2DEG,  8, 3) << "      "
                  << col(YELLOW, lk.d,              7, 4) << "    "
                  << col(GREEN,  lk.angleDeg(),     8, 3)
                  << "\n";
    }
    std::cout << col(DIM, "  +------------------------------------------------------------------\n\n");
}

// ── Per-joint transformation matrices ─────────────────────────────────────────
void Visualizer::printMatrixChain(const RoboticArm& arm) const {
    if (!showMatrices) return;

    const auto& frames = arm.state().frameChain;
    std::cout << col(BOLD, col(MAGENTA, "  +-- HOMOGENEOUS TRANSFORMATION MATRICES  (Base Frame)\n"));

    for (std::size_t i = 0; i < frames.size(); ++i) {
        const Matrix4x4& T = frames[i];
        const std::string label = "\n  T_0_" + std::to_string(i+1)
                                + "  [" + arm.link(i).name + "]";
        std::cout << col(CYAN, label) << "\n";
        std::cout << col(DIM,  "  +-------------------------------------------+\n");

        for (int r = 0; r < 4; ++r) {
            std::ostringstream oss;
            oss << "  |  ";
            for (int c = 0; c < 4; ++c) {
                const double val = T.m[r][c];
                if (colourEnabled) {
                    if (c < 3 && r < 3)
                        oss << col(YELLOW, val, 9, 4) << "  ";
                    else if (c == 3 && r < 3)
                        oss << col(GREEN,  val, 9, 4) << "  ";
                    else
                        oss << col(DIM,    val, 9, 4) << "  ";
                } else {
                    oss << std::fixed << std::setprecision(4) << std::setw(9) << val << "  ";
                }
            }
            oss << " |\n";
            std::cout << oss.str();
        }
        std::cout << col(DIM, "  +-------------------------------------------+\n");

        const Vector3 pos = T.translation();
        std::cout << "     " << col(DIM, "Position : ")
                  << col(GREEN, "x=") << col(YELLOW, pos.x, 8, 4) << " m  "
                  << col(GREEN, "y=") << col(YELLOW, pos.y, 8, 4) << " m  "
                  << col(GREEN, "z=") << col(YELLOW, pos.z, 8, 4) << " m\n";
    }
    std::cout << "\n";
}

// ── End-effector ─────────────────────────────────────────────────────────────
void Visualizer::printEndEffector(const KinematicState& state) const {
    const Vector3& ee = state.endEffector;
    printSeparator("-");
    std::cout << col(BOLD, col(GREEN, "  [EE] END-EFFECTOR POSE\n\n"));
    std::cout << "     Position Vector  p = [ "
              << col(CYAN, ee.x, 9, 5) << " m,  "
              << col(CYAN, ee.y, 9, 5) << " m,  "
              << col(CYAN, ee.z, 9, 5) << " m  ]\n\n";
    std::cout << "     Reach Radius   ||p|| = "
              << col(YELLOW, state.reachRadius, 9, 5) << " m\n";
    printSeparator("-");
}

// ── ASCII arm diagram ─────────────────────────────────────────────────────────
void Visualizer::printASCIIArm(const RoboticArm& arm) const {
    if (!showASCIIArm || arm.dof() == 0) return;

    const auto& frames = arm.state().frameChain;
    const double maxR  = arm.maxReach();
    if (maxR < 1e-9) return;

    std::cout << col(BOLD, col(BLUE, "\n  +-- ARM CONFIGURATION  (XZ Projection)\n"));

    static constexpr int W = 50, H = 14;
    char grid[H][W];
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c) grid[r][c] = ' ';

    const auto toGrid = [&](double x, double z) -> std::pair<int,int> {
        int gx = static_cast<int>((x / maxR + 1.0) * 0.45 * W);
        int gz = static_cast<int>((1.0 - (z / maxR + 1.0) * 0.5) * (H-1));
        gx = std::max(0, std::min(W-1, gx));
        gz = std::max(0, std::min(H-1, gz));
        return {gx, gz};
    };

    Vector3 prev = {0,0,0};
    auto [bx, bz] = toGrid(0.0, 0.0);
    grid[bz][bx] = '#';

    for (std::size_t i = 0; i < frames.size(); ++i) {
        const Vector3 cur = frames[i].translation();
        auto [jx, jz] = toGrid(cur.x, cur.z);
        grid[jz][jx] = (i == frames.size()-1) ? '*' : 'O';

        auto [px, pz] = toGrid(prev.x, prev.z);
        int dx = std::abs(jx-px), dy = std::abs(jz-pz);
        int sx = (jx > px) ? 1 : -1, sy = (jz > pz) ? 1 : -1;
        int err = dx - dy, cx2 = px, cy2 = pz;
        while (!(cx2==jx && cy2==jz)) {
            if (grid[cy2][cx2] == ' ') grid[cy2][cx2] = '.';
            int e2 = 2*err;
            if (e2 > -dy) { err -= dy; cx2 += sx; }
            if (e2 <  dx) { err += dx; cy2 += sy; }
        }
        prev = cur;
    }

    std::cout << col(DIM, "  |   +-- X ------------------------------------------->\n");
    for (int r = 0; r < H; ++r) {
        std::cout << col(DIM, "  |   ");
        for (int c = 0; c < W; ++c) {
            char ch = grid[r][c];
            if      (ch == '*') std::cout << col(GREEN,  "[EE]");
            else if (ch == 'O') std::cout << col(YELLOW, "[J]");
            else if (ch == '#') std::cout << col(CYAN,   "[B]");
            else if (ch == '.') std::cout << col(DIM,    ".");
            else                std::cout << " ";
        }
        if (r == H/2) std::cout << col(DIM, " Z");
        std::cout << "\n";
    }
    std::cout << "  |   "
              << col(CYAN,   "[B]=Base  ")
              << col(YELLOW, "[J]=Joint  ")
              << col(GREEN,  "[EE]=End-Effector")
              << "\n";
    std::cout << col(DIM, "  +--------------------------------------------------\n\n");
}

// ── Footer ────────────────────────────────────────────────────────────────────
void Visualizer::printFooter(std::size_t frame, double t) const {
    std::cout << col(DIM, "  Frame : ")
              << col(CYAN,   std::to_string(frame))
              << col(DIM,    "  |  t = ")
              << col(YELLOW, t, 8, 3)
              << col(DIM,    " s\n");
    printSeparator("=");
    std::cout << "\n";
}

// ── Master render ─────────────────────────────────────────────────────────────
void Visualizer::render(const RoboticArm& arm, std::size_t frameIndex, double timestampSec) const {
    if (clearScreen) std::cout << "\033[2J\033[H";
    printBanner(arm.name());
    printJointTable(arm);
    printMatrixChain(arm);
    printEndEffector(arm.state());
    printASCIIArm(arm);
    printFooter(frameIndex, timestampSec);
}
