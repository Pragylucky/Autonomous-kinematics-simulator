#pragma once
// =============================================================================
//  DHParams.h  —  Denavit-Hartenberg Parameter Structures
// =============================================================================

#include <cstdint>
#include <string>
#include <ostream>
#include <iomanip>
#include <cmath>

static constexpr double PI      = 3.14159265358979323846;
static constexpr double DEG2RAD = PI / 180.0;
static constexpr double RAD2DEG = 180.0 / PI;

enum class JointType : uint8_t {
    Revolute  = 0,
    Prismatic = 1
};

struct DHLink {
    std::string name;
    JointType   type;
    double      a;
    double      alpha;
    double      d;
    double      theta;
    double      thetaMin;
    double      thetaMax;

    DHLink(std::string  name,
           JointType    type,
           double       a,
           double       alpha_deg,
           double       d,
           double       theta_deg,
           double       min_deg = -180.0,
           double       max_deg =  180.0)
        : name(std::move(name))
        , type(type)
        , a(a)
        , alpha(alpha_deg * DEG2RAD)
        , d(d)
        , theta(theta_deg * DEG2RAD)
        , thetaMin(min_deg * DEG2RAD)
        , thetaMax(max_deg * DEG2RAD)
    {}

    void setAngleDeg(double deg) noexcept {
        const double rad = deg * DEG2RAD;
        theta = (rad < thetaMin) ? thetaMin
              : (rad > thetaMax) ? thetaMax
              : rad;
    }
    void setAngleRad(double rad) noexcept {
        theta = (rad < thetaMin) ? thetaMin
              : (rad > thetaMax) ? thetaMax
              : rad;
    }
    [[nodiscard]] double angleDeg() const noexcept { return theta * RAD2DEG; }

    friend std::ostream& operator<<(std::ostream& os, const DHLink& lk) {
        os << std::fixed << std::setprecision(4);
        os << "  " << std::setw(14) << std::left  << lk.name
           << " | " << (lk.type == JointType::Revolute ? "Rev" : "Pri")
           << " | a=" << std::setw(7) << lk.a
           << " | alpha=" << std::setw(8) << (lk.alpha * RAD2DEG) << "deg"
           << " | d=" << std::setw(7) << lk.d
           << " | theta=" << std::setw(8) << lk.angleDeg() << "deg";
        return os;
    }
};
