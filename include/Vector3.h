#pragma once
// =============================================================================
//  Vector3.h  —  Lightweight 3-component vector for 3D kinematics
//  Author : Autonomous Systems & Kinematics Simulator
//  Notes  : All methods are constexpr/noexcept where possible to enable
//           compile-time optimisation and zero-overhead abstractions.
// =============================================================================

#include <cmath>
#include <ostream>
#include <iomanip>

class Vector3
{
public:
    double x{0.0}, y{0.0}, z{0.0};

    // ── Constructors ──────────────────────────────────────────────────────────
    constexpr Vector3() noexcept = default;
    constexpr Vector3(double x, double y, double z) noexcept : x(x), y(y), z(z) {}

    // ── Arithmetic operators ──────────────────────────────────────────────────
    [[nodiscard]] constexpr Vector3 operator+(const Vector3& rhs) const noexcept
    { return {x + rhs.x, y + rhs.y, z + rhs.z}; }

    [[nodiscard]] constexpr Vector3 operator-(const Vector3& rhs) const noexcept
    { return {x - rhs.x, y - rhs.y, z - rhs.z}; }

    [[nodiscard]] constexpr Vector3 operator*(double scalar) const noexcept
    { return {x * scalar, y * scalar, z * scalar}; }

    [[nodiscard]] constexpr Vector3 operator/(double scalar) const noexcept
    { return {x / scalar, y / scalar, z / scalar}; }

    constexpr Vector3& operator+=(const Vector3& rhs) noexcept
    { x += rhs.x; y += rhs.y; z += rhs.z; return *this; }

    constexpr Vector3& operator*=(double scalar) noexcept
    { x *= scalar; y *= scalar; z *= scalar; return *this; }

    // ── Geometric operations ──────────────────────────────────────────────────
    [[nodiscard]] constexpr double dot(const Vector3& rhs) const noexcept
    { return x * rhs.x + y * rhs.y + z * rhs.z; }

    [[nodiscard]] constexpr Vector3 cross(const Vector3& rhs) const noexcept {
        return { y * rhs.z - z * rhs.y,
                 z * rhs.x - x * rhs.z,
                 x * rhs.y - y * rhs.x };
    }

    [[nodiscard]] double magnitude()  const noexcept
    { return std::sqrt(x*x + y*y + z*z); }

    [[nodiscard]] double magnitudeSq() const noexcept
    { return x*x + y*y + z*z; }

    [[nodiscard]] Vector3 normalized() const noexcept {
        const double m = magnitude();
        return (m > 1e-12) ? Vector3{x/m, y/m, z/m} : Vector3{};
    }

    // ── Distance between two points ───────────────────────────────────────────
    [[nodiscard]] double distanceTo(const Vector3& other) const noexcept
    { return (*this - other).magnitude(); }

    // ── Stream output  ────────────────────────────────────────────────────────
    friend std::ostream& operator<<(std::ostream& os, const Vector3& v) {
        os << std::fixed << std::setprecision(4)
           << "(" << std::setw(9) << v.x
           << ", " << std::setw(9) << v.y
           << ", " << std::setw(9) << v.z << ")";
        return os;
    }
};
