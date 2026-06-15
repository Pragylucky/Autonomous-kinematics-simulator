#pragma once
// =============================================================================
//  Matrix4x4.h  —  4×4 Homogeneous Transformation Matrix
//  Author : Autonomous Systems & Kinematics Simulator
//
//  Memory layout : row-major, stored as double m[4][4].
//  Design intent : Zero heap allocations. All heavy paths use const-refs.
//                  Pure-math static factories for rotation & translation.
// =============================================================================

#include "Vector3.h"
#include <cmath>
#include <ostream>
#include <iomanip>
#include <cstring>   // memset / memcpy

class Matrix4x4
{
public:
    double m[4][4];   // row-major: m[row][col]

    // ── Constructors ──────────────────────────────────────────────────────────

    // Default: zero matrix
    Matrix4x4() noexcept { std::memset(m, 0, sizeof(m)); }

    // Identity matrix
    static Matrix4x4 identity() noexcept {
        Matrix4x4 mat;
        mat.m[0][0] = mat.m[1][1] = mat.m[2][2] = mat.m[3][3] = 1.0;
        return mat;
    }

    // ── Static Factory: Rotation matrices ─────────────────────────────────────

    /// Rotation about the X-axis by angle θ (radians)
    static Matrix4x4 rotX(double theta) noexcept {
        Matrix4x4 r = identity();
        const double c = std::cos(theta), s = std::sin(theta);
        r.m[1][1] =  c;  r.m[1][2] = -s;
        r.m[2][1] =  s;  r.m[2][2] =  c;
        return r;
    }

    /// Rotation about the Y-axis by angle θ (radians)
    static Matrix4x4 rotY(double theta) noexcept {
        Matrix4x4 r = identity();
        const double c = std::cos(theta), s = std::sin(theta);
        r.m[0][0] =  c;  r.m[0][2] =  s;
        r.m[2][0] = -s;  r.m[2][2] =  c;
        return r;
    }

    /// Rotation about the Z-axis by angle θ (radians)
    static Matrix4x4 rotZ(double theta) noexcept {
        Matrix4x4 r = identity();
        const double c = std::cos(theta), s = std::sin(theta);
        r.m[0][0] =  c;  r.m[0][1] = -s;
        r.m[1][0] =  s;  r.m[1][1] =  c;
        return r;
    }

    // ── Static Factory: Translation matrix ───────────────────────────────────
    static Matrix4x4 translation(double tx, double ty, double tz) noexcept {
        Matrix4x4 t = identity();
        t.m[0][3] = tx;
        t.m[1][3] = ty;
        t.m[2][3] = tz;
        return t;
    }

    static Matrix4x4 translation(const Vector3& v) noexcept {
        return translation(v.x, v.y, v.z);
    }

    // ── Static Factory: Denavit-Hartenberg transformation ─────────────────────
    // Standard DH convention:
    //   T = Rz(θ) · Tz(d) · Tx(a) · Rx(α)
    //
    // Parameters:
    //   theta  — joint angle      (radians, variable for revolute joints)
    //   d      — link offset      (metres,  variable for prismatic joints)
    //   a      — link length      (metres)
    //   alpha  — link twist       (radians)
    static Matrix4x4 fromDH(double theta, double d, double a, double alpha) noexcept {
        const double cT = std::cos(theta), sT = std::sin(theta);
        const double cA = std::cos(alpha), sA = std::sin(alpha);

        Matrix4x4 T;
        T.m[0][0] =  cT;      T.m[0][1] = -sT * cA;  T.m[0][2] =  sT * sA;  T.m[0][3] = a * cT;
        T.m[1][0] =  sT;      T.m[1][1] =  cT * cA;  T.m[1][2] = -cT * sA;  T.m[1][3] = a * sT;
        T.m[2][0] =  0.0;     T.m[2][1] =  sA;        T.m[2][2] =  cA;       T.m[2][3] = d;
        T.m[3][0] =  0.0;     T.m[3][1] =  0.0;       T.m[3][2] =  0.0;      T.m[3][3] = 1.0;
        return T;
    }

    // ── Matrix multiplication  ────────────────────────────────────────────────
    // Uses const-refs to avoid copies; inner loop unrolled conceptually by
    // the compiler (fixed 4×4 bounds are fully statically known).
    [[nodiscard]] Matrix4x4 operator*(const Matrix4x4& rhs) const noexcept {
        Matrix4x4 res;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                double sum = 0.0;
                for (int k = 0; k < 4; ++k)
                    sum += m[i][k] * rhs.m[k][j];
                res.m[i][j] = sum;
            }
        return res;
    }

    Matrix4x4& operator*=(const Matrix4x4& rhs) noexcept {
        *this = *this * rhs;
        return *this;
    }

    // ── Accessors ─────────────────────────────────────────────────────────────

    /// Extract the 3D translation vector (last column, rows 0-2)
    [[nodiscard]] Vector3 translation() const noexcept {
        return {m[0][3], m[1][3], m[2][3]};
    }

    /// Extract the X-axis of the rotation submatrix (first column)
    [[nodiscard]] Vector3 axisX() const noexcept { return {m[0][0], m[1][0], m[2][0]}; }
    /// Extract the Y-axis of the rotation submatrix (second column)
    [[nodiscard]] Vector3 axisY() const noexcept { return {m[0][1], m[1][1], m[2][1]}; }
    /// Extract the Z-axis / approach vector (third column)
    [[nodiscard]] Vector3 axisZ() const noexcept { return {m[0][2], m[1][2], m[2][2]}; }

    // ── Transpose (useful for rotation inverse) ───────────────────────────────
    [[nodiscard]] Matrix4x4 transposed() const noexcept {
        Matrix4x4 t;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                t.m[i][j] = m[j][i];
        return t;
    }

    // ── Stream output ─────────────────────────────────────────────────────────
    friend std::ostream& operator<<(std::ostream& os, const Matrix4x4& mat) {
        os << std::fixed << std::setprecision(4);
        for (int r = 0; r < 4; ++r) {
            os << "  │ ";
            for (int c = 0; c < 4; ++c)
                os << std::setw(9) << mat.m[r][c] << "  ";
            os << "│\n";
        }
        return os;
    }
};
