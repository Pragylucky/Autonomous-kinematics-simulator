// =============================================================================
//  RoboticArm.cpp  —  Forward Kinematics Engine Implementation
// =============================================================================

#include "../include/RoboticArm.h"
#include <stdexcept>
#include <cmath>
#include <numeric>

// ── Construction ──────────────────────────────────────────────────────────────

RoboticArm::RoboticArm(std::string name)
    : m_name(std::move(name))
{}

void RoboticArm::addLink(const DHLink& link) {
    m_links.push_back(link);
    // Pre-size the frame chain to match DOF
    m_state.frameChain.resize(m_links.size(), Matrix4x4::identity());
}

// ── Joint configuration ───────────────────────────────────────────────────────

void RoboticArm::setJointAngles(const std::vector<double>& anglesDeg) {
    if (anglesDeg.size() != m_links.size())
        throw std::invalid_argument("Angle vector size mismatch with DOF");
    for (std::size_t i = 0; i < m_links.size(); ++i)
        m_links[i].setAngleDeg(anglesDeg[i]);
}

void RoboticArm::setJointAngle(std::size_t idx, double deg) {
    if (idx >= m_links.size())
        throw std::out_of_range("Joint index out of range");
    m_links[idx].setAngleDeg(deg);
}

// ── Forward Kinematics ────────────────────────────────────────────────────────
//
//  Accumulates:  T_0_n = T_0_1 · T_1_2 · ... · T_{n-1}_n
//
//  Each T_i is built from the DH parameters of link i.
//  The loop keeps a running "accumulated" transform so each
//  joint's frame in the BASE frame is stored for visualisation.

const KinematicState& RoboticArm::solve() {
    const std::size_t n = m_links.size();
    m_state.frameChain.resize(n);

    // Seed with identity (base frame = world frame)
    Matrix4x4 accumulated = Matrix4x4::identity();

    for (std::size_t i = 0; i < n; ++i) {
        const DHLink& lk = m_links[i];

        // Build the DH matrix for this link
        // For revolute joints: θ varies, d is fixed
        // For prismatic joints: d varies, θ is fixed
        const Matrix4x4 T_i = Matrix4x4::fromDH(lk.theta, lk.d, lk.a, lk.alpha);

        // Accumulate: T_0_i = T_0_(i-1) * T_(i-1)_i
        accumulated *= T_i;

        // Store base-frame pose of joint i
        m_state.frameChain[i] = accumulated;
    }

    // End-effector position: translation component of final accumulated matrix
    m_state.endEffector = accumulated.translation();
    m_state.reachRadius = m_state.endEffector.magnitude();

    return m_state;
}

// ── Total reach ───────────────────────────────────────────────────────────────

double RoboticArm::maxReach() const noexcept {
    double reach = 0.0;
    for (const auto& lk : m_links)
        reach += lk.a;
    return reach;
}
