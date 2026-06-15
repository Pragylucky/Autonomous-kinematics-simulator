#pragma once
// =============================================================================
//  RoboticArm.h  —  Forward Kinematics Engine for n-DOF Manipulator
//  Author : Autonomous Systems & Kinematics Simulator
//
//  Computes the full kinematic chain by accumulating DH transformation
//  matrices from base frame to end-effector.  All intermediate frames
//  are cached to support joint-space visualisation without re-computation.
// =============================================================================

#include "Matrix4x4.h"
#include "DHParams.h"
#include <vector>
#include <string>
#include <stdexcept>

// ── Kinematic solve result ────────────────────────────────────────────────────
struct KinematicState {
    std::vector<Matrix4x4> frameChain;  // T_0_1, T_0_2, …, T_0_n (base frame)
    Vector3                endEffector; // Final (x, y, z) position [m]
    double                 reachRadius; // ||endEffector|| — scalar reach
};

// ── Robotic Arm  ──────────────────────────────────────────────────────────────
class RoboticArm
{
public:
    // ── Construction ──────────────────────────────────────────────────────────
    explicit RoboticArm(std::string name = "RRR Manipulator");

    /// Append a link to the kinematic chain (call in proximal → distal order)
    void addLink(const DHLink& link);

    /// Replace all link angles at once (vector length must match DOF)
    void setJointAngles(const std::vector<double>& anglesDeg);

    /// Update a single joint by index
    void setJointAngle(std::size_t idx, double deg);

    // ── Forward Kinematics ────────────────────────────────────────────────────
    /// Run FK for current joint configuration; caches result internally.
    const KinematicState& solve();

    /// Access last solved state (no recompute)
    [[nodiscard]] const KinematicState& state() const noexcept { return m_state; }

    // ── Accessors ─────────────────────────────────────────────────────────────
    [[nodiscard]] std::size_t         dof()    const noexcept { return m_links.size(); }
    [[nodiscard]] const std::string&  name()   const noexcept { return m_name; }
    [[nodiscard]] const DHLink&       link(std::size_t i) const { return m_links.at(i); }
    [[nodiscard]] std::vector<DHLink>& links()             noexcept { return m_links; }

    // ── Total reach (sum of link lengths) ─────────────────────────────────────
    [[nodiscard]] double maxReach() const noexcept;

private:
    std::string        m_name;
    std::vector<DHLink> m_links;   // Kinematic chain
    KinematicState     m_state;    // Latest solved state
};
