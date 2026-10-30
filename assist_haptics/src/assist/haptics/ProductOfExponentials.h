#pragma once

#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

#include <cctype>
#include <cmath>
#include <vector>

namespace assist::haptics {

class ProductOfExponentialsBase {
public:
    struct Joint {
        constexpr Joint(Vec3d const& d, Vec3d const& pt, bool p = false) : prismatic(p), direction(d), point(pt) {}

        bool prismatic = false;
        Vec3d direction{0, 0, 1};
        Vec3d point{0, 0, 0};
    };

    static Rigid identity() { return Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1)); }
    virtual unsigned size() const = 0;
    virtual Joint getJoint(size_t i) const = 0;

    virtual std::vector<double> thetas(double const* q, size_t s) const = 0;

    std::vector<double> thetas(const std::vector<double> & q) const {
        return thetas(q.data(), q.size());
    }

    // pose of the body k (0: base, k: moved by the joints 0..k-1), relative to its pose for theta = 0
    Rigid body(unsigned k, const std::vector<double> & theta) const {
        Rigid T = identity();
        for (unsigned i = 0; i < k && i < size() && i < theta.size(); i++) T = compose(T, exponential(i, theta[i]));
        return T;
    }

    Rigid exponential(unsigned i, double theta) const {
        const Joint & j = getJoint(i);
        if (j.prismatic) return Rigid(j.direction * theta, Quat(0, 0, 0, 1));
        const Vec3d r = j.direction * theta;
        const Quat R = Quat::createFromRotationVector(r[0], r[1], r[2]);
        return Rigid(j.point - R.rotate(j.point), R);   // rotation around the axis through p
    }

    static Rigid compose(const Rigid & a, const Rigid & b) {
        Quat q = a.getOrientation() * b.getOrientation();
        q.normalize();
        return Rigid(a.getCenter() + a.getOrientation().rotate(b.getCenter()), q);
    }

    static Rigid inverse(const Rigid & a) {
        const Quat qi = a.getOrientation().inverse();
        return Rigid(qi.rotate(-a.getCenter()), qi);
    }
};

/*!
* \brief Kinematic model of any serial device: product of exponentials (Brockett), with the mapping from the raw
* angles of the driver to the angles of the model
*
*   theta = A q + b                                             q: raw values of the driver, A: n x n, b: n
*   T(theta) = exp([S_1] theta_1) ... exp([S_n] theta_n) M       pose of the tool (TCP)
*
* Each joint is given once, in the frame of the base, for theta = 0: a revolute joint by the direction w of its
* axis and any point p on it, a prismatic joint by its direction. M is the pose of the tool for theta = 0. The
* matrix A covers gains, signs and couplings between joints (for instance a parallelogram: theta_2 = q_2 - q_1).
* The units are the ones of the driver (the conversion to Assist is done by get_world_scale of the device).
*
* Text (whitespace separated; numbers and single characters only, Assist reads a std::string up to the end of a line):
*   model:    n  R|P wx wy wz px py pz  ...  tool x y z qx qy qz qw
*   mapping:  A (n x n, row by row)  b (n)        empty: identity
*/
template<size_t NbJoints>
class ProductOfExponentials : public ProductOfExponentialsBase {
public:
    constexpr ProductOfExponentials(
        std::array<Joint, NbJoints> const& PoE_model,
        Rigid const& tool,
        std::array<double, NbJoints * NbJoints> const& A,
        std::array<double, NbJoints> const& b
    ) : m_joints(PoE_model), m_tool(tool), m_A(A), m_b(b) {}

    std::array<Joint, NbJoints> m_joints;
    Rigid m_tool;
    std::array<double, NbJoints * NbJoints> m_A;   // row major matrix
    std::array<double, NbJoints> m_b;

    constexpr unsigned size() const override { return NbJoints; }
    constexpr Joint getJoint(size_t i) const override { return m_joints[i]; }

    // ------------------------------------------------------------------ mapping
    std::vector<double> thetas(double const* q, size_t s) const override {
        const unsigned n = size();
        std::vector<double> t(n, 0.0);
        for (unsigned i = 0; i < n && i < s; i++) {
            if (m_A.size() != n * n) t[i] = q[i];
            else for (unsigned j = 0; j < n && j < s; j++) t[i] += m_A[i * n + j] * q[j];
            if (m_b.size() == n) t[i] += m_b[i];
        }
        return t;
    }

    

    // pose of the tool
    Rigid forward(const std::vector<double> & theta) const { return compose(body(size(), theta), m_tool); }
};

using PoEBase = ProductOfExponentialsBase;
template<size_t N>
using PoE = ProductOfExponentials<N>;

} // namespace assist::haptics
