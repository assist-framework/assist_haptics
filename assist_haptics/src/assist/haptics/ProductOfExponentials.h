#pragma once

#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

#include <cctype>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace assist::haptics {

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
class ProductOfExponentials {
public:
    struct Joint {
        bool prismatic = false;
        Vec3d direction{0, 0, 1};
        Vec3d point{0, 0, 0};
    };

    std::vector<Joint> joints;
    Rigid tool = identity();
    std::vector<double> A;   // n x n, row major (empty: identity)
    std::vector<double> b;   // n (empty: zero)

    unsigned size() const { return joints.size(); }

    // ------------------------------------------------------------------ mapping
    std::vector<double> thetas(double const* q, size_t s) const {
        const unsigned n = size();
        std::vector<double> t(n, 0.0);
        for (unsigned i = 0; i < n && i < s; i++) {
            if (A.size() != n * n) t[i] = q[i];
            else for (unsigned j = 0; j < n && j < s; j++) t[i] += A[i * n + j] * q[j];
            if (b.size() == n) t[i] += b[i];
        }
        return t;
    }

    std::vector<double> thetas(const std::vector<double> & q) const {
        return thetas(q.data(), q.size());
    }

    // ------------------------------------------------------------------ kinematics (theta: angles of the model)
    Rigid exponential(unsigned i, double theta) const {
        const Joint & j = joints[i];
        if (j.prismatic) return Rigid(j.direction * theta, Quat(0, 0, 0, 1));
        const Vec3d r = j.direction * theta;
        const Quat R = Quat::createFromRotationVector(r[0], r[1], r[2]);
        return Rigid(j.point - R.rotate(j.point), R);   // rotation around the axis through p
    }

    // pose of the body k (0: base, k: moved by the joints 0..k-1), relative to its pose for theta = 0
    Rigid body(unsigned k, const std::vector<double> & theta) const {
        Rigid T = identity();
        for (unsigned i = 0; i < k && i < size() && i < theta.size(); i++) T = compose(T, exponential(i, theta[i]));
        return T;
    }

    // pose of the tool
    Rigid forward(const std::vector<double> & theta) const { return compose(body(size(), theta), tool); }

    // ------------------------------------------------------------------ text
    bool parseModel(const std::string & text) {
        std::istringstream in(text);
        unsigned n = 0;
        if (!(in >> n) || n == 0) return false;
        std::vector<Joint> js(n);
        for (auto & j : js) {
            char type = 0;
            in >> type >> j.direction[0] >> j.direction[1] >> j.direction[2] >> j.point[0] >> j.point[1] >> j.point[2];
            if (!in || (type != 'R' && type != 'r' && type != 'P' && type != 'p')) return false;
            j.prismatic = (type == 'P' || type == 'p');
            j.direction /= j.direction.norm();
        }
        in >> std::ws;
        while (std::isalpha(in.peek())) in.get();   // keyword "tool"
        Vec3d p;
        double qx, qy, qz, qw;
        if (!(in >> p[0] >> p[1] >> p[2] >> qx >> qy >> qz >> qw)) return false;
        Quat q(qx, qy, qz, qw);
        q.normalize();
        joints = js;
        tool = Rigid(p, q);
        return true;
    }

    bool parseMapping(const std::string & text) {
        const unsigned n = size();
        std::istringstream in(text);
        std::vector<double> values;
        double v;
        while (in >> v) values.push_back(v);
        if (values.empty()) { A.clear(); b.clear(); return true; }
        if (values.size() != n * n + n) return false;
        A.assign(values.begin(), values.begin() + n * n);
        b.assign(values.begin() + n * n, values.end());
        return true;
    }

    // ------------------------------------------------------------------ rigid helpers
    static Rigid identity() { return Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1)); }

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

} // namespace assist::haptics
