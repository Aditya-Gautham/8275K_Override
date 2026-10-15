#include "skills/ekf.hpp"

#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>

using namespace skills_localization;
constexpr double pi = 3.14159265358979323846;
constexpr FieldBounds field {-70, 70, -70, 70};
void near(double a, double b, double tolerance = 1e-8) { assert(std::fabs(a - b) < tolerance); }
void covarianceHealthy(const Matrix3& p) {
    for (int i = 0; i < 3; ++i) {
        assert(std::isfinite(p[i][i]) && p[i][i] >= 0);
        for (int j = 0; j < 3; ++j) near(p[i][j], p[j][i]);
    }
    // All principal minors: positive semidefinite, not just positive diagonal.
    for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j)
        assert(p[i][i] * p[j][j] - p[i][j] * p[j][i] >= -1e-10);
    const double det = p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) -
        p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) +
        p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
    assert(det >= -1e-10);
}

int main() {
    Ekf e;
    assert(!e.estimate().valid);
    assert(!e.predict({1, 0, 0, .01}));
    assert(e.reset({0, 0, 0}));
    assert(e.predict({24, 0, 0, 1}));
    near(e.estimate().pose.x, 0);
    near(e.estimate().pose.y, 24);
    assert(e.reset({0, 0, pi / 2}));
    assert(e.predict({24, 0, 0, 1}));
    near(e.estimate().pose.x, 24);
    near(e.estimate().pose.y, 0);
    assert(e.reset({0, 0, pi / 4}));
    assert(e.predict({10, 2, 0, .5}));
    near(e.estimate().pose.x, 12 / std::sqrt(2));
    near(e.estimate().pose.y, 8 / std::sqrt(2));
    assert(e.reset({0, 0, pi - .01}));
    assert(e.predict({0, 0, .02, .01}));
    near(e.estimate().pose.heading, -pi + .01);

    // No random walk in the mean from prediction while stationary.
    assert(e.reset({5, -48, .31}));
    for (int i = 0; i < 10000; ++i) assert(e.predict({0, 0, 0, .01}));
    near(e.estimate().pose.x, 5);
    near(e.estimate().pose.y, -48);
    near(e.estimate().pose.heading, .31);
    covarianceHealthy(e.estimate().covariance);
    const auto saved = e.estimate();
    assert(!e.predict({NAN, 0, 0, .01}));
    assert(!e.predict({1, 0, 0, 0}));
    near(e.estimate().pose.x, saved.pose.x);

    // Pod offset removal, native horizontal sign and multi-turn input deltas.
    for (double turn : {0.0, 1e-10, .1, -.1, pi / 2}) {
        const auto m = podMotion(-(-.5) * turn, -(-3.25) * turn,
                                 turn, -.5, -3.25, .01);
        near(m.forward, 0);
        near(m.right, 0);
    }
    auto m = podMotion(24, -6, 0, -.5, -3.25, 1);
    near(m.forward, 24);
    near(m.right, 6);

    // Four walls and mounting offsets at zero heading.
    assert(e.reset({0, 0, 0}));
    const SensorMount mounts[] = {{2, 3, 0}, {2, 3, pi / 2},
                                  {2, 3, pi}, {2, 3, -pi / 2}};
    const double ranges[] = {67, 68, 73, 72};
    for (int i = 0; i < 4; ++i) {
        auto p = e.predictRange(mounts[i], field);
        assert(p.valid);
        near(p.distance, ranges[i]);
    }
    assert(!e.predictRange({0, 0, pi / 4}, field).valid); // corner
    assert(!e.predictRange({0, 0, 0}, {70, -70, -70, 70}).valid);
    assert(!e.predictRange({NAN, 0, 0}, field).valid);
    assert(e.reset({80, 0, 0}));
    assert(!e.predictRange({0, 0, 0}, field).valid);

    // Analytic range Jacobian versus numerical derivatives, offsets included.
    for (double theta : {0.0, .2, 1.3, 2.9, -2.1}) {
        const Pose base {7, -11, theta};
        for (const auto mount : mounts) {
            assert(e.reset(base));
            const auto p = e.predictRange(mount, field);
            assert(p.valid);
            for (int axis = 0; axis < 3; ++axis) {
                Pose plus = base, minus = base;
                const double epsilon = 1e-5;
                if (axis == 0) { plus.x += epsilon; minus.x -= epsilon; }
                if (axis == 1) { plus.y += epsilon; minus.y -= epsilon; }
                if (axis == 2) { plus.heading += epsilon; minus.heading -= epsilon; }
                assert(e.reset(plus));
                const auto a = e.predictRange(mount, field);
                assert(e.reset(minus));
                const auto b = e.predictRange(mount, field);
                assert(a.valid && b.valid && a.wall == b.wall);
                near(p.jacobian[axis], (a.distance - b.distance) / (2 * epsilon), 1e-5);
            }
        }
    }

    assert(e.reset({0, 1, 0}));
    const double oldVariance = e.estimate().covariance[1][1];
    assert(e.correctRange(70, .2, {0, 0, 0}, field) == RangeResult::Accepted);
    assert(std::fabs(e.estimate().pose.y) < 1);
    assert(e.estimate().covariance[1][1] < oldVariance);
    near(e.estimate().pose.x, 0); // one wall cannot constrain both axes here
    covarianceHealthy(e.estimate().covariance);
    const auto beforeOutlier = e.estimate();
    assert(e.correctRange(5, .2, {0, 0, 0}, field) == RangeResult::Outlier);
    near(e.estimate().pose.y, beforeOutlier.pose.y);
    assert(e.correctRange(-1, .2, {0, 0, 0}, field) == RangeResult::Invalid);
    assert(e.correctRange(70, 0, {0, 0, 0}, field) == RangeResult::Invalid);
    assert(e.correctRange(NAN, .2, {0, 0, 0}, field) == RangeResult::Invalid);

    // Repeated nonlinear corrections: finite, symmetric PSD covariance.
    assert(e.reset({7, -11, .2}));
    for (int i = 0; i < 1000; ++i) {
        assert(e.predict({.001, -.0001, .00001, .01}));
        for (const auto mount : mounts) {
            const auto p = e.predictRange(mount, field);
            if (p.valid) assert(e.correctRange(p.distance + .01 * std::sin(i), .5,
                                               mount, field) == RangeResult::Accepted);
        }
        covarianceHealthy(e.estimate().covariance);
    }
    assert(e.reset({0, 0, 0}));
    assert(e.estimate().accepted == 0 && e.estimate().rejected == 0);
    assert(!e.reset({NAN, 0, 0}));
    EkfConfig bad;
    bad.forwardVariancePerInch = -1;
    assert(!Ekf(bad).reset({0, 0, 0}));
    std::cout << "Skills EKF mathematics passed\n";
}
