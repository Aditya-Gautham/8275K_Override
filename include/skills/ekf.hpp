#pragma once

#include <array>

// Independent of PROS and LemLib. Inches, radians, compass heading (0 = +Y,
// clockwise positive). All variances below are assumptions, not calibration.
namespace skills_localization {
struct Pose { double x = 0, y = 0, heading = 0; };
using Matrix3 = std::array<std::array<double, 3>, 3>;
struct Motion {
    double forward = 0, right = 0, turn = 0, dt = 0;
};
struct EkfConfig {
    double initialPositionSigma = 0.5; // inches
    double initialHeadingSigma = 0.0174532925199433; // radians (1 degree)
    double forwardVariancePerInch = 0.0025; // in^2 / inch traveled
    double sidewaysVariancePerInch = 0.01;
    double translationVariancePerRadian = 0.01; // turn-related pod uncertainty
    double headingVariancePerRadian = 0.0001; // rad^2 / rad turned
    double headingVariancePerSecond = 0.00000001; // IMU drift assumption
    double innovationGateSigma = 3;
    double cornerMarginIn = 1; // reject near nondifferentiable wall switches
};
struct FieldBounds { double minX, maxX, minY, maxY; };
struct SensorMount { double x, y, angle; }; // right, forward, CW radians
enum class Wall { East, West, North, South, None };
struct RangePrediction {
    bool valid = false;
    double distance = 0;
    std::array<double, 3> jacobian {};
    Wall wall = Wall::None;
};
enum class RangeResult { Accepted, Invalid, NoWall, Outlier };
struct Estimate {
    Pose pose;
    Matrix3 covariance {};
    bool valid = false;
    unsigned accepted = 0, rejected = 0;
};

class Ekf {
public:
    explicit Ekf(EkfConfig config = {});
    bool reset(Pose pose);
    bool predict(Motion movement);
    RangeResult correctRange(double measuredIn, double sigmaIn,
                             SensorMount mount, FieldBounds bounds);
    Estimate estimate() const { return current_; }
    // Public for testable wall geometry and Jacobian verification.
    RangePrediction predictRange(SensorMount mount, FieldBounds bounds) const;
private:
    EkfConfig config_;
    Estimate current_;
};

// Chord/offset convention adapted from vendored LemLib odom.cpp; MIT license
// and Liam Teale/LemLib contributor copyright are retained in root LICENSE.
// Convert signed pod-travel increments into the same center-corrected chord used
// by this repository's LemLib. Its horizontal pod is LEFT-positive; the EKF
// input is explicitly RIGHT-positive. No hardware reads or encoder resets.
Motion podMotion(double verticalDelta, double horizontalDelta, double turn,
                 double verticalOffset, double horizontalOffset, double dt);
} // namespace skills_localization
