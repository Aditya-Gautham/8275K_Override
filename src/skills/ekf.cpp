#include "skills/ekf.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace skills_localization {
namespace {
constexpr double pi = 3.14159265358979323846;
double wrap(double angle) { return std::remainder(angle, 2 * pi); }
Matrix3 transpose(const Matrix3& a) {
    Matrix3 out {};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) out[i][j] = a[j][i];
    return out;
}
Matrix3 multiply(const Matrix3& a, const Matrix3& b) {
    Matrix3 out {};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k) out[i][j] += a[i][k] * b[k][j];
    return out;
}
bool finite(Pose p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.heading);
}
bool healthy(Matrix3& p) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) if (!std::isfinite(p[i][j])) return false;
        if (p[i][i] < -1e-10) return false;
        p[i][i] = std::max(0.0, p[i][i]);
        for (int j = i + 1; j < 3; ++j)
            p[i][j] = p[j][i] = (p[i][j] + p[j][i]) / 2;
    }
    return true;
}
bool validConfig(const EkfConfig& c) {
    const double values[] = {c.initialPositionSigma, c.initialHeadingSigma,
        c.forwardVariancePerInch, c.sidewaysVariancePerInch,
        c.translationVariancePerRadian, c.headingVariancePerRadian,
        c.headingVariancePerSecond, c.cornerMarginIn};
    for (double value : values) if (!std::isfinite(value) || value < 0) return false;
    return std::isfinite(c.innovationGateSigma) && c.innovationGateSigma > 0;
}
} // namespace

Ekf::Ekf(EkfConfig config) : config_(config) {}

bool Ekf::reset(Pose pose) {
    current_ = {};
    if (!finite(pose) || !validConfig(config_)) return false;
    pose.heading = wrap(pose.heading);
    current_.pose = pose;
    current_.covariance[0][0] = current_.covariance[1][1] =
        config_.initialPositionSigma * config_.initialPositionSigma;
    current_.covariance[2][2] = config_.initialHeadingSigma * config_.initialHeadingSigma;
    current_.valid = healthy(current_.covariance);
    return current_.valid;
}

bool Ekf::predict(Motion m) {
    if (!current_.valid || !std::isfinite(m.forward) || !std::isfinite(m.right) ||
        !std::isfinite(m.turn) || !std::isfinite(m.dt) || m.dt <= 0) return false;
    const double mid = current_.pose.heading + m.turn / 2;
    const double s = std::sin(mid), c = std::cos(mid);
    const double dx = m.forward * s + m.right * c;
    const double dy = m.forward * c - m.right * s;
    Pose next {current_.pose.x + dx, current_.pose.y + dy,
               wrap(current_.pose.heading + m.turn)};
    // F = derivative of predicted pose with respect to previous pose.
    Matrix3 f {{{1, 0, dy}, {0, 1, -dx}, {0, 0, 1}}};
    // G maps uncertainty in forward/right/turn increments into field pose.
    Matrix3 g {{{s, c, dy / 2}, {c, -s, -dx / 2}, {0, 0, 1}}};
    Matrix3 u {};
    u[0][0] = config_.forwardVariancePerInch * std::fabs(m.forward) +
              config_.translationVariancePerRadian * std::fabs(m.turn);
    u[1][1] = config_.sidewaysVariancePerInch * std::fabs(m.right) +
              config_.translationVariancePerRadian * std::fabs(m.turn);
    u[2][2] = config_.headingVariancePerRadian * std::fabs(m.turn) +
              config_.headingVariancePerSecond * m.dt;
    Matrix3 p = multiply(multiply(f, current_.covariance), transpose(f));
    const Matrix3 q = multiply(multiply(g, u), transpose(g));
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) p[i][j] += q[i][j];
    if (!finite(next) || !healthy(p)) { current_.valid = false; return false; }
    current_.pose = next;
    current_.covariance = p;
    return true;
}

RangePrediction Ekf::predictRange(SensorMount mount, FieldBounds b) const {
    RangePrediction result;
    if (!current_.valid || !std::isfinite(mount.x) || !std::isfinite(mount.y) ||
        !std::isfinite(mount.angle) || !std::isfinite(b.minX) || !std::isfinite(b.maxX) ||
        !std::isfinite(b.minY) || !std::isfinite(b.maxY) || b.minX >= b.maxX || b.minY >= b.maxY)
        return result;
    const Pose p = current_.pose;
    const double s = std::sin(p.heading), c = std::cos(p.heading);
    const double sx = p.x + mount.x * c + mount.y * s;
    const double sy = p.y - mount.x * s + mount.y * c;
    // A known-start wall model is not a global recovery algorithm.
    if (sx <= b.minX || sx >= b.maxX || sy <= b.minY || sy >= b.maxY) return result;
    const double beam = p.heading + mount.angle;
    const double dx = std::sin(beam), dy = std::cos(beam);
    const double sxTheta = -mount.x * s + mount.y * c;
    const double syTheta = -mount.x * c - mount.y * s;
    const double inf = std::numeric_limits<double>::infinity();
    const double tx = std::fabs(dx) < 1e-9 ? inf : ((dx > 0 ? b.maxX : b.minX) - sx) / dx;
    const double ty = std::fabs(dy) < 1e-9 ? inf : ((dy > 0 ? b.maxY : b.minY) - sy) / dy;
    // At corners the nearest-wall function changes branch. Do not linearize there.
    if (std::fabs(tx - ty) <= config_.cornerMarginIn) return result;
    if (tx < ty) {
        result.distance = tx;
        result.wall = dx > 0 ? Wall::East : Wall::West;
        result.jacobian = {-1 / dx, 0, -sxTheta / dx - tx * dy / dx};
    } else {
        result.distance = ty;
        result.wall = dy > 0 ? Wall::North : Wall::South;
        result.jacobian = {0, -1 / dy, -syTheta / dy + ty * dx / dy};
    }
    result.valid = std::isfinite(result.distance) && result.distance > 0;
    return result;
}

RangeResult Ekf::correctRange(double measured, double sigma, SensorMount mount, FieldBounds b) {
    if (!current_.valid || !std::isfinite(measured) || measured <= 0 ||
        !std::isfinite(sigma) || sigma <= 0) { ++current_.rejected; return RangeResult::Invalid; }
    const RangePrediction prediction = predictRange(mount, b);
    if (!prediction.valid) { ++current_.rejected; return RangeResult::NoWall; }
    const auto h = prediction.jacobian;
    std::array<double, 3> ph {};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
        ph[i] += current_.covariance[i][j] * h[j];
    const double r = sigma * sigma;
    double innovationVariance = r;
    for (int i = 0; i < 3; ++i) innovationVariance += h[i] * ph[i];
    const double error = measured - prediction.distance;
    if (!std::isfinite(innovationVariance) || innovationVariance <= 0 ||
        std::fabs(error) > config_.innovationGateSigma * std::sqrt(innovationVariance)) {
        ++current_.rejected;
        return RangeResult::Outlier;
    }
    std::array<double, 3> k {};
    for (int i = 0; i < 3; ++i) k[i] = ph[i] / innovationVariance;
    Pose next {current_.pose.x + k[0] * error, current_.pose.y + k[1] * error,
               wrap(current_.pose.heading + k[2] * error)};
    Matrix3 a {};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
        a[i][j] = (i == j ? 1.0 : 0.0) - k[i] * h[j];
    // Joseph form retains symmetry/positive covariance better than P=(I-KH)P.
    Matrix3 p = multiply(multiply(a, current_.covariance), transpose(a));
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) p[i][j] += k[i] * r * k[j];
    if (!finite(next) || !healthy(p)) {
        current_.valid = false;
        ++current_.rejected;
        return RangeResult::Invalid;
    }
    current_.pose = next;
    current_.covariance = p;
    ++current_.accepted;
    return RangeResult::Accepted;
}

Motion podMotion(double vertical, double horizontal, double turn,
                 double verticalOffset, double horizontalOffset, double dt) {
    // Stable sinc form, including arbitrarily small nonzero heading changes.
    const double chordScale = std::fabs(turn) < 1e-8 ? 1 - turn * turn / 24 :
        2 * std::sin(turn / 2) / turn;
    return {chordScale * (vertical + verticalOffset * turn),
            -chordScale * (horizontal + horizontalOffset * turn), turn, dt};
}
} // namespace skills_localization
