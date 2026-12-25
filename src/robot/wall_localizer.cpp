#include "robot/wall_localizer.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "lemlib/chassis/chassis.hpp"
#include "main.h"
#include "robot/navigation_gate.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"

namespace wallloc {

namespace {

constexpr float DEG_TO_RAD = M_PI / 180.0f;
constexpr float MM_TO_IN = 1.0f / 25.4f;

struct Ray {
        float sx, sy; // sensor world position
        float dx, dy; // unit direction (compass: x = sin, y = cos)
};

Ray sensorRay(const cfg::DistanceMount& mount, float poseX, float poseY, float headingDeg) {
    const float theta = headingDeg * DEG_TO_RAD;
    const float c = std::cos(theta), s = std::sin(theta);
    // rotate the robot-frame mount offset (x right, y forward) into the field
    // frame (compass heading, clockwise positive)
    Ray r;
    r.sx = poseX + mount.x * c + mount.y * s;
    r.sy = poseY - mount.x * s + mount.y * c;
    const float beam = (headingDeg + mount.angle) * DEG_TO_RAD;
    r.dx = std::sin(beam);
    r.dy = std::cos(beam);
    return r;
}

/** squared distance from point p to segment a-b */
float segmentDistSq(float px, float py, float ax, float ay, float bx, float by) {
    const float abx = bx - ax, aby = by - ay;
    const float lenSq = abx * abx + aby * aby;
    float t = lenSq > 0 ? ((px - ax) * abx + (py - ay) * aby) / lenSq : 0;
    t = std::clamp(t, 0.0f, 1.0f);
    const float cx = ax + t * abx - px, cy = ay + t * aby - py;
    return cx * cx + cy * cy;
}

/** does the along-wall hit coordinate land inside a span (with margin), at a
 * blocked height? */
bool inSpan(float along, float lo, float hi, float bandLow, float bandHigh, float sensorHeight) {
    if (sensorHeight < bandLow || sensorHeight > bandHigh) return false;
    return along >= lo - cfg::OBSTRUCTION_EDGE_MARGIN && along <= hi + cfg::OBSTRUCTION_EDGE_MARGIN;
}

} // namespace

const char* statusLabel(Status s) {
    switch (s) {
        case Status::OK: return "OK";
        case Status::Disabled: return "--";
        case Status::NoReading: return "N/A";
        case Status::OutOfRange: return "RNG";
        case Status::LowConfidence: return "CONF";
        case Status::BadIncidence: return "ANG";
        case Status::ToggleSpan: return "TOG";
        case Status::Obstructed: return "OBS";
        case Status::BlockedByGoal: return "GOAL";
        case Status::OffField: return "OFF";
    }
    return "?";
}

namespace {
Observation readRange(const cfg::DistanceMount& mount, pros::Distance* sensor,
                      bool allowUnscoredCloseRange = false) {
    Observation obs;
    if (mount.port == 0 || sensor == nullptr) return obs;

    // --- 1. read + basic gates -------------------------------------------
    const int32_t rawMm = sensor->get_distance();
    if (rawMm == PROS_ERR || rawMm >= 9999 || rawMm <= 0) {
        obs.status = Status::NoReading;
        return obs;
    }
    const float d = rawMm * MM_TO_IN;
    obs.measured = d;
    if (d < cfg::DISTANCE_MIN_RANGE || d > cfg::DISTANCE_MAX_RANGE) {
        obs.status = Status::OutOfRange;
        return obs;
    }
    // PROS only provides meaningful confidence above 200 mm. The calibrated
    // dock is closer, so rely on its bounded pose/range and majority checks.
    if (!allowUnscoredCloseRange || rawMm > 200) {
        const int32_t conf = sensor->get_confidence();
        if (conf != PROS_ERR && conf < cfg::DISTANCE_MIN_CONFIDENCE) {
            obs.status = Status::LowConfidence;
            return obs;
        }
    }
    obs.status = Status::OK;
    return obs;
}
}

namespace {
// Every check of observe(), without the general wall-map switch. Callers decide
// whether that switch applies to them.
Observation observeChecked(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                           float poseY, float headingDeg, float maxIncidenceDeg, bool clearWallVerified) {
    Observation obs = readRange(mount, sensor);
    if (!obs.ok()) return obs;
    const float d = obs.measured;

    // --- 2. raycast to the nearest wall ----------------------------------
    const Ray ray = sensorRay(mount, poseX, poseY, headingDeg);
    // candidate walls: {wall, is x wall, wall coordinate, ray component}
    struct Cand {
            field::Wall wall;
            bool isX;
            float coord;
            float comp;
    };
    const Cand cands[4] = {
        {field::WALL_EAST, true, field::HALF, ray.dx},
        {field::WALL_WEST, true, -field::HALF, ray.dx},
        {field::WALL_NORTH, false, field::HALF, ray.dy},
        {field::WALL_SOUTH, false, -field::HALF, ray.dy},
    };
    float bestT = 1e9f;
    Cand best {field::WALL_NONE, false, 0, 0};
    for (const Cand& c : cands) {
        if (std::fabs(c.comp) < 1e-6f) continue;
        const float origin = c.isX ? ray.sx : ray.sy;
        const float t = (c.coord - origin) / c.comp;
        if (t <= 0 || t >= bestT) continue;
        // the hit must land within the field on the other axis (small slack
        // for sensors hanging slightly outside the tile grid)
        const float other = c.isX ? ray.sy + t * ray.dy : ray.sx + t * ray.dx;
        if (std::fabs(other) > field::HALF + 2.0f) continue;
        bestT = t;
        best = c;
    }
    if (best.wall == field::WALL_NONE) {
        obs.status = Status::OffField;
        return obs;
    }
    obs.wall = best.wall;

    // --- 3. incidence gate ------------------------------------------------
    // angle between the beam and the wall normal; comp is the cosine
    const float cosInc = std::fabs(best.comp);
    obs.incidence = std::acos(std::clamp(cosInc, 0.0f, 1.0f)) / DEG_TO_RAD;
    if (obs.incidence > maxIncidenceDeg) {
        obs.status = Status::BadIncidence;
        return obs;
    }

    // --- 4. obstruction checks at the predicted hit point ------------------
    // NOTE: the hit point is predicted from the *measured* distance, so the
    // check works even when the pose estimate is a few inches off.
    const float hitX = ray.sx + d * ray.dx;
    const float hitY = ray.sy + d * ray.dy;
    const float along = best.isX ? hitY : hitX; // along-wall coordinate

    // Toggles: centered on every wall (manual: one Toggle per Quadrant,
    // mounted on the Field Perimeter). Angled faces -> never trust.
    if (!clearWallVerified && inSpan(along, -field::TOGGLE_HALF_LENGTH, field::TOGGLE_HALF_LENGTH,
               field::TOGGLE_BAND_LOW, field::TOGGLE_BAND_HIGH, mount.height)) {
        obs.status = Status::ToggleSpan;
        return obs;
    }
    // Loaders + anything else registered against a wall
    for (const field::WallSpan& span : field::EXTRA_OBSTRUCTIONS) {
        if (clearWallVerified || span.wall != best.wall) continue;
        if (inSpan(along, span.lo, span.hi, span.bandLow, span.bandHigh, mount.height)) {
            obs.status = Status::Obstructed;
            return obs;
        }
    }
    // Goals: reject beams that pass through a goal footprint below its height
    for (const field::Goal& g : field::GOALS) {
        if (clearWallVerified || mount.height > g.height + 1.0f) continue; // verified clear or above goal
        const float distSq = segmentDistSq(g.x, g.y, ray.sx, ray.sy, hitX, hitY);
        if (distSq < g.radius * g.radius) {
            obs.status = Status::BlockedByGoal;
            return obs;
        }
    }

    // --- 5. invert to a robot-center coordinate ---------------------------
    // hit = mount + d * dir must equal the wall plane, so:
    //   pose = wallCoord - d * rayComponent - (sensor offset in field frame)
    const float mountComp = best.isX ? (ray.sx - poseX) : (ray.sy - poseY);
    obs.isX = best.isX;
    obs.value = best.coord - d * best.comp - mountComp;
    obs.sigma = cfg::kalman::R_BASE + cfg::kalman::R_PER_INCH * d +
                cfg::kalman::R_PER_DEG * obs.incidence;
    obs.status = Status::OK;
    return obs;
}
}

Observation observe(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                    float poseY, float headingDeg, float maxIncidenceDeg, bool clearWallVerified) {
    if (!robot::wallResetsConfigured()) return {};
    return observeChecked(mount, sensor, poseX, poseY, headingDeg, maxIncidenceDeg, clearWallVerified);
}

Observation observeMedian(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                          float poseY, float headingDeg, float maxIncidenceDeg, int samples,
                          int periodMs, bool clearWallVerified) {
    Observation last; // most recent attempt, for failure diagnostics
    Observation good; // most recent CLEAN attempt — carries axis/wall/sigma
    std::vector<float> values;
    values.reserve(samples);
    field::Wall wall = field::WALL_NONE;
    for (int i = 0; i < samples; i++) {
        if (i > 0) pros::delay(periodMs);
        Observation o = observe(mount, sensor, poseX, poseY, headingDeg, maxIncidenceDeg, clearWallVerified);
        last = o;
        if (!o.ok()) continue;
        if (wall == field::WALL_NONE) wall = o.wall;
        if (o.wall != wall) continue; // all samples must agree on the wall
        good = o;
        values.push_back(o.value);
    }
    // demand a majority of clean samples, otherwise report the last failure
    if ((int)values.size() < samples / 2 + 1) {
        if (last.ok()) last.status = Status::NoReading;
        return last;
    }
    std::sort(values.begin(), values.end());
    good.value = values[values.size() / 2];
    return good;
}

namespace {
template<class Read>
Observation sampleMean(Read read, int samples, int periodMs) {
    if (samples < 1 || periodMs < 0) return {Status::NoReading};

    Observation last, result;
    int accepted = 0;
    double rangeSum = 0, coordSum = 0, sigmaSum = 0;
    for (int i = 0; i < samples; i++) {
        if (i > 0) pros::delay(periodMs);
        last = read();
        if (!last.ok() || (accepted && last.wall != result.wall)) continue;
        result = last;
        ++accepted;
        rangeSum += last.measured;
        coordSum += last.value;
        sigmaSum += last.sigma;
    }
    if (accepted < samples / 2 + 1) {
        if (last.ok()) last.status = Status::NoReading;
        return last;
    }
    result.measured = rangeSum / accepted;
    // With one fixed pose/heading, wall inversion is affine in range.
    // Averaging the implied coordinates projects the raw range mean exactly.
    result.value = coordSum / accepted;
    result.sigma = sigmaSum / accepted;
    return result;
}
}

Observation observeMean(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                        float poseY, float headingDeg, float maxIncidenceDeg, int samples,
                        int periodMs, bool clearWallVerified) {
    if (!robot::wallResetsConfigured() || mount.port == 0 || sensor == nullptr) return {};
    return sampleMean([&] {
        return observe(mount, sensor, poseX, poseY, headingDeg, maxIncidenceDeg, clearWallVerified);
    }, samples, periodMs);
}

namespace {
// Both dock measurements share one surveyed reference pose and heading.
Observation observeDockAxis(const cfg::DistanceMount& mount, pros::Distance* sensor,
                            float poseX, float poseY, float headingDeg, float maxIncidenceDeg,
                            bool isX, float referenceRangeMm, float maxPriorYErrorIn,
                            float maxResultErrorIn) {
    using namespace cfg::skills_dock_reference;
    if (mount.port == 0 || sensor == nullptr || !std::isfinite(referenceRangeMm) ||
        referenceRangeMm <= 0) return {};
    if (!std::isfinite(poseX) || !std::isfinite(poseY) || !std::isfinite(headingDeg) ||
        std::fabs(poseX - referenceXIn) > maxPriorXErrorIn ||
        std::fabs(poseY - fieldYIn) > maxPriorYErrorIn) return {Status::OffField};
    const Ray ray = sensorRay(mount, poseX, poseY, headingDeg);
    const float normal = isX ? ray.dx : -ray.dy; // East (+X) or south (-Y).
    if (normal <= 0) return {Status::BadIncidence};
    const float incidence = std::acos(std::clamp(normal, 0.0f, 1.0f)) / DEG_TO_RAD;
    if (incidence > maxIncidenceDeg) return {Status::BadIncidence};
    auto result = sampleMean([&] { return readRange(mount, sensor, true); }, 5, 20);
    if (!result.ok()) return result;

    // Anchor the local reflection plane to the measured range at heading 0°.
    // This does not move the wall in the shared field model.
    const Ray reference = sensorRay(mount, referenceXIn, fieldYIn, 0);
    const float referenceCoord = isX ? referenceXIn : fieldYIn;
    const float referenceLens = isX ? reference.sx : reference.sy;
    const float referenceBeam = isX ? reference.dx : reference.dy;
    const float plane = referenceLens + referenceRangeMm * MM_TO_IN * referenceBeam;
    const float mountOffset = isX ? ray.sx - poseX : ray.sy - poseY;
    const float alongWall = isX ? ray.sy + result.measured * ray.dy : ray.sx + result.measured * ray.dx;
    result.isX = isX;
    result.wall = isX ? field::WALL_EAST : field::WALL_SOUTH;
    result.incidence = incidence;
    result.sigma = cfg::kalman::R_BASE + cfg::kalman::R_PER_INCH * result.measured +
                   cfg::kalman::R_PER_DEG * incidence;
    result.value = plane - mountOffset - result.measured * (isX ? ray.dx : ray.dy);
    if (std::fabs(result.value - referenceCoord) > maxResultErrorIn ||
        std::fabs(alongWall) > field::HALF) result.status = Status::OutOfRange;
    return result;
}
}

Observation observeRightDockX(pros::Distance* sensor, float poseX, float poseY,
                              float headingDeg, float maxIncidenceDeg) {
    using namespace cfg::right_dock_reset;
    return observeDockAxis(cfg::DISTANCE_SENSORS[cfg::DS_RIGHT], sensor, poseX, poseY,
                           headingDeg, maxIncidenceDeg, true, referenceRangeMm,
                           maxPriorYErrorIn, maxResultXErrorIn);
}

Observation observeBackDockY(pros::Distance* sensor, float poseX, float poseY,
                             float headingDeg, float maxIncidenceDeg) {
    using namespace cfg::back_dock_reset;
    return observeDockAxis(cfg::DISTANCE_SENSORS[cfg::DS_BACK], sensor, poseX, poseY,
                           headingDeg, maxIncidenceDeg, false, referenceRangeMm,
                           maxPriorYErrorIn, maxResultYErrorIn);
}

Observation observeFrontStartY(pros::Distance* sensor, float poseX, float poseY,
                               float headingDeg, float maxIncidenceDeg) {
    const auto& mount = cfg::DISTANCE_SENSORS[cfg::DS_FRONT];
    if (mount.port == 0 || sensor == nullptr) return {};
    auto result = sampleMean([&] {
        return observeChecked(mount, sensor, poseX, poseY, headingDeg, maxIncidenceDeg, false);
    }, 5, 20);
    // Only a south-wall Y fix is wanted here; anything else is not this start.
    if (result.ok() && (result.isX || result.wall != field::WALL_SOUTH)) result.status = Status::OffField;
    return result;
}

Observation observeRightWallY(pros::Distance* sensor, float poseX, float poseY,
                              float headingDeg, float maxIncidenceDeg) {
    const auto& mount = cfg::DISTANCE_SENSORS[cfg::DS_RIGHT];
    if (mount.port == 0 || sensor == nullptr) return {};
    auto result = sampleMean([&] {
        return observeChecked(mount, sensor, poseX, poseY, headingDeg, maxIncidenceDeg, false);
    }, 5, 20);
    // Only a Y fix (south or north wall) is wanted; an east/west hit is the wrong heading for this.
    if (result.ok() && result.isX) result.status = Status::OffField;
    return result;
}

Observation observeLeftWallY(pros::Distance* sensor, float poseX, float poseY,
                             float headingDeg, float maxIncidenceDeg) {
    const auto& mount = cfg::DISTANCE_SENSORS[cfg::DS_LEFT];
    if (mount.port == 0 || sensor == nullptr) return {};
    auto result = sampleMean([&] {
        return observeChecked(mount, sensor, poseX, poseY, headingDeg, maxIncidenceDeg, false);
    }, 5, 20);
    // Only a Y fix (south or north wall) is wanted; an east/west hit is the wrong heading for this.
    if (result.ok() && result.isX) result.status = Status::OffField;
    return result;
}

void observeAllWalls(float poseX, float poseY, float headingDeg, float maxIncidenceDeg,
                     ResetReport& report, int samples, int periodMs) {
    report = {};
    if (samples < 1 || periodMs < 0) return;
    pros::Distance* sensors[cfg::DS_COUNT] = {};
    Observation last[cfg::DS_COUNT], good[cfg::DS_COUNT];
    int accepted[cfg::DS_COUNT] = {};
    double rangeSum[cfg::DS_COUNT] = {}, coordSum[cfg::DS_COUNT] = {}, sigmaSum[cfg::DS_COUNT] = {};
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        if (cfg::DISTANCE_SENSORS[i].port == 0) continue;
        sensors[i] = robot::distanceSensor(i);
        if (sensors[i] != nullptr) report.sensorMask |= maskOf(i);
    }
    for (int s = 0; s < samples; s++) {
        if (s > 0) pros::delay(periodMs);
        for (int i = 0; i < cfg::DS_COUNT; i++) {
            if (sensors[i] == nullptr) continue;
            last[i] = observeChecked(cfg::DISTANCE_SENSORS[i], sensors[i], poseX, poseY, headingDeg,
                                     maxIncidenceDeg, false);
            if (!last[i].ok() || (accepted[i] && last[i].wall != good[i].wall)) continue;
            good[i] = last[i];
            ++accepted[i];
            rangeSum[i] += last[i].measured;
            coordSum[i] += last[i].value;
            sigmaSum[i] += last[i].sigma;
        }
    }
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        if (sensors[i] == nullptr) continue;
        if (accepted[i] < samples / 2 + 1) {
            if (last[i].ok()) last[i].status = Status::NoReading;
            report.observations[i] = last[i];
            continue;
        }
        good[i].measured = rangeSum[i] / accepted[i];
        good[i].value = coordSum[i] / accepted[i];
        good[i].sigma = sigmaSum[i] / accepted[i];
        report.observations[i] = good[i];
    }
}

int resetFromWalls(uint8_t mask, float maxIncidenceDeg, int samples, int periodMs, bool clearWallVerified,
                   ResetReport* report) {
    if (report) {
        *report = {};
        report->sensorMask = mask;
    }
    if (!robot::navigationReady() || !robot::wallResetsConfigured()) return 0;
    const lemlib::Pose pose = chassis.getPose();

    // weighted mean per axis over every sensor that produced a clean median
    float sumW[2] = {0, 0}; // [0] = x, [1] = y
    float sumWV[2] = {0, 0};
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        if (!(mask & maskOf(i))) continue;
        Observation o = observeMedian(cfg::DISTANCE_SENSORS[i], robot::distanceSensor(i), pose.x,
                                      pose.y, pose.theta, maxIncidenceDeg, samples, periodMs, clearWallVerified);
        if (report) report->observations[i] = o;
        if (!o.ok()) continue;
        const float w = 1.0f / (o.sigma * o.sigma);
        const int axis = o.isX ? 0 : 1;
        sumW[axis] += w;
        sumWV[axis] += w * o.value;
    }

    int corrected = 0;
    float newX = pose.x, newY = pose.y;
    if (sumW[0] > 0) {
        newX = sumWV[0] / sumW[0];
        corrected++;
    }
    if (sumW[1] > 0) {
        newY = sumWV[1] / sumW[1];
        corrected++;
    }
    if (corrected > 0) chassis.setPose(newX, newY, pose.theta);
    return corrected;
}

} // namespace wallloc
