#pragma once
// Game-neutral geometry/parser for the team's owned LemLib path follower.
// Based on LemLib's pursuit.cpp (MIT) and its credited Dawgma pure-pursuit paper:
// https://www.chiefdelphi.com/uploads/default/original/3X/b/e/be0e06de00e07db66f97686505c3f4dde2e332dc.pdf
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string_view>
#include <vector>

namespace lemlib::pursuit {
inline constexpr std::size_t maxPoints = 2048, maxBytes = 1024 * 1024;
struct Point { float x = 0, y = 0, speed = 0; }; // inches; speed is 0..127 motor command, NOT heading.
struct Path {
    std::vector<Point> points;
    std::size_t stopIndex = 0; // First zero-speed point; later zero-speed points are lookahead extensions.
    bool valid() const {
        if (points.size() < 2 || points.size() > maxPoints || !stopIndex || stopIndex >= points.size()) return false;
        bool travel = false;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const auto& p = points[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.speed) ||
                p.speed < 0 || p.speed > 127 || (i < stopIndex ? p.speed == 0 : p.speed != 0)) return false;
            if (i && i <= stopIndex && std::hypot(p.x-points[i-1].x,p.y-points[i-1].y) > 0.0001f) travel = true;
        }
        return travel;
    }
    Point endpoint() const { return points[stopIndex]; }
};
struct Parsed { std::shared_ptr<const Path> path; const char* error = nullptr; };
struct FollowOptions {
    bool forwards = true; // Which end of the ROBOT leads; does not reorder points.
    bool reverseOrder = false; // End-to-start traversal of the same asset.
    float reverseDeceleration = 127; // Provisional output-profile cap, not physical in/s^2.
    float maxSpeed = 127; // Maximum magnitude on either drive side (0–127 scale).
    float minSpeed = 0; // Floor on the travel profile, before slew and curvature mixing.
    float earlyExitRange = 0; // Inches; with minSpeed > 0, exit in the final path segment range.
};

inline Parsed reversed(const Path& source, float deceleration = 127) {
    if (!source.valid() || !std::isfinite(deceleration) || deceleration <= 0 ||
        source.stopIndex + 3 > maxPoints) return {{},"Invalid reverse path or slowdown cap"};
    auto path = std::make_shared<Path>();
    path->points.reserve(source.stopIndex+3);
    const auto end = source.points.front();
    for (std::size_t i=0;i<=source.stopIndex;++i) {
        auto p=source.points[source.stopIndex-i];
        if (i==source.stopIndex) p.speed=0;
        else {
            if (i==0) p.speed=source.points[source.stopIndex-1].speed;
            p.speed=std::min(p.speed,std::sqrt(2*deceleration*std::hypot(end.x-p.x,end.y-p.y)));
        }
        path->points.push_back(p);
    }
    path->stopIndex=source.stopIndex;
    path->points.push_back(path->endpoint());
    // Discard the old terminal extension. Extend the NEW endpoint along its
    // outward tangent, tolerating repeated initial coordinates in the source.
    std::size_t next=1;
    while (next<source.stopIndex && std::hypot(end.x-source.points[next].x,end.y-source.points[next].y)<=.0001f) ++next;
    const float dx=end.x-source.points[next].x,dy=end.y-source.points[next].y,len=std::hypot(dx,dy);
    if (!std::isfinite(len) || len<=.0001f) return {{},"No return-path terminal tangent"};
    path->points.push_back({end.x+20*dx/len,end.y+20*dy/len,0});
    if (!path->valid()) return {{},"Invalid return-path geometry or speeds"};
    return {path,nullptr}; // Own the copy; never mutate the shared source asset.
}

inline std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front()==' ' || s.front()=='\t' || s.front()=='\r')) s.remove_prefix(1);
    while (!s.empty() && (s.back()==' ' || s.back()=='\t' || s.back()=='\r')) s.remove_suffix(1);
    return s;
}
inline Parsed parse(const char* bytes, std::size_t size) {
    if (!bytes || !size || size > maxBytes) return {{},"Missing or oversized path asset"};
    auto path = std::make_shared<Path>();
    path->points.reserve(256);
    bool ended = false, stopped = false;
    std::string_view data(bytes,size);
    while (!data.empty()) {
        const auto newline = data.find('\n');
        auto line = trim(data.substr(0,newline));
        data = newline == std::string_view::npos ? std::string_view{} : data.substr(newline+1);
        if (line.empty()) continue;
        if (line == "endData") { ended = true; break; } // Jerry editor metadata is not robot path data.
        if (line.size() >= 128 || line.find('\0') != std::string_view::npos || path->points.size() >= maxPoints)
            return {{},"Path row too long or too many points"};
        char row[128]{}; std::memcpy(row,line.data(),line.size()); char* cursor = row;
        float numbers[3];
        for (int i=0;i<3;++i) {
            char* end = nullptr; numbers[i] = std::strtof(cursor,&end);
            if (end == cursor || !std::isfinite(numbers[i])) return {{},"Invalid path number"};
            while (*end==' ' || *end=='\t' || *end=='\r') ++end;
            if ((i<2 && *end!=',') || (i==2 && *end!='\0')) return {{},"Expected exactly x, y, speed"};
            cursor = i<2 ? end+1 : end;
        }
        if (numbers[2] < 0 || numbers[2] > 127 || (stopped && numbers[2] != 0))
            return {{},"Speed must be 0..127; positive speed after the endpoint is invalid"};
        if (numbers[2] == 0 && !stopped) { path->stopIndex=path->points.size(); stopped=true; }
        path->points.push_back({numbers[0],numbers[1],numbers[2]});
    }
    if (!ended || !stopped || !path->valid()) return {{},"Need a moving path, zero-speed endpoint, and endData"};
    return {path,nullptr}; // Owned immutable points survive the caller's asset/string lifetime.
}
inline float distance(Point a, Point b) { return std::hypot(a.x-b.x,a.y-b.y); }
inline std::size_t firstSampleInTail(const Path& path, float range) {
    std::size_t i=path.stopIndex;
    float remaining=0;
    for (; i>0; --i) {
        remaining+=distance(path.points[i],path.points[i-1]);
        if (remaining>range) break;
    }
    return i;
}
inline std::size_t closest(const Path& path, Point pose, std::size_t previous) {
    auto best = std::min(previous,path.stopIndex);
    float bestDistance=distance(pose,path.points[best]);
    for (auto i=best+1;i<=path.stopIndex;++i) {
        const float d=distance(pose,path.points[i]);
        if (d < bestDistance) { bestDistance=d; best=i; }
    }
    return best; // Monotonic progress; never select the exporter-added ghost endpoint.
}
inline float intersection(Point a, Point b, Point center, float radius) {
    const float dx=b.x-a.x,dy=b.y-a.y,fx=a.x-center.x,fy=a.y-center.y;
    const float aa=dx*dx+dy*dy,bb=2*(fx*dx+fy*dy),cc=fx*fx+fy*fy-radius*radius;
    const float discriminant=bb*bb-4*aa*cc;
    if (aa<=1e-10f || discriminant<0 || !std::isfinite(discriminant)) return -1;
    const float root=std::sqrt(discriminant),far=(-bb+root)/(2*aa),near=(-bb-root)/(2*aa);
    return far>=0 && far<=1 ? far : near>=0 && near<=1 ? near : -1;
}
inline Point lookahead(const Path& path, Point pose, std::size_t closestIndex,
                       std::size_t& segment, float radius) {
    for (auto i=std::max(closestIndex,segment);i+1<path.points.size();++i) {
        const auto a=path.points[i],b=path.points[i+1];
        const float t=intersection(a,b,pose,radius);
        if (t>=0) { segment=i; return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),0}; }
    }
    return path.points[std::min(closestIndex+1,path.stopIndex)];
}
inline float curvature(Point pose, float compassRadians, Point target) {
    const float dx=target.x-pose.x,dy=target.y-pose.y,d2=dx*dx+dy*dy;
    if (d2<=1e-10f) return 0;
    return 2*(dx*std::cos(compassRadians)-dy*std::sin(compassRadians))/d2;
}
struct Output { float left, right; };
inline Output wheelCommands(float speed, float curve, float trackWidth, bool forwards, float maxSpeed=127) {
    float left=speed*(1+curve*trackWidth/2),right=speed*(1-curve*trackWidth/2);
    const float ratio=std::max(std::fabs(left),std::fabs(right))/maxSpeed;
    if (ratio>1) { left/=ratio; right/=ratio; }
    return forwards ? Output{left,right} : Output{-right,-left};
}
} // namespace lemlib::pursuit
