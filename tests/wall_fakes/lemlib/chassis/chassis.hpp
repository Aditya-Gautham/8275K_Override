#pragma once
namespace lemlib {
struct Pose { float x,y,theta; };
class Chassis {
public:
    Pose pose{0,0,0};
    unsigned writes=0;
    Pose getPose() { return pose; }
    void setPose(float x,float y,float theta) { pose={x,y,theta}; ++writes; }
};
}
