#pragma once
namespace lemlib {
struct TrackingWheel {
    float offset;
    float inches = 0;
    int getType() const { return 0; }
    float getOffset() const { return offset; }
    float getDistanceTraveled() const { return inches; }
};
}
