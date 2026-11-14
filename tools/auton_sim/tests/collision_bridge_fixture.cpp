#include "collision_bridge.hpp"
#include <iostream>
int main() {
    sim::CollisionBridge bridge;bridge.enable();
    try {
        const auto p=bridge.step(0,5,0,0,0,.1,0,0,1,1);
        std::cout<<"SUCCESS "<<p.x<<"\n";
    } catch(const std::exception& e) { std::cout<<"FAULT "<<e.what()<<"\n";return 3; }
}
