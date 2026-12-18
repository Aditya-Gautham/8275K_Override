#include "robot/cascade_capture.hpp"
#include <cassert>
#include <memory>
#include <cstdio>
using namespace cascade_capture;
int main() {
    auto store=std::make_unique<Store>();
    Sample s;s.timeMs=100;s.rawDegrees=42;store->append(s);
    assert(store->chunk(0).run==1 && store->chunk(0).count==1);
    assert(store->chunk(0).samples[0].rawDegrees==42);
    s.rawDegrees=99;assert(store->chunk(0).samples[0].rawDegrees==42); // Owns copy.
    s.timeMs=30099;store->append(s,2);
    assert(store->active()==0 && store->chunk(0).dropped==2);
    s.timeMs=30100;store->append(s);
    assert(store->active()==1 && store->chunk(0).ended);
    assert(store->chunk(1).run==2 && store->chunk(1).count==1);
    s.timeMs=60100;store->append(s);
    assert(store->active()==0 && store->chunk(0).run==3);
    assert(store->chunk(0).count==1 && store->chunk(0).dropped==0);
    assert(store->chunk(0).replacements==1 && store->chunk(1).run==2 && store->chunk(1).ended);
    for(unsigned i=0;i<capacity+10;++i)store->append(s);
    assert(store->chunk(0).count==capacity && store->chunk(0).dropped==11);
    auto wrapped=std::make_unique<Store>();s.timeMs=0xfffffff0u;wrapped->append(s);
    s.timeMs+=30000;wrapped->append(s);
    assert(wrapped->chunk(0).ended && wrapped->chunk(1).run==2);
    std::puts("Cascade capture: owned snapshots, 30s chunks, retained previous run, loss counts and timestamp wrap: PASS");
}
