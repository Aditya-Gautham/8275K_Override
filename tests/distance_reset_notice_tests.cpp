// Pure Brain reset-history tests; no device reads or physical accuracy claims.
#include <cassert>
#include <cstring>
#include <cstdio>
#include <limits>
#include "robot/distance_reset_notice.hpp"
#include "robot/motion_results_view.hpp"

int main() {
    using namespace distance_reset_notice;
    namespace layout=motion_results_view;
    static_assert(layout::perPage==8);
    static_assert(layout::rowY+(layout::perPage-1)*layout::rowHeight+layout::rowHeight-2<175);
    static_assert(layout::resetTop>=177 && layout::resetBottom<layout::resetPairsY);
    static_assert(layout::resetPairsY+12<layout::pagerTop);
    Queue queue;
    Event event{}; event.run=7; event.acceptedAxes=3;
    Event received{};
    assert(!queue.pop(received) && queue.dropped()==0);
    for(int i=0;i<64;++i) {event.x=float(i); assert(queue.publish(event));}
    event.x=999; assert(!queue.publish(event) && queue.dropped()==1);
    for(int i=0;i<64;++i) {
        assert(queue.pop(received) && received.x==float(i) && received.run==7);
    }
    assert(!queue.pop(received));
    // Freed capacity is immediately reusable and repeated ring wrap preserves FIFO.
    for(int i=0;i<200;++i) {
        event.x=float(i); assert(queue.publish(event));
        assert(queue.pop(received) && received.x==float(i));
    }
    assert(queue.dropped()==1);

    History history; history.sync(7);
    assert(history.count()==0 && history.selected()==nullptr && history.omitted()==0);
    for(int i=0;i<3;++i) {event.x=float(i); history.append(event);}
    assert(history.count()==3 && history.index()==2 && history.selected()->x==2);
    history.move(-1); assert(history.index()==1 && history.selected()->x==1);
    event.x=3; history.append(event); // Incoming reset must not steal a manually viewed entry.
    assert(history.count()==4 && history.index()==1 && history.selected()->x==1);
    history.move(-100); assert(history.index()==0);
    history.move(100); assert(history.index()==3);
    history.sync(7); assert(history.count()==4); // Same-run UI refresh retains history.

    history.sync(8); event.run=8;
    for(int i=0;i<64;++i) {event.x=float(i); history.append(event);}
    assert(history.count()==64 && history.index()==63 && history.omitted()==0);
    history.move(-62); assert(history.selected()->x==1 && history.index()==1);
    event.x=64; history.append(event);
    assert(history.count()==64 && history.omitted()==1 && history.selected()->x==1 && history.index()==0);
    event.x=65; history.append(event); // Selected oldest entry was evicted: show oldest retained.
    assert(history.omitted()==2 && history.selected()->x==2 && history.index()==0);
    history.sync(9);
    assert(history.count()==0 && history.omitted()==0 && history.selected()==nullptr);
    history.append(event); assert(history.count()==0); // Discard stale queued prior-run reports.
    event.run=9; event.x=42; history.append(event);
    assert(history.count()==1 && history.selected()->x==42);

    // Applied position is distinct from the signed correction, including negative Y.
    event.x=59.5f; event.y=-11.3f; event.dx=.25f; event.dy=-.5f; event.acceptedAxes=3;
    auto row=format(event);
    assert(std::strstr(row.pairs,"59.50") && std::strstr(row.pairs,"-11.30"));
    assert(std::strstr(row.pairs,"+0.25") && std::strstr(row.pairs,"-0.50"));
    assert(std::strstr(row.status,"XY"));
    assert(std::strlen(row.pairs)<sizeof(row.pairs) && std::strlen(row.status)<sizeof(row.status));

    wallloc::ResetReport report;
    report.sensorMask=wallloc::maskOf(cfg::DS_BACK)|wallloc::maskOf(cfg::DS_RIGHT);
    report.observations[cfg::DS_BACK].status=wallloc::Status::OK;
    report.observations[cfg::DS_BACK].isX=false;
    report.observations[cfg::DS_RIGHT].status=wallloc::Status::OK;
    report.observations[cfg::DS_RIGHT].isX=true;
    // Rejected X keeps the already-applied X and zero correction; Y remains accepted.
    event.acceptedAxes=2; event.dx=0; event.rejections=encode(report,true,false);
    row=format(event);
    assert(std::strstr(row.pairs,"+0.00") && std::strstr(row.pairs,"-0.50"));
    assert(std::strstr(row.status,"Y") && std::strstr(row.status,"R:") && std::strstr(row.status,"JUMP>6"));
    event.acceptedAxes=0; event.dy=0;
    report.observations[cfg::DS_BACK].status=wallloc::Status::NoReading;
    event.rejections=encode(report,true,false); row=format(event);
    assert(std::strstr(row.status,"SKIPPED") && std::strstr(row.status,"B:") && std::strstr(row.status,"N/A"));
    assert(std::strstr(row.status,"R:") && std::strstr(row.status,"JUMP>6"));
    // Unselected sensor defaults are not rejections; accepted resets clear their own reasons.
    report.observations[cfg::DS_BACK].status=wallloc::Status::OK;
    assert(encode(report,false,false)==0);
    event.rejections=0; event.acceptedAxes=1; row=format(event);
    assert(std::strstr(row.status,"X") && !std::strstr(row.status,"Y"));
    event.acceptedAxes=0; event.dx=-0.0f; row=format(event);
    assert(std::strstr(row.status,"NO CHANGE") && !std::strstr(row.pairs,"-0.00"));
    event.x=std::numeric_limits<float>::quiet_NaN(); row=format(event);
    assert(std::strstr(row.pairs,"?") && !std::strstr(row.pairs,"nan"));
    std::puts("Brain distance reset history: FIFO, bounds, browsing, new runs and applied XY/delta PASS");
}
