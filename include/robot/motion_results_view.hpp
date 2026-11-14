#pragma once
#include <algorithm>
#include <cstdio>
#include <cstring>
#include "robot/motion_types.hpp"

// Read-only display formatting. Full motion outcomes/measurements stay intact.
namespace motion_results_view {
inline constexpr int perPage=8, rowY=64, rowHeight=14;
// Reserve two bottom lines for independently paged reset evidence.
inline constexpr int resetTop=177, resetPairsY=194, resetPreviousLeft=374,
    resetPreviousRight=421, resetNextLeft=429, resetNextRight=477, resetBottom=191;
inline constexpr int numberX=6, motionX=32, targetX=112, statusX=384;
inline constexpr int pagerTop=209, pagerBottom=239, previousLeft=280, previousRight=345,
    nextLeft=408, nextRight=477, pageLabelX=355;
// UI-owned state only. Follow the active row until the operator browses;
// retain their page through completion/disable and reset on a new run.
class Pagination {
    unsigned run_=0;
    int page_=0,pages_=1;
    bool follow_=true;
  public:
    void sync(unsigned run,int count,bool running,int active) {
        if(run!=run_) {run_=run;page_=0;follow_=true;}
        pages_=std::max(1,(count+perPage-1)/perPage);
        page_=std::clamp(page_,0,pages_-1);
        if(follow_&&running&&active>=0) page_=std::clamp(active/perPage,0,pages_-1);
    }
    void move(int delta) {
        const int next=std::clamp(page_+delta,0,pages_-1);
        if(next!=page_) {page_=next;follow_=false;}
    }
    int page() const {return page_;}
    int pages() const {return pages_;}
};
enum class Tone { Pending, Running, Good, Timeout, Fault };
struct Row {
    char motion[8]{},target[32]{},status[8]{};
    Tone tone=Tone::Pending;
};
inline void number(char (&out)[12],float value) {
    if(!std::isfinite(value)) {std::strcpy(out,"?");return;}
    // Hundredths for fractional targets; omit unnecessary trailing zeros.
    std::snprintf(out,sizeof(out),"%.2f",value==0?0:value);
    if(char* dot=std::strchr(out,'.')) {
        char* end=out+std::strlen(out)-1;
        while(end>dot&&*end=='0') *end--='\0';
        if(end==dot) *end='\0';
    }
}
inline Row format(const motiontest::MotionResult& result) {
    Row row;const auto& request=result.request;
    if(request.kind==motiontest::Kind::Swing) {
        std::strcpy(row.motion,"SWING");
        std::strcpy(row.target,request.lockedSide==0?"LEFT":request.lockedSide==1?"RIGHT":"?");
    } else if(request.kind==motiontest::Kind::Turn && request.aimAtPoint) {
        std::strcpy(row.motion,"TURN");char x[12],y[12];number(x,request.target.x);number(y,request.target.y);
        std::snprintf(row.target,sizeof(row.target),"%s (%s, %s)",request.aimForwards?"to":"back to",x,y);
    } else if(request.kind==motiontest::Kind::Turn) {
        std::strcpy(row.motion,"TURN");char heading[12];number(heading,request.target.heading);
        std::snprintf(row.target,sizeof(row.target),"%s deg",heading);
    } else {
        std::strcpy(row.motion,request.kind==motiontest::Kind::Path?"PATH":"MOVE");char x[12],y[12];number(x,request.target.x);number(y,request.target.y);
        std::snprintf(row.target,sizeof(row.target),"(%s, %s)",x,y);
    }
    if(result.exit==motiontest::Exit::Pending) std::strcpy(row.status,"--");
    else if(result.exit==motiontest::Exit::Running) {std::strcpy(row.status,"RUN");row.tone=Tone::Running;}
    else if(motiontest::validExit(result.exit)) {std::strcpy(row.status,"GOOD");row.tone=Tone::Good;}
    else if(result.exit==motiontest::Exit::TimedOut) {std::strcpy(row.status,"TIMEOUT");row.tone=Tone::Timeout;}
    // Compact FAULT also covers cancelled/skipped work. The exact exit remains
    // available in MotionResult; this is not reclassification of sensor health.
    else {std::strcpy(row.status,"FAULT");row.tone=Tone::Fault;}
    return row;
}
} // namespace motion_results_view
