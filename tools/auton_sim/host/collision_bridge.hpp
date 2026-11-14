#pragma once
// Simulator-only synchronous transport; never compiled into PROS firmware.
#include <cmath>
#include <cstdio>
#include <csignal>
#include <chrono>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
namespace sim {
struct CollisionPose { double x,y,heading,vx,vy,omega; };
class CollisionBridge {
    FILE* requests=nullptr;unsigned sequence=0;
public:
    bool enabled=false;
    void enable(){enabled=true;std::signal(SIGPIPE,SIG_IGN);}
    CollisionPose step(unsigned t,unsigned dt,double x,double y,double heading,
                       double dx,double dy,double dh,int line,int motion) {
        if(!requests)requests=fdopen(3,"w");
        if(!requests)throw std::runtime_error("Collision pipes unavailable; no collision-free fallback");
        const unsigned seq=++sequence;
        if(std::fprintf(requests,"%u %u %u %.12g %.12g %.12g %.12g %.12g %.12g %d %d\n",
            seq,t,dt,x,y,heading,dx,dy,dh,line,motion)<0||std::fflush(requests)!=0)
            throw std::runtime_error("Collision request pipe closed");
        char row[2048]{};
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
        size_t used=0;
        // A partial line must not bypass the watchdog by blocking in fgets().
        for(;;){
            const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-std::chrono::steady_clock::now()).count();
            pollfd fd{4,POLLIN,0};
            if(remaining<=0||poll(&fd,1,static_cast<int>(remaining))<=0)throw std::runtime_error("Collision response timed out");
            const auto got=::read(4,row+used,sizeof(row)-1-used);
            if(got<=0)throw std::runtime_error("Collision response pipe closed");
            used+=got;
            const auto newline=std::string(row,used).find('\n');
            if(newline!=std::string::npos){
                if(newline+1!=used)throw std::runtime_error("Unexpected extra collision response");
                row[newline]=0;break;
            }
            if(used+1>=sizeof(row))throw std::runtime_error("Collision response too long");
        }
        if(std::string(row).rfind("ERR ",0)==0)throw std::runtime_error(std::string(row+4));
        CollisionPose result{};unsigned returned=0,count=0;double depth=0;char extra=0;
        const int n=std::sscanf(row,"OK %u %lf %lf %lf %lf %lf %lf %u %lf %c",&returned,
            &result.x,&result.y,&result.heading,&result.vx,&result.vy,&result.omega,&count,&depth,&extra);
        if(n!=9||returned!=seq||!std::isfinite(result.x)||!std::isfinite(result.y)||!std::isfinite(result.heading)||
           !std::isfinite(result.vx)||!std::isfinite(result.vy)||!std::isfinite(result.omega)||!std::isfinite(depth)||depth<0||depth>.1||count>302)
            throw std::runtime_error("Invalid collision response");
        return result;
    }
    ~CollisionBridge(){if(requests)std::fclose(requests);if(enabled)::close(4);}
};
}
