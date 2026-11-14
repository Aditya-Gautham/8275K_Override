#pragma once
#include <algorithm>
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace sim {
// Host-only cooperative worker: route and motion never access simulation state
// concurrently. Motion runs until pros::delay(), then parks; only the route
// advances virtual time and resumes it. No wall-clock timing affects playback.
class AsyncMotion {
    std::mutex mutex;
    std::condition_variable changed;
    std::thread worker;
    bool sleeping=false, done=true, resume=false, stopping=false;
    unsigned wake=0;
    std::exception_ptr failure;
    inline static thread_local bool workerContext=false;

    void awaitYield() {
        std::unique_lock lock(mutex);
        changed.wait(lock,[&]{return sleeping||done;});
        if(!done)return;
        const auto error=failure;
        lock.unlock();worker.join();
        if(error)std::rethrow_exception(error);
    }
public:
    ~AsyncMotion() { cancel(); }
    static bool onWorker() { return workerContext; }
    bool active() { std::lock_guard lock(mutex);return !done; }
    void start(std::function<void()> action) {
        if(worker.joinable())throw std::runtime_error("Previous host motion was not drained");
        sleeping=resume=stopping=false;done=false;failure=nullptr;
        worker=std::thread([this,action]{
            workerContext=true;
            try { action(); } catch(...) { failure=std::current_exception(); }
            std::lock_guard lock(mutex);done=true;sleeping=false;changed.notify_all();
        });
        awaitYield();
    }
    void sleep(unsigned now,unsigned ms) {
        std::unique_lock lock(mutex);
        wake=now+std::max(1u,ms);sleeping=true;resume=false;changed.notify_all();
        changed.wait(lock,[&]{return resume||stopping;});
        if(stopping)throw std::runtime_error("Host asynchronous motion cancelled");
    }
    unsigned nextStep(unsigned now,unsigned step) {
        std::lock_guard lock(mutex);
        return sleeping?std::min(step,wake-now):step;
    }
    void tick(unsigned now) {
        {
            std::lock_guard lock(mutex);
            if(!sleeping||now<wake)return;
            sleeping=false;resume=true;changed.notify_all();
        }
        awaitYield();
    }
    void cancel() {
        if(!worker.joinable())return;
        {std::lock_guard lock(mutex);stopping=true;changed.notify_all();}
        worker.join();
    }
};
}
