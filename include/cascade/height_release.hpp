#pragma once

#include <atomic>
#include <cstdint>

namespace cascade_bringup {
enum class ReleaseStatus { None, Pending, OpenCommanded, Superseded, Cancelled,
                           TimedOut, SensorFault, NotReached };

namespace detail {
// Request identity and result share one atomic word: an old sampler tick must
// never overwrite a replacement request's Pending state.
class ReleaseRecord {
  public:
    ReleaseStatus load() const { return static_cast<ReleaseStatus>(value_.load() & 15u); }
    void store(unsigned request, ReleaseStatus status) { value_.store(pack(request, status)); }
    bool finish(unsigned request, ReleaseStatus status) {
        auto expected = pack(request, ReleaseStatus::Pending);
        return value_.compare_exchange_strong(expected, pack(request, status));
    }
  private:
    static uint32_t pack(unsigned request, ReleaseStatus status) {
        return (uint32_t(request) << 4) | static_cast<uint32_t>(status);
    }
    std::atomic<uint32_t> value_{0};
};
} // namespace detail
} // namespace cascade_bringup
