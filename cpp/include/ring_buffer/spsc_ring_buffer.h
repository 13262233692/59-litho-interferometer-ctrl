#ifndef RING_BUFFER_SPSC_RING_BUFFER_H
#define RING_BUFFER_SPSC_RING_BUFFER_H

#include "interferometer_bridge.h"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace litho {

static constexpr size_t RING_BUFFER_CAPACITY = 4096;
static constexpr size_t CACHE_LINE_SIZE = 64;

class alignas(64) SPSCRingBuffer {
public:
    SPSCRingBuffer() noexcept;
    ~SPSCRingBuffer() = default;

    SPSCRingBuffer(const SPSCRingBuffer&) = delete;
    SPSCRingBuffer& operator=(const SPSCRingBuffer&) = delete;

    bool try_push(const InterferometerFrame& frame) noexcept;
    bool try_pop(InterferometerFrame& frame) noexcept;

    size_t size() const noexcept;
    bool empty() const noexcept;
    bool full() const noexcept;

    void reset() noexcept;

    size_t capacity() const noexcept { return RING_BUFFER_CAPACITY; }

    uint64_t push_count() const noexcept { return push_count_.load(std::memory_order_relaxed); }
    uint64_t pop_count() const noexcept { return pop_count_.load(std::memory_order_relaxed); }

    InterferometerFrame* buffer() noexcept { return slots_; }
    const InterferometerFrame* buffer() const noexcept { return slots_; }

    static size_t memory_size() noexcept {
        return sizeof(SPSCRingBuffer);
    }

private:
    InterferometerFrame slots_[RING_BUFFER_CAPACITY];

    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> head_{0};
    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> tail_{0};

    std::atomic<uint64_t> push_count_{0};
    std::atomic<uint64_t> pop_count_{0};
};

}
#endif
