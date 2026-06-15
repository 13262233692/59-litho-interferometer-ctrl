#ifndef RING_BUFFER_SPSC_RING_BUFFER_H
#define RING_BUFFER_SPSC_RING_BUFFER_H

#include "interferometer_bridge.h"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace litho {

static constexpr size_t RING_BUFFER_CAPACITY = 4096;
static constexpr size_t CACHE_LINE_SIZE = 64;
static constexpr uint32_t SLOT_VERSION_INIT = 0u;

struct alignas(CACHE_LINE_SIZE) LockFreeSlot {
    alignas(CACHE_LINE_SIZE) std::atomic<uint32_t> version_begin{SLOT_VERSION_INIT};
    uint32_t pad_begin[13];

    InterferometerFrame frame;

    uint32_t pad_end[14];
    alignas(CACHE_LINE_SIZE) std::atomic<uint32_t> version_end{SLOT_VERSION_INIT};
};

static_assert(sizeof(LockFreeSlot) == 512, "LockFreeSlot must be exactly 512 bytes to prevent false sharing");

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

    uint64_t push_count() const noexcept {
        return push_count_.load(std::memory_order_acquire);
    }
    uint64_t pop_count() const noexcept {
        return pop_count_.load(std::memory_order_acquire);
    }

    uint64_t torn_writes_detected() const noexcept {
        return torn_writes_.load(std::memory_order_acquire);
    }
    uint64_t crc_mismatches_detected() const noexcept {
        return crc_mismatches_.load(std::memory_order_acquire);
    }

    LockFreeSlot* slots() noexcept { return slots_; }
    const LockFreeSlot* slots() const noexcept { return slots_; }

    static size_t memory_size() noexcept {
        return sizeof(SPSCRingBuffer);
    }

private:
    LockFreeSlot slots_[RING_BUFFER_CAPACITY];

    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> head_{0};
    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> tail_{0};

    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> push_count_{0};
    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> pop_count_{0};
    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> torn_writes_{0};
    alignas(CACHE_LINE_SIZE) std::atomic<uint64_t> crc_mismatches_{0};
};

}
#endif
