#include "ring_buffer/spsc_ring_buffer.h"
#include <cstring>

namespace litho {

SPSCRingBuffer::SPSCRingBuffer() noexcept {
    ::memset(slots_, 0, sizeof(slots_));
}

bool SPSCRingBuffer::try_push(const InterferometerFrame& frame) noexcept {
    const uint64_t h = head_.load(std::memory_order_relaxed);
    const uint64_t t = tail_.load(std::memory_order_acquire);

    if (h - t >= RING_BUFFER_CAPACITY) {
        return false;
    }

    const size_t idx = h % RING_BUFFER_CAPACITY;
    slots_[idx] = frame;

    head_.store(h + 1, std::memory_order_release);
    push_count_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool SPSCRingBuffer::try_pop(InterferometerFrame& frame) noexcept {
    const uint64_t t = tail_.load(std::memory_order_relaxed);
    const uint64_t h = head_.load(std::memory_order_acquire);

    if (t >= h) {
        return false;
    }

    const size_t idx = t % RING_BUFFER_CAPACITY;
    frame = slots_[idx];

    tail_.store(t + 1, std::memory_order_release);
    pop_count_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

size_t SPSCRingBuffer::size() const noexcept {
    const uint64_t h = head_.load(std::memory_order_acquire);
    const uint64_t t = tail_.load(std::memory_order_acquire);
    return static_cast<size_t>(h - t);
}

bool SPSCRingBuffer::empty() const noexcept {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
}

bool SPSCRingBuffer::full() const noexcept {
    const uint64_t h = head_.load(std::memory_order_acquire);
    const uint64_t t = tail_.load(std::memory_order_acquire);
    return (h - t) >= RING_BUFFER_CAPACITY;
}

void SPSCRingBuffer::reset() noexcept {
    head_.store(0, std::memory_order_relaxed);
    tail_.store(0, std::memory_order_relaxed);
    push_count_.store(0, std::memory_order_relaxed);
    pop_count_.store(0, std::memory_order_relaxed);
}

}
