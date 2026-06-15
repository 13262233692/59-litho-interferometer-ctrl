#include "ring_buffer/spsc_ring_buffer.h"
#include <cstring>

namespace litho {

SPSCRingBuffer::SPSCRingBuffer() noexcept {
    std::atomic_thread_fence(std::memory_order_seq_cst);
    for (size_t i = 0; i < RING_BUFFER_CAPACITY; ++i) {
        slots_[i].version_begin.store(0, std::memory_order_release);
        slots_[i].version_end.store(0, std::memory_order_release);
        ::memset(&slots_[i].frame, 0, sizeof(InterferometerFrame));
    }
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

bool SPSCRingBuffer::try_push(const InterferometerFrame& input_frame) noexcept {
    const uint64_t h = head_.load(std::memory_order_relaxed);
    const uint64_t t = tail_.load(std::memory_order_acquire);

    if (h - t >= RING_BUFFER_CAPACITY) {
        return false;
    }

    const size_t idx = h % RING_BUFFER_CAPACITY;
    LockFreeSlot& slot = slots_[idx];

    const uint32_t cur_version = slot.version_begin.load(std::memory_order_relaxed);
    const uint32_t write_version = (cur_version & 0xFFFFFFFEu) + 1u;

    slot.version_begin.store(write_version, std::memory_order_release);

    std::atomic_thread_fence(std::memory_order_seq_cst);

    InterferometerFrame sealed_frame = input_frame;
    litho_shm::prepare_frame_seal(sealed_frame);

    ::memcpy(&slot.frame, &sealed_frame, sizeof(InterferometerFrame));

    std::atomic_thread_fence(std::memory_order_release);
    asm volatile("" ::: "memory");

    slot.version_end.store(write_version, std::memory_order_release);

    std::atomic_thread_fence(std::memory_order_seq_cst);

    slot.version_begin.store(write_version + 1u, std::memory_order_release);

    std::atomic_thread_fence(std::memory_order_release);

    head_.store(h + 1, std::memory_order_release);

    push_count_.fetch_add(1, std::memory_order_acq_rel);

    return true;
}

bool SPSCRingBuffer::try_pop(InterferometerFrame& out_frame) noexcept {
    static constexpr int MAX_SEQLOCK_RETRIES = 1024;

    const uint64_t t = tail_.load(std::memory_order_relaxed);
    const uint64_t h = head_.load(std::memory_order_acquire);

    if (t >= h) {
        return false;
    }

    const size_t idx = t % RING_BUFFER_CAPACITY;
    LockFreeSlot& slot = slots_[idx];

    InterferometerFrame temp_frame;
    bool read_succeeded = false;

    for (int retry = 0; retry < MAX_SEQLOCK_RETRIES; ++retry) {
        std::atomic_thread_fence(std::memory_order_acquire);

        const uint32_t v_begin_0 = slot.version_begin.load(std::memory_order_acquire);

        std::atomic_thread_fence(std::memory_order_acquire);
        asm volatile("" ::: "memory");

        ::memcpy(&temp_frame, &slot.frame, sizeof(InterferometerFrame));

        asm volatile("" ::: "memory");
        std::atomic_thread_fence(std::memory_order_acquire);

        const uint32_t v_end = slot.version_end.load(std::memory_order_acquire);

        std::atomic_thread_fence(std::memory_order_acquire);

        const uint32_t v_begin_1 = slot.version_begin.load(std::memory_order_acquire);

        std::atomic_thread_fence(std::memory_order_acq_rel);

        if ((v_begin_0 & 1u) == 0 &&
            (v_begin_0 == v_end) &&
            (v_begin_0 == v_begin_1)) {
            read_succeeded = true;
            break;
        }

        asm volatile("pause");
    }

    if (!read_succeeded) {
        torn_writes_.fetch_add(1, std::memory_order_acq_rel);
        return false;
    }

    if (!litho_shm::verify_frame_seal(temp_frame)) {
        crc_mismatches_.fetch_add(1, std::memory_order_acq_rel);
        return false;
    }

    out_frame = temp_frame;

    std::atomic_thread_fence(std::memory_order_release);

    tail_.store(t + 1, std::memory_order_release);

    pop_count_.fetch_add(1, std::memory_order_acq_rel);

    return true;
}

size_t SPSCRingBuffer::size() const noexcept {
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t h = head_.load(std::memory_order_acquire);
    const uint64_t t = tail_.load(std::memory_order_acquire);
    return static_cast<size_t>(h - t);
}

bool SPSCRingBuffer::empty() const noexcept {
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t h = head_.load(std::memory_order_acquire);
    const uint64_t t = tail_.load(std::memory_order_acquire);
    return h == t;
}

bool SPSCRingBuffer::full() const noexcept {
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint64_t h = head_.load(std::memory_order_acquire);
    const uint64_t t = tail_.load(std::memory_order_acquire);
    return (h - t) >= RING_BUFFER_CAPACITY;
}

void SPSCRingBuffer::reset() noexcept {
    std::atomic_thread_fence(std::memory_order_seq_cst);
    head_.store(0, std::memory_order_release);
    tail_.store(0, std::memory_order_release);
    push_count_.store(0, std::memory_order_release);
    pop_count_.store(0, std::memory_order_release);
    torn_writes_.store(0, std::memory_order_release);
    crc_mismatches_.store(0, std::memory_order_release);
    for (size_t i = 0; i < RING_BUFFER_CAPACITY; ++i) {
        slots_[i].version_begin.store(0, std::memory_order_release);
        slots_[i].version_end.store(0, std::memory_order_release);
    }
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

}
