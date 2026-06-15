#ifndef PCIE_DMA_INTERRUPT_POLLER_H
#define PCIE_DMA_INTERRUPT_POLLER_H

#include "pcie_dma/dma_controller.h"
#include <atomic>
#include <thread>
#include <functional>
#include <cstdint>

namespace litho {

struct PollerConfig {
    uint32_t spin_interval_ns = 100;
    uint32_t batch_size = 64;
    bool use_busy_spin = true;
    int cpu_affinity = -1;
    int sched_priority = 99;
};

class InterruptPoller {
public:
    using DataCallback = std::function<void(const void* data, size_t len, uint64_t hw_ts_ns)>;

    InterruptPoller() = default;
    ~InterruptPoller();

    InterruptPoller(const InterruptPoller&) = delete;
    InterruptPoller& operator=(const InterruptPoller&) = delete;

    bool start(DMAController* controller, const PollerConfig& cfg, DataCallback cb) noexcept;
    void stop() noexcept;

    bool is_running() const noexcept { return running_.load(std::memory_order_acquire); }

    uint64_t frames_processed() const noexcept { return frames_processed_.load(std::memory_order_relaxed); }
    uint64_t poll_cycles() const noexcept { return poll_cycles_.load(std::memory_order_relaxed); }

private:
    void poll_loop() noexcept;
    bool set_realtime() noexcept;
    void set_cpu_affinity(int cpu) noexcept;

    DMAController* controller_ = nullptr;
    PollerConfig config_;
    DataCallback callback_;
    std::thread poll_thread_;
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> frames_processed_{0};
    std::atomic<uint64_t> poll_cycles_{0};

    static constexpr uint32_t DESC_STATUS_COMPLETE = 0x1;
    static constexpr uint32_t DESC_STATUS_ERROR = 0x2;

    static constexpr size_t FRAME_HEADER_SIZE = 16;
    static constexpr size_t FRAME_PAYLOAD_SIZE = 48;
    static constexpr size_t FRAME_TOTAL_SIZE = FRAME_HEADER_SIZE + FRAME_PAYLOAD_SIZE;
};

}
#endif
