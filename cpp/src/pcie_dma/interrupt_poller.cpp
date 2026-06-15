#include "pcie_dma/interrupt_poller.h"
#include <sched.h>
#include <pthread.h>
#include <time.h>
#include <cstring>
#include <algorithm>

namespace litho {

InterruptPoller::~InterruptPoller() {
    stop();
}

bool InterruptPoller::start(DMAController* controller, const PollerConfig& cfg, DataCallback cb) noexcept {
    if (running_.load(std::memory_order_acquire)) return false;
    if (!controller || !cb) return false;

    controller_ = controller;
    config_ = cfg;
    callback_ = std::move(cb);

    running_.store(true, std::memory_order_release);

    poll_thread_ = std::thread(&InterruptPoller::poll_loop, this);

    if (cfg.cpu_affinity >= 0) {
        set_cpu_affinity(cfg.cpu_affinity);
    }

#ifdef USE_RT_SCHED
    set_realtime();
#endif

    return true;
}

void InterruptPoller::stop() noexcept {
    if (!running_.load(std::memory_order_acquire)) return;

    running_.store(false, std::memory_order_release);

    if (poll_thread_.joinable()) {
        poll_thread_.join();
    }
}

void InterruptPoller::poll_loop() noexcept {
    if (config_.cpu_affinity >= 0) {
        set_cpu_affinity(config_.cpu_affinity);
    }

    set_realtime();

    DMABuffer& buf = controller_->rx_buffer();
    const char* const base = static_cast<const char*>(buf.data());
    const size_t buf_size = buf.size();

    size_t read_offset = 0;
    uint32_t prev_seq = 0;

    struct timespec ts;

    while (running_.load(std::memory_order_acquire)) {
        poll_cycles_.fetch_add(1, std::memory_order_relaxed);

        const size_t avail = buf_size - read_offset;
        if (avail < FRAME_TOTAL_SIZE) {
            read_offset = 0;

            if (config_.use_busy_spin) {
                for (volatile int spin = 0; spin < static_cast<int>(config_.spin_interval_ns); ++spin) {
                    if (!running_.load(std::memory_order_acquire)) return;
                }
            } else {
                ::clock_nanosleep(CLOCK_MONOTONIC, 0,
                    [](uint32_t ns) { struct timespec t{0, static_cast<long>(ns)}; return t; }(config_.spin_interval_ns),
                    nullptr);
            }
            continue;
        }

        const char* frame_ptr = base + read_offset;

        uint32_t frame_magic = *reinterpret_cast<const volatile uint32_t*>(frame_ptr);
        if (frame_magic != 0xAFCE1234) {
            read_offset += FRAME_TOTAL_SIZE;
            if (read_offset >= buf_size) read_offset = 0;
            continue;
        }

        uint32_t seq_no = *reinterpret_cast<const volatile uint32_t*>(frame_ptr + 4);
        uint64_t hw_ts = *reinterpret_cast<const volatile uint64_t*>(frame_ptr + 8);

        callback_(frame_ptr + FRAME_HEADER_SIZE, FRAME_PAYLOAD_SIZE, hw_ts);

        read_offset += FRAME_TOTAL_SIZE;
        if (read_offset + FRAME_TOTAL_SIZE > buf_size) {
            read_offset = 0;
        }

        frames_processed_.fetch_add(1, std::memory_order_relaxed);
        prev_seq = seq_no;
    }
}

bool InterruptPoller::set_realtime() noexcept {
#ifdef USE_RT_SCHED
    struct sched_param param;
    param.sched_priority = config_.sched_priority;
    return ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &param) == 0;
#else
    return true;
#endif
}

void InterruptPoller::set_cpu_affinity(int cpu) noexcept {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu, &cpuset);
    ::pthread_setaffinity_np(::pthread_self(), sizeof(cpuset), &cpuset);
}

}
