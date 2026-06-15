#include "pcie_dma/dma_controller.h"
#include "pcie_dma/interrupt_poller.h"
#include "decoder/phase_stream_decoder.h"
#include "ring_buffer/spsc_ring_buffer.h"
#include "interferometer_bridge.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <atomic>
#include <chrono>

#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/types.h>

extern "C" {
    int32_t ekf_initialize_with_params(
        double mass, double damping, double vcm_inductance, double vcm_resistance,
        double force_constant,
        double moment_inertia_x, double moment_inertia_y, double moment_inertia_z,
        double angular_damping,
        double wavelength_nm, double lever_arm_x, double lever_arm_y,
        double meas_noise_pos_nm, double meas_noise_ang_rad);
    int32_t ekf_process_frame(const InterferometerFrame* frame, EKFOutput* output);
    int32_t ekf_destroy();
    int32_t ekf_reset();
}

namespace litho {

static std::atomic<bool> g_running{true};

static void signal_handler(int sig) {
    (void)sig;
    g_running.store(false, std::memory_order_seq_cst);
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

class InterferometerCaptureService {
public:
    int run(int argc, char* argv[]) noexcept {
        ::signal(SIGINT, signal_handler);
        ::signal(SIGTERM, signal_handler);

        bool sim_mode = true;
        if (argc > 1 && ::strcmp(argv[1], "live") == 0) {
            sim_mode = false;
        }

        if (!init_ekf()) {
            return 1;
        }

        if (!init_shared_memory()) {
            return 1;
        }

        if (sim_mode) {
            return run_simulation();
        }

        return run_live();
    }

private:
    bool init_ekf() noexcept {
        int32_t rc = ekf_initialize_with_params(
            25.0, 0.5, 0.001, 2.0, 10.0,
            0.1, 0.1, 0.2, 0.01,
            632.8, 0.025, 0.025,
            0.1, 1.0e-7
        );
        if (rc != 0) {
            ::fprintf(stderr, "[FATAL] EKF init failed: rc=%d\n", rc);
            return false;
        }
        ::fprintf(stderr, "[INFO] EKF initialized (18-dim, VCM dynamics)\n");
        return true;
    }

    bool init_shared_memory() noexcept {
        int fd = ::shm_open("/litho_interferometer_ring", O_CREAT | O_RDWR, 0666);
        if (fd < 0) {
            ::perror("shm_open");
            return false;
        }

        size_t sz = SHARED_RING_TOTAL_SIZE;
        if (::ftruncate(fd, static_cast<off_t>(sz)) != 0) {
            ::perror("ftruncate");
            ::close(fd);
            return false;
        }

        void* ptr = ::mmap(nullptr, sz, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (ptr == MAP_FAILED) {
            ::perror("mmap");
            ::close(fd);
            return false;
        }

        ::memset(ptr, 0, sz);

        shm_ = static_cast<SharedRingLayout*>(ptr);

        litho_shm::atomic_store_u32(&shm_->header.header_magic, SHM_HEADER_MAGIC);
        litho_shm::atomic_store_u32(&shm_->header.header_version, SHM_HEADER_VERSION);

        {
            struct timespec ts;
            ::clock_gettime(CLOCK_REALTIME, &ts);
            uint64_t epoch = static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL
                           + static_cast<uint64_t>(ts.tv_nsec);
            litho_shm::atomic_store_u64(&shm_->header.epoch_ns, epoch);
        }

        litho_shm::atomic_store_u32(&shm_->header.writer_pid, static_cast<uint32_t>(::getpid()));
        litho_shm::atomic_store_u64(&shm_->header.writer_generation, 1ULL);
        litho_shm::atomic_store_u64(&shm_->header.torn_write_detected, 0ULL);
        litho_shm::atomic_store_u64(&shm_->header.crc_mismatch_detected, 0ULL);
        litho_shm::atomic_store_u64(&shm_->header.overflow_count, 0ULL);
        litho_shm::atomic_store_u64(&shm_->header.head, 0ULL);
        litho_shm::atomic_store_u64(&shm_->header.tail, 0ULL);

        for (size_t i = 0; i < SHM_RING_CAPACITY; ++i) {
            litho_shm::atomic_store_u32(&shm_->slots[i].version_begin, 0u);
            litho_shm::atomic_store_u32(&shm_->slots[i].version_end, 0u);
        }

        litho_shm::memory_barrier_seqcst();

        ::close(fd);
        ::fprintf(stderr, "[INFO] Shared memory ring buffer initialized (size=%zu MB)\n",
                  sz / (1024 * 1024));
        return true;
    }

    int run_simulation() noexcept {
        ::fprintf(stderr, "[INFO] Running in SIMULATION mode\n");

        constexpr uint64_t dt_ns = 10000;
        constexpr uint64_t max_iter = 1000000;

        const double fringe_res_nm = 632.8 / 2.0;
        const double nm_per_fringe = fringe_res_nm;
        const int32_t step_fringes[6] = {
            static_cast<int32_t>(0.5e-9 / (nm_per_fringe * 1e-9)),
            static_cast<int32_t>(0.3e-9 / (nm_per_fringe * 1e-9)),
            static_cast<int32_t>(0.1e-9 / (nm_per_fringe * 1e-9)),
            0, 0, 0
        };

        int32_t fringe_accum[6] = {0, 0, 0, 0, 0, 0};

        InterferometerFrame frame{};
        EKFOutput output{};

        auto t0 = std::chrono::high_resolution_clock::now();

        for (uint64_t i = 0; i < max_iter && g_running.load(std::memory_order_acquire); ++i) {
            uint64_t ts = i * dt_ns;

            for (int axis = 0; axis < 6; ++axis) {
                fringe_accum[axis] += step_fringes[axis];
                frame.axes[axis].fringe_count = fringe_accum[axis];
                frame.axes[axis].phase_raw = static_cast<uint32_t>(fringe_accum[axis] & 0x0FFFFFFF);
                frame.axes[axis].timestamp_ns = ts;
                frame.axes[axis].axis_id = static_cast<uint16_t>(axis);
                frame.axes[axis].status = 0;
            }
            frame.frame_index = i;
            frame.hw_timestamp_ns = ts;
            frame.dma_seq_no = static_cast<uint32_t>(i & 0xFFFFFFFF);
            frame.reserved = 0;

            int32_t rc = ekf_process_frame(&frame, &output);
            if (rc != 0) {
                ::fprintf(stderr, "[ERROR] EKF process_frame failed: rc=%d at iter=%lu\n", rc, i);
                continue;
            }

            push_to_shm(frame);

            if (i % 100000 == 0) {
                ::fprintf(stdout,
                    "[SIM] t=%lu x=%.3fnm y=%.3fnm z=%.3fnm θx=%.6e θy=%.6e θz=%.6e torn=%llu crc_bad=%llu\n",
                    ts,
                    output.state.x * 1e9,
                    output.state.y * 1e9,
                    output.state.z * 1e9,
                    output.state.theta_x,
                    output.state.theta_y,
                    output.state.theta_z,
                    (unsigned long long)litho_shm::atomic_load_u64(&shm_->header.torn_write_detected),
                    (unsigned long long)litho_shm::atomic_load_u64(&shm_->header.crc_mismatch_detected));
                ::fflush(stdout);
            }
        }

        auto t1 = std::chrono::high_resolution_clock::now();
        double elapsed_s = std::chrono::duration<double>(t1 - t0).count();
        double throughput = static_cast<double>(max_iter) / elapsed_s;

        ::fprintf(stdout, "\n[SIM] Complete: %lu iterations in %.3fs, throughput: %.0f Hz\n",
                  max_iter, elapsed_s, throughput);
        ::fprintf(stdout, "[SIM] Final state: x=%.3fnm y=%.3fnm z=%.3fnm\n",
                  output.state.x * 1e9, output.state.y * 1e9, output.state.z * 1e9);
        ::fflush(stdout);

        return 0;
    }

    int run_live() noexcept {
        ::fprintf(stderr, "[INFO] Running in LIVE mode (PCIe DMA)\n");

        PCIeDeviceConfig pcie_cfg;
        pcie_cfg.vendor_id = 0x10EE;
        pcie_cfg.device_id = 0x903F;
        pcie_cfg.bar_index = 0;
        pcie_cfg.bar_size = 16 * 1024 * 1024;
        pcie_cfg.dma_ring_count = 4096;
        pcie_cfg.dma_buffer_size = 32 * 1024 * 1024;
        pcie_cfg.use_hugepages = true;

        DMAController dma;
        if (!dma.initialize(pcie_cfg)) {
            ::fprintf(stderr, "[FATAL] DMA controller init failed\n");
            return 1;
        }

        PhaseStreamDecoder decoder;
        PollerConfig poller_cfg;
        poller_cfg.spin_interval_ns = 100;
        poller_cfg.batch_size = 64;
        poller_cfg.use_busy_spin = true;
        poller_cfg.cpu_affinity = 2;
        poller_cfg.sched_priority = 99;

        InterruptPoller poller;
        EKFOutput ekf_out{};

        auto on_data = [&](const void* data, size_t len, uint64_t hw_ts_ns) noexcept {
            DecodedFrame decoded = decoder.decode_frame(data, len);

            InterferometerFrame frame{};
            for (size_t i = 0; i < 6; ++i) {
                frame.axes[i].fringe_count = decoded.fringe_counts[i];
                frame.axes[i].phase_raw = decoded.phase_raw[i];
                frame.axes[i].timestamp_ns = decoded.timestamp_ns;
                frame.axes[i].axis_id = static_cast<uint16_t>(i);
                frame.axes[i].status = decoded.status;
            }
            frame.frame_index = decoded.frame_seq;
            frame.hw_timestamp_ns = hw_ts_ns;
            frame.reserved = 0;

            int32_t rc = ekf_process_frame(&frame, &ekf_out);
            if (rc == 0) {
                push_to_shm(frame);
            }
        };

        if (!poller.start(&dma, poller_cfg, on_data)) {
            ::fprintf(stderr, "[FATAL] Interrupt poller start failed\n");
            return 1;
        }

        if (!dma.start_dma()) {
            ::fprintf(stderr, "[FATAL] DMA start failed\n");
            poller.stop();
            return 1;
        }

        ::fprintf(stderr, "[INFO] DMA capture running...\n");

        uint64_t last_report = 0;
        while (g_running.load(std::memory_order_acquire)) {
            uint64_t processed = poller.frames_processed();
            if (processed - last_report >= 100000) {
                ::fprintf(stdout, "[LIVE] frames=%lu cycles=%lu x=%.3fnm y=%.3fnm z=%.3fnm torn=%llu\n",
                    processed, poller.poll_cycles(),
                    ekf_out.state.x * 1e9,
                    ekf_out.state.y * 1e9,
                    ekf_out.state.z * 1e9,
                    (unsigned long long)litho_shm::atomic_load_u64(&shm_->header.torn_write_detected));
                ::fflush(stdout);
                last_report = processed;
            }
            ::usleep(1000);
        }

        poller.stop();
        dma.stop_dma();
        return 0;
    }

    void push_to_shm(const InterferometerFrame& input_frame) noexcept {
        if (!shm_) return;

        uint64_t h = litho_shm::atomic_load_u64(&shm_->header.head);
        uint64_t t = litho_shm::atomic_load_u64(&shm_->header.tail);

        if (h - t >= SHM_RING_CAPACITY) {
            litho_shm::atomic_store_u64(&shm_->header.overflow_count,
                litho_shm::atomic_load_u64(&shm_->header.overflow_count) + 1);
            return;
        }

        const size_t idx = h % SHM_RING_CAPACITY;
        SeqLockFrameSlot& slot = shm_->slots[idx];

        const uint32_t cur_version = litho_shm::atomic_load_u32(&slot.version_begin);
        const uint32_t write_version = (cur_version & 0xFFFFFFFEu) + 1u;

        litho_shm::atomic_store_u32(&slot.version_begin, write_version);

        litho_shm::memory_barrier_seqcst();

        InterferometerFrame sealed_frame = input_frame;
        litho_shm::prepare_frame_seal(sealed_frame);

        ::memcpy(&slot.frame, &sealed_frame, sizeof(InterferometerFrame));

        litho_shm::memory_barrier_release();
        asm volatile("" ::: "memory");

        litho_shm::atomic_store_u32(&slot.version_end, write_version);

        litho_shm::memory_barrier_seqcst();

        litho_shm::atomic_store_u32(&slot.version_begin, write_version + 1u);

        litho_shm::memory_barrier_release();

        litho_shm::atomic_store_u64(&shm_->header.head, h + 1);

        litho_shm::memory_barrier_seqcst();
    }

    SharedRingLayout* shm_ = nullptr;
};

}

int main(int argc, char* argv[]) {
    litho::InterferometerCaptureService svc;
    int rc = svc.run(argc, argv);
    ekf_destroy();
    return rc;
}
