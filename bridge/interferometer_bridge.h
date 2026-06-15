#ifndef INTERFEROMETER_BRIDGE_H
#define INTERFEROMETER_BRIDGE_H

#include <cstdint>
#include <cstddef>
#include <cstring>

#pragma pack(push, 1)

struct AxisFringeData {
    int32_t fringe_count;
    uint32_t phase_raw;
    uint64_t timestamp_ns;
    uint16_t axis_id;
    uint16_t status;
};

static constexpr size_t NUM_AXES = 6;
static constexpr uint32_t FRAME_MAGIC_VALUE = 0xDEADBEEFu;
static constexpr uint32_t FRAME_MAGIC_INVERT = ~FRAME_MAGIC_VALUE;

struct InterferometerFrame {
    AxisFringeData axes[NUM_AXES];
    uint64_t frame_index;
    uint64_t hw_timestamp_ns;
    uint32_t dma_seq_no;
    uint32_t reserved;
    uint32_t magic;
    uint32_t crc32;
};

static constexpr size_t FRAME_SIZE = sizeof(InterferometerFrame);
static_assert(FRAME_SIZE == 168, "InterferometerFrame size must be exactly 168 bytes");

struct EKFState18 {
    double x, y, z;
    double vx, vy, vz;
    double ax, ay, az;
    double theta_x, theta_y, theta_z;
    double omega_x, omega_y, omega_z;
    double fvcm_x, fvcm_y, fvcm_z;
};

struct EKFOutput {
    EKFState18 state;
    double P_diag[18];
    uint64_t timestamp_ns;
    uint32_t innovation_count;
    uint32_t reserved;
    double nees;
};

static constexpr uint32_t SLOT_VERSION_INIT = 0u;

struct SeqLockFrameSlot {
    volatile uint32_t version_begin;
    uint32_t pad_begin[13];

    InterferometerFrame frame;

    uint32_t pad_end[14];
    volatile uint32_t version_end;
};

static constexpr size_t SHM_RING_CAPACITY = 4096;
static constexpr uint32_t SHM_HEADER_MAGIC = 0x4C495448u;
static constexpr uint32_t SHM_HEADER_VERSION = 1u;

struct SharedRingHeader {
    volatile uint32_t header_magic;
    volatile uint32_t header_version;
    volatile uint64_t epoch_ns;

    volatile uint32_t writer_pid;
    volatile uint32_t reader_pid;

    volatile uint64_t writer_generation;
    volatile uint64_t reader_generation;

    volatile uint64_t torn_write_detected;
    volatile uint64_t crc_mismatch_detected;
    volatile uint64_t overflow_count;

    uint64_t reserved[21];

    alignas(64) volatile uint64_t head;
    alignas(64) volatile uint64_t tail;
};

struct SharedRingLayout {
    SharedRingHeader header;

    alignas(64) SeqLockFrameSlot slots[SHM_RING_CAPACITY];
};

static constexpr size_t SHARED_RING_TOTAL_SIZE = sizeof(SharedRingLayout);

#pragma pack(pop)

namespace litho_shm {

inline void memory_barrier_acquire() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
#elif defined(_MSC_VER)
    _ReadWriteBarrier();
#endif
}

inline void memory_barrier_release() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_RELEASE);
#elif defined(_MSC_VER)
    _WriteBarrier();
#endif
}

inline void memory_barrier_seqcst() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#elif defined(_MSC_VER)
    _ReadWriteBarrier();
#endif
}

inline uint64_t atomic_load_u64(const volatile uint64_t* p) noexcept {
    uint64_t val;
#if defined(__GNUC__) || defined(__clang__)
    __atomic_load(p, &val, __ATOMIC_ACQUIRE);
#else
    memory_barrier_acquire();
    val = *p;
    memory_barrier_acquire();
#endif
    return val;
}

inline void atomic_store_u64(volatile uint64_t* p, uint64_t val) noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store(p, &val, __ATOMIC_RELEASE);
#else
    memory_barrier_release();
    *p = val;
    memory_barrier_release();
#endif
}

inline uint32_t atomic_load_u32(const volatile uint32_t* p) noexcept {
    uint32_t val;
#if defined(__GNUC__) || defined(__clang__)
    __atomic_load(p, &val, __ATOMIC_ACQUIRE);
#else
    memory_barrier_acquire();
    val = *p;
    memory_barrier_acquire();
#endif
    return val;
}

inline void atomic_store_u32(volatile uint32_t* p, uint32_t val) noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store(p, &val, __ATOMIC_RELEASE);
#else
    memory_barrier_release();
    *p = val;
    memory_barrier_release();
#endif
}

inline uint32_t compute_crc32(const InterferometerFrame& frame) noexcept {
    const uint8_t* const data = reinterpret_cast<const uint8_t*>(&frame);
    const size_t data_len = offsetof(InterferometerFrame, crc32);

    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < data_len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int k = 0; k < 8; ++k) {
            uint32_t mask = -(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

inline void prepare_frame_seal(InterferometerFrame& frame) noexcept {
    frame.magic = FRAME_MAGIC_VALUE;
    frame.crc32 = compute_crc32(frame);
}

inline bool verify_frame_seal(const InterferometerFrame& frame) noexcept {
    if (frame.magic != FRAME_MAGIC_VALUE) return false;
    const uint32_t actual_crc = compute_crc32(frame);
    return actual_crc == frame.crc32;
}

}

#endif
