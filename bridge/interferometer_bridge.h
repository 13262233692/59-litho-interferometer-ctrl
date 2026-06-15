#ifndef INTERFEROMETER_BRIDGE_H
#define INTERFEROMETER_BRIDGE_H

#include <cstdint>
#include <cstddef>

#pragma pack(push, 1)

struct AxisFringeData {
    int32_t fringe_count;
    uint32_t phase_raw;
    uint64_t timestamp_ns;
    uint16_t axis_id;
    uint16_t status;
};

static constexpr size_t NUM_AXES = 6;

struct InterferometerFrame {
    AxisFringeData axes[NUM_AXES];
    uint64_t frame_index;
    uint64_t hw_timestamp_ns;
    uint32_t dma_seq_no;
    uint32_t crc32;
};

static constexpr size_t FRAME_SIZE = sizeof(InterferometerFrame);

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
    double nees;
};

#pragma pack(pop)

#endif
