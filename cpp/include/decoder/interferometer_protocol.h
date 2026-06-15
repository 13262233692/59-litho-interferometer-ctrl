#ifndef DECODER_INTERFEROMETER_PROTOCOL_H
#define DECODER_INTERFEROMETER_PROTOCOL_H

#include <cstdint>

namespace litho {

constexpr uint32_t FRAME_MAGIC = 0xAFCE1234;

constexpr size_t NUM_AXES = 6;

enum AxisID : uint16_t {
    AXIS_X = 0,
    AXIS_Y = 1,
    AXIS_Z = 2,
    AXIS_THETA_X = 3,
    AXIS_THETA_Y = 4,
    AXIS_THETA_Z = 5,
};

struct RawPhaseWord {
    uint32_t phase_count : 28;
    uint32_t axis_id : 3;
    uint32_t direction : 1;
};

struct RawTimestampedPhase {
    uint64_t hw_timestamp_ns;
    RawPhaseWord axis_data[NUM_AXES];
    uint16_t status_flags;
    uint16_t reserved;
    uint32_t frame_seq;
};

struct DualFreqPhasePayload {
    uint32_t ref_phase[NUM_AXES];
    uint32_t meas_phase[NUM_AXES];
    uint64_t hw_timestamp_ns;
    uint32_t frame_seq;
    uint16_t status;
    uint16_t crc;
};

constexpr double LASER_WAVELENGTH_NM = 632.8;
constexpr double FRINGE_RESOLUTION_NM = LASER_WAVELENGTH_NM / 2.0;
constexpr double PHASE_COUNTS_PER_FRINGE = 256.0;
constexpr double NM_PER_PHASE_COUNT = FRINGE_RESOLUTION_NM / PHASE_COUNTS_PER_FRINGE;

constexpr uint32_t PHASE_COUNT_MASK = 0x0FFFFFFF;
constexpr uint32_t AXIS_ID_MASK = 0x07;
constexpr uint32_t DIRECTION_MASK = 0x01;

constexpr uint16_t STATUS_OOL = 0x0001;
constexpr uint16_t STATUS_SIGNAL_LOSS = 0x0002;
constexpr uint16_t STATUS_OVERSPEED = 0x0004;
constexpr uint16_t STATUS_REF_UNLOCK = 0x0008;

}
#endif
