#ifndef DECODER_PHASE_STREAM_DECODER_H
#define DECODER_PHASE_STREAM_DECODER_H

#include "decoder/interferometer_protocol.h"
#include "decoder/fringe_counter.h"
#include <cstdint>
#include <array>

namespace litho {

struct DecodedFrame {
    int32_t fringe_counts[NUM_AXES];
    uint32_t phase_raw[NUM_AXES];
    uint64_t timestamp_ns;
    uint16_t status;
    uint32_t frame_seq;
};

class PhaseStreamDecoder {
public:
    PhaseStreamDecoder() noexcept;

    DecodedFrame decode_frame(const void* data, size_t len) noexcept;

    void reset() noexcept;

    void set_axis_direction_inversion(uint16_t axis_id, bool invert) noexcept;

    const FringeCounter& fringe_counter(uint16_t axis) const noexcept { return counters_[axis]; }
    FringeCounter& fringe_counter(uint16_t axis) noexcept { return counters_[axis]; }

private:
    void decode_dual_freq_payload(const DualFreqPhasePayload& payload, DecodedFrame& out) noexcept;
    int32_t compute_fringe_delta(uint32_t ref_phase, uint32_t meas_phase, uint16_t axis_id) noexcept;

    std::array<FringeCounter, NUM_AXES> counters_;
    std::array<bool, NUM_AXES> invert_direction_;
    std::array<uint32_t, NUM_AXES> prev_diff_phase_;
    bool initialized_ = false;
};

}
#endif
