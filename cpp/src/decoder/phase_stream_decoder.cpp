#include "decoder/phase_stream_decoder.h"
#include <cstring>

namespace litho {

PhaseStreamDecoder::PhaseStreamDecoder() noexcept {
    for (size_t i = 0; i < NUM_AXES; ++i) {
        invert_direction_[i] = false;
        prev_diff_phase_[i] = 0;
    }
}

DecodedFrame PhaseStreamDecoder::decode_frame(const void* data, size_t len) noexcept {
    DecodedFrame frame{};
    frame.frame_seq = 0;
    frame.timestamp_ns = 0;
    frame.status = 0;

    if (!data || len < sizeof(DualFreqPhasePayload)) {
        return frame;
    }

    DualFreqPhasePayload payload;
    ::memcpy(&payload, data, sizeof(DualFreqPhasePayload));

    decode_dual_freq_payload(payload, frame);

    return frame;
}

void PhaseStreamDecoder::decode_dual_freq_payload(const DualFreqPhasePayload& payload, DecodedFrame& out) noexcept {
    out.timestamp_ns = payload.hw_timestamp_ns;
    out.frame_seq = payload.frame_seq;
    out.status = payload.status;

    for (size_t i = 0; i < NUM_AXES; ++i) {
        uint32_t ref_raw = payload.ref_phase[i] & PHASE_COUNT_MASK;
        uint32_t meas_raw = payload.meas_phase[i] & PHASE_COUNT_MASK;

        out.phase_raw[i] = ref_raw ^ meas_raw;

        int32_t fringe_delta = compute_fringe_delta(ref_raw, meas_raw, static_cast<uint16_t>(i));

        if (invert_direction_[i]) {
            fringe_delta = -fringe_delta;
        }

        counters_[i].update(meas_raw);
        out.fringe_counts[i] = counters_[i].total_fringes();
    }

    initialized_ = true;
}

int32_t PhaseStreamDecoder::compute_fringe_delta(uint32_t ref_phase, uint32_t meas_phase, uint16_t axis_id) noexcept {
    constexpr uint32_t MODULUS = 1u << 28;

    uint32_t diff_phase;
    if (meas_phase >= ref_phase) {
        diff_phase = meas_phase - ref_phase;
    } else {
        diff_phase = MODULUS - (ref_phase - meas_phase);
    }

    int32_t delta;
    if (initialized_) {
        constexpr int32_t HALF_MOD = static_cast<int32_t>(MODULUS / 2);
        delta = static_cast<int32_t>(diff_phase) - static_cast<int32_t>(prev_diff_phase_[axis_id]);

        if (delta > HALF_MOD) {
            delta -= static_cast<int32_t>(MODULUS);
        } else if (delta < -HALF_MOD) {
            delta += static_cast<int32_t>(MODULUS);
        }
    } else {
        delta = 0;
    }

    prev_diff_phase_[axis_id] = diff_phase;

    return delta >> 8;
}

void PhaseStreamDecoder::reset() noexcept {
    for (size_t i = 0; i < NUM_AXES; ++i) {
        counters_[i].reset();
        prev_diff_phase_[i] = 0;
    }
    initialized_ = false;
}

void PhaseStreamDecoder::set_axis_direction_inversion(uint16_t axis_id, bool invert) noexcept {
    if (axis_id < NUM_AXES) {
        invert_direction_[axis_id] = invert;
    }
}

}
