#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <vector>

namespace agv_bridge {

// The driver assigns a sequence per 2 ms frame. Keep the sample clock separate
// from host receive jitter. A break advances the clock and restarts the IIR.
class EddyWaveform {
public:
    static constexpr unsigned channels = 8, samples = 20, values = channels * samples;
    static constexpr unsigned capacity = 256;
    using Samples = std::array<int16_t, values>;
    struct Record {
        uint64_t tick;
        Samples raw, filtered;
    };
    using Batch = std::deque<Record>;
    static constexpr unsigned wire_bytes = 40 + 4 * values;

    void invalidate() { invalid_ = true; }

    void push(uint32_t seq, int64_t stamp_ns, const Samples& raw) {
        bool reset = !started_;
        if (started_) {
            const uint32_t distance = seq - sequence_;  // also covers uint32 wrap
            const int64_t elapsed = stamp_ns - stamp_ns_;
            reset = invalid_ || distance != 1 || elapsed > 50000000 || elapsed <= 0;
            // On restart/backwards sequence, never add a fictitious 2^32 frames.
            uint64_t advance = samples;
            if (reset) {
                advance = distance > 1 && distance < 0x80000000u
                    ? uint64_t(distance) * samples : 2 * samples;
                if (elapsed > 50000000) {
                    advance = std::max(advance, uint64_t((elapsed + 50000) / 100000));
                }
                ++breaks_;
            }
            tick_ += advance;
        }
        started_ = true;
        invalid_ = false;
        stamp_ns_ = stamp_ns;
        sequence_ = seq;
        if (records_.size() == capacity) {
            records_.pop_front();
            ++overflows_;
        }
        records_.emplace_back();
        auto& record = records_.back();
        record.tick = tick_;
        record.raw = raw;
        for (unsigned i = 0; i < values; ++i) {
            double& y = state_[i % channels];
            y = reset && i < channels ? double(raw[i]) : 0.10 * raw[i] + 0.90 * y;
            record.filtered[i] = static_cast<int16_t>(y);  // Qt caches truncated mV, not rounded
        }
    }

    Batch take() {
        Batch out;
        out.swap(records_);
        return out;
    }

    // v1: 40 bytes/frame of timing and peak offsets, then lossless mV samples.
    // Group low/high bytes by stream and channel for zlib. This preserves the
    // full samples for export and avoids compressing in the subscriber lock.
    static std::vector<uint8_t> pack(const Batch& batch) {
        std::vector<uint8_t> out(batch.size()*wire_bytes);
        auto dst = out.data();
        for (const auto& frame : batch) {
            for (unsigned i = 0; i < 8; ++i) *dst++ = uint8_t(frame.tick >> (8 * i));
            extrema(dst, frame.raw);
            extrema(dst, frame.filtered);
        }
        for (auto field : {&Record::raw, &Record::filtered}) {
            for (unsigned c = 0; c < channels; ++c) {
                for (unsigned shift : {0u, 8u}) {
                    for (const auto& frame : batch) {
                        const auto& data = frame.*field;
                        for (unsigned i = c; i < values; i += channels)
                            *dst++ = uint8_t(uint16_t(data[i]) >> shift);
                    }
                }
            }
        }
        return out;
    }

    uint64_t breaks() const { return breaks_; }
    uint64_t overflows() const { return overflows_; }

private:
    static void extrema(uint8_t*& dst, const Samples& data) {
        for (unsigned c = 0; c < channels; ++c) {
            unsigned lo = 0, hi = 0;
            for (unsigned i = 1; i < samples; ++i) {
                if (data[i * channels + c] < data[lo * channels + c]) lo = i;
                if (data[i * channels + c] > data[hi * channels + c]) hi = i;
            }
            *dst++ = uint8_t(lo);
            *dst++ = uint8_t(hi);
        }
    }

    Batch records_;
    std::array<double, channels> state_{};
    uint64_t tick_ = 0, breaks_ = 0, overflows_ = 0;
    int64_t stamp_ns_ = 0;
    uint32_t sequence_ = 0;
    bool started_ = false, invalid_ = false;
};

} // namespace agv_bridge
