#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "engine.hpp"
#include "gas_dynamics.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef NOGDI
#define NOGDI
#endif
#ifndef NOUSER
#define NOUSER
#endif
#endif

#define MINIAUDIO_IMPLEMENTATION
#include "miniaudio.h"

namespace vaile {

enum class AcousticEnv : int {
    ShopReverb = 0,
    OpenAirGround = 1,
    Dry = 2,
};

struct SimSnapshot {
    std::array<Cell, NUM_CELLS> cells{};
    std::array<Cell, NUM_CELLS> cells_r{};
    float last_audio = 0.0f;
    float peak_audio = 0.0f;
    float rms_audio = 0.0f;
    float zc_freq_hz = 0.0f;
    float max_delta = 0.0f;
    float cb_us = 0.0f;
    float p_cyl_f_pa = P_AMB;
    float p_cyl_r_pa = P_AMB;
    float lift_f_m = 0.0f;
    float lift_r_m = 0.0f;
    float crank_f_deg = 115.0f;
    float crank_r_deg = 520.0f;
    float rpm = 900.0f;
    float throttle = 0.032f;
    float compression_ratio = 10.2f;
    bool engine_mode = true;
    bool ignition_on = true;
    bool starter_engaged = false;
    int gear = 0;
    float clutch = 1.0f;
    float mph = 0.0f;
    ExhaustMode exhaust_mode = ExhaustMode::STAGGERED_DUALS;
    CrankCadence cadence = CrankCadence::HARLEY_45;
    AcousticEnv env = AcousticEnv::ShopReverb;

    SimSnapshot() noexcept {
        cells.fill(Cell::ambient());
        cells_r.fill(Cell::ambient());
    }
};

class LockFreeSnapshotBuffer {
public:
    void write(const SimSnapshot& snap) noexcept {
        buffers_[back_idx_] = snap;
        const int prev = middle_idx_.exchange(back_idx_ | kDirtyBit, std::memory_order_acq_rel);
        back_idx_ = prev & kIndexMask;
    }

    SimSnapshot read() noexcept {
        const int cur = middle_idx_.load(std::memory_order_acquire);
        if ((cur & kDirtyBit) != 0) {
            const int prev = middle_idx_.exchange(front_idx_, std::memory_order_acq_rel);
            front_idx_ = prev & kIndexMask;
        }
        return buffers_[front_idx_];
    }

private:
    static constexpr int kDirtyBit = 0x4;
    static constexpr int kIndexMask = 0x3;

    std::array<SimSnapshot, 3> buffers_{};
    int back_idx_{0};
    std::atomic<int> middle_idx_{1};
    int front_idx_{2};
};

/// Linear-phase Blackman-windowed-sinc 2x FIR anti-aliasing decimator (96 kHz -> 48 kHz, 16 kHz cutoff).
class DecimationFIR {
public:
    static constexpr std::size_t NUM_TAPS = 31;

    DecimationFIR() noexcept {
        constexpr float fs = 96000.0f;
        constexpr float fc = 16000.0f;
        constexpr float m = static_cast<float>(NUM_TAPS - 1);
        constexpr int center = static_cast<int>(NUM_TAPS / 2);

        float sum = 0.0f;
        for (std::size_t n = 0; n < NUM_TAPS; ++n) {
            const int k = static_cast<int>(n) - center;
            const float sinc = (k == 0)
                ? (2.0f * fc / fs)
                : (std::sin(2.0f * std::numbers::pi_v<float> * (fc / fs) * static_cast<float>(k)) /
                   (std::numbers::pi_v<float> * static_cast<float>(k)));
            const float w = 0.42f
                - 0.50f * std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(n) / m)
                + 0.08f * std::cos(4.0f * std::numbers::pi_v<float> * static_cast<float>(n) / m);
            coeffs_[n] = sinc * w;
            sum += coeffs_[n];
        }
        for (float& c : coeffs_) {
            c /= sum;
        }
    }

    void push(float sample) noexcept {
        ring_[write_idx_] = sample;
        write_idx_ = (write_idx_ + 1) % NUM_TAPS;
    }

    void clear() noexcept {
        ring_.fill(0.0f);
        write_idx_ = 0;
    }

    [[nodiscard]] float read_filtered() const noexcept {
        float acc = 0.0f;
        std::size_t idx = write_idx_;
        for (std::size_t k = 0; k < NUM_TAPS; ++k) {
            idx = (idx == 0) ? (NUM_TAPS - 1) : (idx - 1);
            acc += coeffs_[k] * ring_[idx];
        }
        return acc;
    }

private:
    std::array<float, NUM_TAPS> coeffs_{};
    std::array<float, NUM_TAPS> ring_{};
    std::size_t write_idx_{0};
};

/// Clean linear aperture filter: 105 Hz 2nd-order Butterworth HP -> +6.0 dB > 750 Hz presence shelf -> 6,000 Hz 2nd-order Butterworth LP.
/// Zero waveshaper distortion, zero du/dt pops, zero cavity delay artifacts.
inline constexpr float IDLE_EXTRA_HARLEY = 0.0f;

class ApertureLP1800 {
public:
    ApertureLP1800() noexcept {
        set_v8_voicing(false);
    }

    void set_v8_voicing(bool is_v8) noexcept {
        if (is_v8 == v8_mode_ && initialized_coeffs_) {
            return;
        }
        v8_mode_ = is_v8;
        initialized_coeffs_ = true;
        constexpr float fs = 48000.0f;

        // 1) 2nd-order Butterworth High-Pass: 65 Hz (Harley) vs 36 Hz (deep big-block V8 chest thump)
        {
            const float fc = is_v8 ? 55.0f : 65.0f;
            constexpr float q = 0.7071068f;
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cos_w = std::cos(w0);
            const float alpha = std::sin(w0) / (2.0f * q);
            const float a0 = 1.0f + alpha;
            hp_b0_ = ((1.0f + cos_w) * 0.5f) / a0;
            hp_b1_ = -(1.0f + cos_w) / a0;
            hp_b2_ = hp_b0_;
            hp_a1_ = (-2.0f * cos_w) / a0;
            hp_a2_ = (1.0f - alpha) / a0;
        }

        // 2) 1st-order high-shelf: +4.5 dB > 550 Hz (Harley) vs -2.5 dB > 2,200 Hz (iron-block V8)
        {
            const float fc_sh = is_v8 ? 2200.0f : 550.0f;
            const float db_sh = 0.0f;
            const float v0 = std::pow(10.0f, db_sh / 20.0f);
            const float k = std::tan(std::numbers::pi_v<float> * (fc_sh / fs));
            sh_b0_ = (v0 + k) / (1.0f + k);
            sh_b1_ = (-v0 + k) / (1.0f + k);
            sh_a1_ = (k - 1.0f) / (1.0f + k);
        }

        // 3) 2nd-order Butterworth LP: 5,200 Hz (Harley) vs 4,200 Hz (warm iron-block V8)
        {
            const float fc = 13500.0f;
            constexpr float q = 0.7071068f;
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cos_w = std::cos(w0);
            const float alpha = std::sin(w0) / (2.0f * q);
            const float a0 = 1.0f + alpha;
            lp_b0_ = ((1.0f - cos_w) * 0.5f) / a0;
            lp_b1_ = (1.0f - cos_w) / a0;
            lp_b2_ = lp_b0_;
            lp_a1_ = (-2.0f * cos_w) / a0;
            lp_a2_ = (1.0f - alpha) / a0;
        }

        // 4) Peaking EQ1: -8.5 dB @ 145 Hz (Harley) vs flat bypass (V8, avoids 110-160 Hz boom)
        {
            const float fc = is_v8 ? 110.0f : 145.0f;
            const float q = is_v8 ? 0.80f : 1.25f;
            const float db = 0.0f;
            const float a_gain = std::pow(10.0f, db / 40.0f);
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cos_w = std::cos(w0);
            const float alpha = std::sin(w0) / (2.0f * q);
            const float a0 = 1.0f + alpha / a_gain;
            res_b0_ = (1.0f + alpha * a_gain) / a0;
            res_b1_ = (-2.0f * cos_w) / a0;
            res_b2_ = (1.0f - alpha * a_gain) / a0;
            res_a1_ = (-2.0f * cos_w) / a0;
            res_a2_ = (1.0f - alpha / a_gain) / a0;
        }

        // 5) Peaking EQ2: -4.5 dB @ 430 Hz (Harley) vs flat bypass (V8)
        if (true) { // flat bypass for both V8 and Harley open-port A/B test
            res2_b0_ = 1.0f;
            res2_b1_ = 0.0f;
            res2_b2_ = 0.0f;
            res2_a1_ = 0.0f;
            res2_a2_ = 0.0f;
        } else {
            constexpr float fc = 430.0f;
            constexpr float q = 1.8f;
            const float a_gain = std::pow(10.0f, -4.5f / 40.0f);
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cos_w = std::cos(w0);
            const float alpha = std::sin(w0) / (2.0f * q);
            const float a0 = 1.0f + alpha / a_gain;
            res2_b0_ = (1.0f + alpha * a_gain) / a0;
            res2_b1_ = (-2.0f * cos_w) / a0;
            res2_b2_ = (1.0f - alpha * a_gain) / a0;
            res2_a1_ = (-2.0f * cos_w) / a0;
            res2_a2_ = (1.0f - alpha / a_gain) / a0;
        }

        met_b0_ = 1.0f;
        met_b1_ = 0.0f;
        met_b2_ = 0.0f;
        met_a1_ = 0.0f;
        met_a2_ = 0.0f;
    }

    void reset() noexcept {
        hp_z1_ = hp_z2_ = 0.0f;
        sh_x1_ = sh_y1_ = 0.0f;
        lp_z1_ = lp_z2_ = 0.0f;
        res_z1_ = res_z2_ = 0.0f;
        res2_z1_ = res2_z2_ = 0.0f;
        met_z1_ = met_z2_ = 0.0f;
    }

    [[nodiscard]] float process(float x) noexcept {
        const float hp_y = hp_b0_ * x + hp_z1_;
        hp_z1_ = hp_b1_ * x - hp_a1_ * hp_y + hp_z2_;
        hp_z2_ = hp_b2_ * x - hp_a2_ * hp_y;

        const float res_y = res_b0_ * hp_y + res_z1_;
        res_z1_ = res_b1_ * hp_y - res_a1_ * res_y + res_z2_;
        res_z2_ = res_b2_ * hp_y - res_a2_ * res_y;

        const float res2_y = res2_b0_ * res_y + res2_z1_;
        res2_z1_ = res2_b1_ * res_y - res2_a1_ * res2_y + res2_z2_;
        res2_z2_ = res2_b2_ * res_y - res2_a2_ * res2_y;

        const float met_y = met_b0_ * res2_y + met_z1_;
        met_z1_ = met_b1_ * res2_y - met_a1_ * met_y + met_z2_;
        met_z2_ = met_b2_ * res2_y - met_a2_ * met_y;

        const float sh_y = sh_b0_ * met_y + sh_b1_ * sh_x1_ - sh_a1_ * sh_y1_;
        sh_x1_ = met_y;
        sh_y1_ = sh_y;

        const float y = lp_b0_ * sh_y + lp_z1_;
        lp_z1_ = lp_b1_ * sh_y - lp_a1_ * y + lp_z2_;
        lp_z2_ = lp_b2_ * sh_y - lp_a2_ * y;
        if (!std::isfinite(y)) {
            reset();
            return 0.0f;
        }
        return y;
    }

private:
    float hp_b0_{0.0f}, hp_b1_{0.0f}, hp_b2_{0.0f}, hp_a1_{0.0f}, hp_a2_{0.0f}, hp_z1_{0.0f}, hp_z2_{0.0f};
    float res_b0_{1.0f}, res_b1_{0.0f}, res_b2_{0.0f}, res_a1_{0.0f}, res_a2_{0.0f}, res_z1_{0.0f}, res_z2_{0.0f};
    float res2_b0_{1.0f}, res2_b1_{0.0f}, res2_b2_{0.0f}, res2_a1_{0.0f}, res2_a2_{0.0f}, res2_z1_{0.0f}, res2_z2_{0.0f};
    float met_b0_{1.0f}, met_b1_{0.0f}, met_b2_{0.0f}, met_a1_{0.0f}, met_a2_{0.0f}, met_z1_{0.0f}, met_z2_{0.0f};
    float sh_b0_{1.0f}, sh_b1_{0.0f}, sh_a1_{0.0f}, sh_x1_{0.0f}, sh_y1_{0.0f};
    float lp_b0_{0.0f}, lp_b1_{0.0f}, lp_b2_{0.0f}, lp_a1_{0.0f}, lp_a2_{0.0f}, lp_z1_{0.0f}, lp_z2_{0.0f};
    bool v8_mode_{false};
    bool initialized_coeffs_{false};
};

/// 16-gauge (1.5 mm) steel drag-pipe wall shell resonator (980 Hz & 2,350 Hz fast metallic ring).
class SteelPipeShell {
public:
    SteelPipeShell() noexcept {
        constexpr float fs = 48000.0f;
        init_bp(980.0f, 7.5f, fs, m1_b0_, m1_b2_, m1_a1_, m1_a2_);
        init_bp(2350.0f, 9.0f, fs, m2_b0_, m2_b2_, m2_a1_, m2_a2_);
    }

    void reset() noexcept {
        m1_z1_ = m1_z2_ = 0.0f;
        m2_z1_ = m2_z2_ = 0.0f;
        prev_in_ = 0.0f;
    }

    [[nodiscard]] float process(float x) noexcept {
        const float y1 = m1_b0_ * x + m1_z1_;
        m1_z1_ = -m1_a1_ * y1 + m1_z2_;
        m1_z2_ = m1_b2_ * x - m1_a2_ * y1;

        const float y2 = m2_b0_ * x + m2_z1_;
        m2_z1_ = -m2_a1_ * y2 + m2_z2_;
        m2_z2_ = m2_b2_ * x - m2_a2_ * y2;

        const float sum = 0.38f * y1 + 0.22f * y2;
        if (!std::isfinite(sum)) {
            reset();
            return 0.0f;
        }
        return sum;
    }

private:
    static void init_bp(float fc, float q, float fs, float& b0, float& b2, float& a1, float& a2) noexcept {
        const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
        const float cos_w = std::cos(w0);
        const float alpha = std::sin(w0) / (2.0f * q);
        const float a0 = 1.0f + alpha;
        b0 = alpha / a0;
        b2 = -alpha / a0;
        a1 = (-2.0f * cos_w) / a0;
        a2 = (1.0f - alpha) / a0;
    }

    float m1_b0_{0.0f}, m1_b2_{0.0f}, m1_a1_{0.0f}, m1_a2_{0.0f}, m1_z1_{0.0f}, m1_z2_{0.0f};
    float m2_b0_{0.0f}, m2_b2_{0.0f}, m2_a1_{0.0f}, m2_a2_{0.0f}, m2_z1_{0.0f}, m2_z2_{0.0f};
    float prev_in_{0.0f};
};

/// Procedural image-source room & ground-plane impulse-response processor.
class ImageSourceReverb {
public:
    static constexpr float SAMPLE_RATE = 48000.0f;
    static constexpr float SPEED_OF_SOUND = 343.2f;
    static constexpr std::size_t MAX_DELAY = 18000;

    ImageSourceReverb() {
        history_.assign(MAX_DELAY, 0.0f);

        constexpr float sx = 2.2f, sy = 2.5f, sz = 0.35f;
        constexpr float lx = 3.6f, ly = 3.8f, lz = 1.35f;
        const float d_direct = dist3(sx, sy, sz, lx, ly, lz);

        const float d_ground = dist3(sx, sy, -sz, lx, ly, lz) - d_direct;
        ground_delay_ = std::max(static_cast<std::size_t>((d_ground / SPEED_OF_SOUND) * SAMPLE_RATE), std::size_t{1});
        ground_gain_ = 0.20f;

        constexpr float rx = 6.1f, ry = 6.1f, rz = 3.0f;
        const std::array<float, 6> wall_dists = {
            dist3(-sx, sy, sz, lx, ly, lz) - d_direct,
            dist3(2.0f * rx - sx, sy, sz, lx, ly, lz) - d_direct,
            dist3(sx, -sy, sz, lx, ly, lz) - d_direct,
            dist3(sx, 2.0f * ry - sy, sz, lx, ly, lz) - d_direct,
            dist3(sx, sy, -sz, lx, ly, lz) - d_direct,
            dist3(sx, sy, 2.0f * rz - sz, lx, ly, lz) - d_direct,
        };

        for (std::size_t i = 0; i < 6; ++i) {
            const float dt_s = std::max(wall_dists[i] / SPEED_OF_SOUND, 0.001f);
            early_taps_[i].delay = std::min(static_cast<std::size_t>(dt_s * SAMPLE_RATE), MAX_DELAY - 1);
            early_taps_[i].gain = 0.28f / (1.0f + wall_dists[i] * 0.35f);
        }
    }

    float process(float dry, AcousticEnv env) noexcept {
        history_[write_idx_] = dry;

        float out = dry;
        if (env == AcousticEnv::OpenAirGround) {
            const float g = read_delayed(ground_delay_);
            ground_lp_ = g * 0.72f + ground_lp_ * 0.28f;
            out = dry + ground_gain_ * ground_lp_;
        } else if (env == AcousticEnv::ShopReverb) {
            const float g = read_delayed(ground_delay_);
            ground_lp_ = g * 0.75f + ground_lp_ * 0.25f;

            float early = ground_gain_ * ground_lp_;
            for (const auto& tap : early_taps_) {
                early += tap.gain * read_delayed(tap.delay);
            }
            out = dry * 0.97f + early * 0.03f;
        }

        write_idx_ = (write_idx_ + 1) % MAX_DELAY;
        return out;
    }

private:
    struct Tap {
        std::size_t delay{1};
        float gain{0.0f};
    };

    [[nodiscard]] static float dist3(float x0, float y0, float z0, float x1, float y1, float z1) noexcept {
        const float dx = x1 - x0;
        const float dy = y1 - y0;
        const float dz = z1 - z0;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    [[nodiscard]] float read_delayed(std::size_t delay) const noexcept {
        const std::size_t idx = (write_idx_ + MAX_DELAY - delay) % MAX_DELAY;
        return history_[idx];
    }

    std::vector<float> history_;
    std::size_t write_idx_{0};
    std::size_t ground_delay_{38};
    float ground_gain_{0.20f};
    float ground_lp_{0.0f};
    std::array<Tap, 6> early_taps_{};
};


struct Vec3 {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

[[nodiscard]] inline Vec3 operator+(Vec3 a, Vec3 b) noexcept { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
[[nodiscard]] inline Vec3 operator-(Vec3 a, Vec3 b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
[[nodiscard]] inline Vec3 operator*(Vec3 a, float s) noexcept { return {a.x * s, a.y * s, a.z * s}; }
[[nodiscard]] inline float dot3(Vec3 a, Vec3 b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; }
[[nodiscard]] inline float len3(Vec3 a) noexcept { return std::sqrt(std::max(dot3(a, a), 1e-12f)); }
[[nodiscard]] inline Vec3 norm3(Vec3 a) noexcept { const float inv = 1.0f / len3(a); return {a.x * inv, a.y * inv, a.z * inv}; }

template <std::size_t CAP = 2048>
class FracDelayLine {
public:
    void clear() noexcept { buf_.fill(0.0f); w_ = 0; }
    void push(float x) noexcept {
        buf_[w_] = x;
        w_ = (w_ + 1) & (CAP - 1);
    }
    [[nodiscard]] float read_delay(float delay_samples) const noexcept {
        const float d = std::clamp(delay_samples, 0.0f, static_cast<float>(CAP - 3));
        const int i0 = static_cast<int>(d);
        const float frac = d - static_cast<float>(i0);
        const std::size_t idx0 = (w_ + CAP - 1 - static_cast<std::size_t>(i0)) & (CAP - 1);
        const std::size_t idx1 = (w_ + CAP - 2 - static_cast<std::size_t>(i0)) & (CAP - 1);
        return buf_[idx0] + frac * (buf_[idx1] - buf_[idx0]);
    }
private:
    std::array<float, CAP> buf_{};
    std::size_t w_{0};
};

/// Authentic Shure SM57 capsule curve:
/// 45 Hz sub-rumble HPF -> -2.0 dB @ 420 Hz (Q=1.2) -> +5.5 dB @ 5,800 Hz (Q=1.4)
/// -> Proximity <120 Hz shelf (up to +8 dB < 0.45 m) -> 14,500 Hz moving-coil LPF.
class SM57Capsule {
public:
    SM57Capsule() noexcept {
        init_biquads();
        reset();
    }

    void reset() noexcept {
        hp_z1_ = hp_z2_ = 0.0f;
        dip_z1_ = dip_z2_ = 0.0f;
        pres_z1_ = pres_z2_ = 0.0f;
        lp_z1_ = lp_z2_ = 0.0f;
        prox_x1_ = prox_y1_ = 0.0f;
        beam_f_ = beam_r_ = 0.0f;
        room_lp1_ = room_lp2_ = 0.0f;
    }

    [[nodiscard]] float process_room1(float x) noexcept {
        constexpr float a = (1.0f / 48000.0f) / ((1.0f / 48000.0f) + 1.0f / (2.0f * std::numbers::pi_v<float> * 3600.0f));
        room_lp1_ += a * (x - room_lp1_);
        return room_lp1_;
    }

    [[nodiscard]] float process_room2(float x) noexcept {
        constexpr float a = (1.0f / 48000.0f) / ((1.0f / 48000.0f) + 1.0f / (2.0f * std::numbers::pi_v<float> * 1900.0f));
        room_lp2_ += a * (x - room_lp2_);
        return room_lp2_;
    }

    [[nodiscard]] float process_beam_f(float x, float fc_hz) noexcept {
        const float a = (1.0f / 48000.0f) / ((1.0f / 48000.0f) + 1.0f / (2.0f * std::numbers::pi_v<float> * fc_hz));
        beam_f_ += a * (x - beam_f_);
        return beam_f_;
    }

    [[nodiscard]] float process_beam_r(float x, float fc_hz) noexcept {
        const float a = (1.0f / 48000.0f) / ((1.0f / 48000.0f) + 1.0f / (2.0f * std::numbers::pi_v<float> * fc_hz));
        beam_r_ += a * (x - beam_r_);
        return beam_r_;
    }

    [[nodiscard]] float process(float x, float dist_m) noexcept {
        const float hp_y = hp_b0_ * x + hp_z1_;
        hp_z1_ = hp_b1_ * x - hp_a1_ * hp_y + hp_z2_;
        hp_z2_ = hp_b2_ * x - hp_a2_ * hp_y;

        const float dip_y = dip_b0_ * hp_y + dip_z1_;
        dip_z1_ = dip_b1_ * hp_y - dip_a1_ * dip_y + dip_z2_;
        dip_z2_ = dip_b2_ * hp_y - dip_a2_ * dip_y;

        const float pres_y = pres_b0_ * dip_y + pres_z1_;
        pres_z1_ = pres_b1_ * dip_y - pres_a1_ * pres_y + pres_z2_;
        pres_z2_ = pres_b2_ * dip_y - pres_a2_ * pres_y;

        // Cardioid proximity effect: <120 Hz low-shelf capped at +3.5 dB below 0.35 m, flat >= 1.0 m
        const float prox_t = std::clamp((1.0f - dist_m) / (1.0f - 0.35f), 0.0f, 1.0f);
        const float db_prox = 3.5f * prox_t * prox_t;
        const float v0 = std::pow(10.0f, db_prox / 20.0f);
        constexpr float k_prox = 0.00785415f; // tan(pi * 120 / 48000)
        const float inv_d = 1.0f / (1.0f + k_prox);
        const float sb0 = (1.0f + v0 * k_prox) * inv_d;
        const float sb1 = (v0 * k_prox - 1.0f) * inv_d;
        const float sa1 = (k_prox - 1.0f) * inv_d;
        const float prox_y = sb0 * pres_y + sb1 * prox_x1_ - sa1 * prox_y1_;
        prox_x1_ = pres_y;
        prox_y1_ = prox_y;

        const float y = lp_b0_ * prox_y + lp_z1_;
        lp_z1_ = lp_b1_ * prox_y - lp_a1_ * y + lp_z2_;
        lp_z2_ = lp_b2_ * prox_y - lp_a2_ * y;
        if (!std::isfinite(y)) { reset(); return 0.0f; }
        return y;
    }

private:
    void init_biquads() noexcept {
        constexpr float fs = 48000.0f;
        auto make_hp = [&](float fc) {
            constexpr float q = 0.7071068f;
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cw = std::cos(w0), a = std::sin(w0) / (2.0f * q), a0 = 1.0f + a;
            hp_b0_ = ((1.0f + cw) * 0.5f) / a0; hp_b1_ = -(1.0f + cw) / a0; hp_b2_ = hp_b0_;
            hp_a1_ = (-2.0f * cw) / a0; hp_a2_ = (1.0f - a) / a0;
        };
        auto make_lp = [&](float fc) {
            constexpr float q = 0.7071068f;
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cw = std::cos(w0), a = std::sin(w0) / (2.0f * q), a0 = 1.0f + a;
            lp_b0_ = ((1.0f - cw) * 0.5f) / a0; lp_b1_ = (1.0f - cw) / a0; lp_b2_ = lp_b0_;
            lp_a1_ = (-2.0f * cw) / a0; lp_a2_ = (1.0f - a) / a0;
        };
        auto make_peak = [&](float fc, float q, float db, float& b0, float& b1, float& b2, float& a1, float& a2) {
            const float ag = std::pow(10.0f, db / 40.0f);
            const float w0 = 2.0f * std::numbers::pi_v<float> * (fc / fs);
            const float cw = std::cos(w0), a = std::sin(w0) / (2.0f * q), a0 = 1.0f + a / ag;
            b0 = (1.0f + a * ag) / a0; b1 = (-2.0f * cw) / a0; b2 = (1.0f - a * ag) / a0;
            a1 = (-2.0f * cw) / a0; a2 = (1.0f - a / ag) / a0;
        };
        make_hp(45.0f);
        make_peak(420.0f, 1.2f, -2.0f, dip_b0_, dip_b1_, dip_b2_, dip_a1_, dip_a2_);
        make_peak(5500.0f, 1.4f, 3.5f, pres_b0_, pres_b1_, pres_b2_, pres_a1_, pres_a2_);
        make_lp(14500.0f);
    }

    float hp_b0_{0}, hp_b1_{0}, hp_b2_{0}, hp_a1_{0}, hp_a2_{0}, hp_z1_{0}, hp_z2_{0};
    float dip_b0_{1}, dip_b1_{0}, dip_b2_{0}, dip_a1_{0}, dip_a2_{0}, dip_z1_{0}, dip_z2_{0};
    float pres_b0_{1}, pres_b1_{0}, pres_b2_{0}, pres_a1_{0}, pres_a2_{0}, pres_z1_{0}, pres_z2_{0};
    float lp_b0_{0}, lp_b1_{0}, lp_b2_{0}, lp_a1_{0}, lp_a2_{0}, lp_z1_{0}, lp_z2_{0};
    float prox_x1_{0}, prox_y1_{0}, beam_f_{0}, beam_r_{0}, room_lp1_{0}, room_lp2_{0};
};


template <std::size_t CAP = 65536>
class SpscAudioTap {
public:
    void push(float s) noexcept {
        const std::size_t w = write_.load(std::memory_order_relaxed);
        const std::size_t next = (w + 1) & (CAP - 1);
        if (next != read_.load(std::memory_order_acquire)) {
            buf_[w] = s;
            write_.store(next, std::memory_order_release);
        }
    }

    template <typename Fn>
    void drain(Fn&& fn) noexcept {
        std::size_t r = read_.load(std::memory_order_relaxed);
        const std::size_t w = write_.load(std::memory_order_acquire);
        while (r != w) {
            fn(buf_[r]);
            r = (r + 1) & (CAP - 1);
        }
        read_.store(r, std::memory_order_release);
    }

private:
    std::vector<float> buf_{std::vector<float>(CAP, 0.0f)};
    std::atomic<std::size_t> write_{0};
    std::atomic<std::size_t> read_{0};
};

class AudioEngine {
public:
    static constexpr ma_uint32 SAMPLE_RATE = 48000;

    std::atomic<float> throttle{0.0f};
    std::atomic<float> compression_ratio{HARLEY_SPEC.comp_ratio};
    std::atomic<bool> ignition_cmd{true};
    std::atomic<bool> starter_cmd{false};
    std::atomic<int> gear_cmd{0};
    std::atomic<float> clutch_cmd{1.0f};
    std::atomic<float> mic_dist_m{0.50f};
    std::atomic<float> mic_angle_deg{25.0f};

    void shift_gear(int delta) noexcept {
        const int max_g = (desired_cadence_.load(std::memory_order_relaxed) == static_cast<int>(CrankCadence::CROSSPLANE_V8)) ? 6 : 5;
        gear_cmd.store(std::clamp(gear_cmd.load(std::memory_order_relaxed) + delta, 0, max_g), std::memory_order_relaxed);
    }
    void set_gear(int g) noexcept { gear_cmd.store(g, std::memory_order_relaxed); }
    void set_clutch(float c) noexcept { clutch_cmd.store(std::clamp(c, 0.0f, 1.0f), std::memory_order_relaxed); }
    void set_cold_start() noexcept {
        ignition_cmd.store(false, std::memory_order_relaxed);
        starter_cmd.store(false, std::memory_order_relaxed);
        engine_.set_stopped();
        last_rpm_.store(0.0f, std::memory_order_relaxed);
    }
    void set_starter(bool engaged) noexcept {
        if (engaged) {
            ignition_cmd.store(true, std::memory_order_relaxed);
        }
        starter_cmd.store(engaged, std::memory_order_relaxed);
    }
    void set_ignition(bool on) noexcept {
        ignition_cmd.store(on, std::memory_order_relaxed);
        if (!on) {
            starter_cmd.store(false, std::memory_order_relaxed);
        }
    }
    [[nodiscard]] float vehicle_mph() const noexcept { return last_mph_.load(std::memory_order_relaxed); }
    [[nodiscard]] int current_gear() const noexcept { return engine_.gear; }

    AudioEngine() = default;

    ~AudioEngine() {
        stop();
    }

    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    bool start() {
        ma_device_config config = ma_device_config_init(ma_device_type_playback);
        config.playback.format = ma_format_f32;
        config.playback.channels = 2;
        config.sampleRate = SAMPLE_RATE;
        config.periodSizeInFrames = 1024;
        config.periods = 3;
        config.dataCallback = &AudioEngine::data_callback;
        config.pUserData = this;

        if (ma_device_init(nullptr, &config, &device_) != MA_SUCCESS) {
            return false;
        }
        initialized_ = true;

        if (ma_device_start(&device_) != MA_SUCCESS) {
            ma_device_uninit(&device_);
            initialized_ = false;
            return false;
        }
        return true;
    }

    void stop() {
        if (initialized_) {
            ma_device_uninit(&device_);
            initialized_ = false;
        }
    }

    void trigger_puff_or_blip() noexcept {
        if (engine_mode_.load(std::memory_order_relaxed)) {
            blip_timer_s_.store(0.18f, std::memory_order_relaxed);
        } else {
            puff_trigger_.store(true, std::memory_order_relaxed);
        }
    }

    void set_space_held(bool held) noexcept {
        space_held_.store(held, std::memory_order_relaxed);
    }

    void toggle_engine_mode() noexcept {
        const bool next = !engine_mode_.load(std::memory_order_relaxed);
        engine_mode_.store(next, std::memory_order_relaxed);
    }

    void toggle_exhaust_mode() noexcept {
        const int cur = desired_exhaust_mode_.load(std::memory_order_relaxed);
        const int next = (cur == static_cast<int>(ExhaustMode::TWO_INTO_ONE))
            ? static_cast<int>(ExhaustMode::STAGGERED_DUALS)
            : static_cast<int>(ExhaustMode::TWO_INTO_ONE);
        desired_exhaust_mode_.store(next, std::memory_order_relaxed);
    }

    void toggle_cadence() noexcept {
        const int cur = desired_cadence_.load(std::memory_order_relaxed);
        const int next = (cur + 1) % 3;
        desired_cadence_.store(next, std::memory_order_relaxed);
    }

    void set_cadence(CrankCadence c) noexcept {
        desired_cadence_.store(static_cast<int>(c), std::memory_order_relaxed);
    }

    void cycle_env() noexcept {
        const int next = (env_mode_.load(std::memory_order_relaxed) + 1) % 3;
        env_mode_.store(next, std::memory_order_relaxed);
    }

    SimSnapshot read_snapshot() noexcept {
        return snapshot_buffer_.read();
    }

    template <typename Fn>
    void drain_audio_tap(Fn&& fn) noexcept {
        audio_tap_.drain(std::forward<Fn>(fn));
    }

    float run_headless_diag(bool run_engine, int num_frames, float test_throttle) noexcept {
        engine_mode_.store(run_engine, std::memory_order_relaxed);
        throttle.store(test_throttle, std::memory_order_relaxed);
        if (!run_engine) {
            puff_trigger_.store(true, std::memory_order_relaxed);
        }
        float peak = 0.0f;
        for (int i = 0; i < num_frames; ++i) {
            const auto [l, r] = next_stereo_sample();
            peak = std::max(peak, std::max(std::abs(l), std::abs(r)));
        }
        return peak;
    }

    [[nodiscard]] float step_diag_signed(bool run_engine, float test_throttle) noexcept {
        engine_mode_.store(run_engine, std::memory_order_relaxed);
        throttle.store(test_throttle, std::memory_order_relaxed);
        const auto [l, r] = next_stereo_sample();
        return 0.5f * (l + r);
    }

    [[nodiscard]] float current_rpm() const noexcept {
        return last_rpm_.load(std::memory_order_relaxed);
    }

    [[nodiscard]] float last_evo_f_bar() const noexcept {
        return engine_.front.last_evo_p_cyl_pa / 100000.0f;
    }

    [[nodiscard]] float last_evo_r_bar() const noexcept {
        return engine_.rear.last_evo_p_cyl_pa / 100000.0f;
    }

    [[nodiscard]] float last_peak_f_bar() const noexcept {
        return engine_.front.last_peak_p_cyl_pa / 100000.0f;
    }

    [[nodiscard]] float t_dp() const noexcept { return engine_.pipe_f.cells[NUM_CELLS-1].p - P_AMB; } [[nodiscard]] float t_u() const noexcept { return engine_.pipe_f.cells[NUM_CELLS-1].u; } [[nodiscard]] float t_t() const noexcept { return engine_.pipe_f.cells[NUM_CELLS-1].t; } [[nodiscard]] float last_peak_r_bar() const noexcept {
        return engine_.rear.last_peak_p_cyl_pa / 100000.0f;
    }

private:
    static void data_callback(
        ma_device* device,
        void* output,
        const void* /*input*/,
        ma_uint32 frame_count
    ) {
        auto* self = static_cast<AudioEngine*>(device->pUserData);
        auto* out = static_cast<float*>(output);
        const auto t_start = std::chrono::steady_clock::now();

        float last = 0.0f;
        float buf_peak = 0.0f;
        float max_delta = 0.0f;
        float sum_sq = 0.0f;
        int zc_count = 0;
        float prev_s = self->prev_cb_sample_;
        for (ma_uint32 i = 0; i < frame_count; ++i) {
            const auto [l, r] = self->next_stereo_sample();
            out[2 * i] = l;
            out[2 * i + 1] = r;
            const float mono = 0.5f * (l + r);
            self->audio_tap_.push(mono);
            last = mono;
            buf_peak = std::max(buf_peak, std::max(std::abs(l), std::abs(r)));
            max_delta = std::max(max_delta, std::abs(mono - prev_s));
            sum_sq += mono * mono;
            if ((mono >= 0.0f && prev_s < 0.0f) || (mono < 0.0f && prev_s >= 0.0f)) {
                ++zc_count;
            }
            prev_s = mono;
        }
        self->prev_cb_sample_ = prev_s;
        const auto t_end = std::chrono::steady_clock::now();
        const float cb_us = static_cast<float>(std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count());

        self->ui_peak_hold_ = buf_peak;
        const float rms = (frame_count > 0) ? std::sqrt(sum_sq / static_cast<float>(frame_count)) : 0.0f;
        const float dur_s = (frame_count > 0) ? (static_cast<float>(frame_count) / static_cast<float>(SAMPLE_RATE)) : 1.0f;
        const float zc_hz = (static_cast<float>(zc_count) * 0.5f) / dur_s;

        SimSnapshot snap;
        self->engine_.fill_ui_cells(snap.cells, snap.cells_r);
        snap.last_audio = last;
        snap.peak_audio = self->ui_peak_hold_;
        snap.rms_audio = rms;
        snap.zc_freq_hz = zc_hz;
        snap.max_delta = max_delta;
        snap.cb_us = cb_us;
        const auto& snap_spec = (self->engine_.cadence == CrankCadence::CROSSPLANE_V8) ? V8_350_SPEC : HARLEY_SPEC;
        snap.p_cyl_f_pa = self->engine_.front.pressure_pa(snap_spec, self->engine_.compression_ratio);
        snap.p_cyl_r_pa = self->engine_.rear.pressure_pa(snap_spec, self->engine_.compression_ratio);
        snap.lift_f_m = self->engine_.front.last_exh_lift_m;
        snap.lift_r_m = self->engine_.rear.last_exh_lift_m;
        snap.crank_f_deg = self->engine_.front.crank_deg;
        snap.crank_r_deg = self->engine_.rear.crank_deg;
        snap.rpm = self->engine_.rpm;
        snap.gear = self->engine_.gear;
        snap.clutch = self->engine_.clutch;
        snap.mph = self->engine_.vehicle_mph();
        snap.throttle = self->engine_.throttle;
        snap.compression_ratio = self->engine_.compression_ratio;
        snap.engine_mode = self->engine_.engine_mode;
        snap.ignition_on = self->engine_.ignition_on;
        snap.starter_engaged = self->engine_.starter_engaged;
        snap.exhaust_mode = self->engine_.exhaust_mode;
        snap.cadence = self->engine_.cadence;
        snap.env = static_cast<AcousticEnv>(self->env_mode_.load(std::memory_order_relaxed));
        self->snapshot_buffer_.write(snap);
    }

    std::pair<float, float> next_stereo_sample() noexcept {
        const auto want_exh = static_cast<ExhaustMode>(desired_exhaust_mode_.load(std::memory_order_relaxed));
        if (want_exh != engine_.exhaust_mode) {
            engine_.exhaust_mode = want_exh;
            engine_.reset_pipes_only(); // Preserve RPM & flywheel omega on [P] pipe switch
            decim_.clear();
            aperture_lp_.reset();
            sm57_l_.reset(); sm57_r_.reset(); delay_f_.clear(); delay_r_.clear();
            sm57_l_.reset(); sm57_r_.reset(); delay_f_.clear(); delay_r_.clear();
            sm57_l_.reset(); sm57_r_.reset(); delay_f_.clear(); delay_r_.clear();
            steel_shell_.reset();
            dc_prev_in_ = dc_prev_out_ = 0.0f;
        }

        const auto want_cadence = static_cast<CrankCadence>(desired_cadence_.load(std::memory_order_relaxed));
        if (want_cadence != engine_.cadence) {
            engine_.set_cadence(want_cadence);
            gear_cmd.store(0, std::memory_order_relaxed);
            engine_.veh_speed_mps = 0.0f;
            engine_.reset_pipes_only();
            decim_.clear();
            aperture_lp_.set_v8_voicing(want_cadence == CrankCadence::CROSSPLANE_V8);
            aperture_lp_.reset();
            steel_shell_.reset();
            dc_prev_in_ = dc_prev_out_ = 0.0f;
        }

        const bool want_engine = engine_mode_.load(std::memory_order_relaxed);
        if (want_engine != engine_.engine_mode) {
            engine_.engine_mode = want_engine;
            engine_.reset();
            decim_.clear();
            aperture_lp_.reset();
            steel_shell_.reset();
            dc_prev_in_ = dc_prev_out_ = 0.0f;
        }

        float target_thr = std::clamp(throttle.load(std::memory_order_relaxed), 0.0f, 1.0f);
        float blip = blip_timer_s_.load(std::memory_order_relaxed);
        if (blip > 0.0f) {
            blip = std::max(blip - (1.0f / static_cast<float>(SAMPLE_RATE)), 0.0f);
            blip_timer_s_.store(blip, std::memory_order_relaxed);
        }
        if (space_held_.load(std::memory_order_relaxed) || blip > 0.0f) {
            target_thr = 1.0f;
        }

        constexpr float dt_audio = 1.0f / static_cast<float>(SAMPLE_RATE);
        const float rate = (target_thr > smoothed_throttle_) ? (dt_audio / 0.020f) : (dt_audio / 0.030f);
        smoothed_throttle_ = std::clamp(smoothed_throttle_ + (target_thr - smoothed_throttle_) * std::min(rate, 1.0f), 0.0f, 1.0f);
        engine_.compression_ratio = std::clamp(compression_ratio.load(std::memory_order_relaxed), 8.0f, 13.5f);
        engine_.ignition_on = ignition_cmd.load(std::memory_order_relaxed);
        engine_.starter_engaged = starter_cmd.load(std::memory_order_relaxed);
        engine_.throttle = smoothed_throttle_;
        {
            const int max_g = (engine_.cadence == CrankCadence::CROSSPLANE_V8) ? 6 : 5;
            engine_.gear = std::clamp(gear_cmd.load(std::memory_order_relaxed), 0, max_g);
            engine_.clutch_target = clutch_cmd.load(std::memory_order_relaxed);
        }

        if (!want_engine && puff_trigger_.exchange(false, std::memory_order_relaxed)) {
            engine_.trigger_single_puff();
        }

        // Step 48 kHz RK2 physics -> per-pipe pure physical monopole radiation
        const auto [rad_f_raw, rad_r_raw] = engine_.step_coupled_stereo(DT_PHYSICS);
        last_rpm_.store(engine_.rpm, std::memory_order_relaxed);
        last_mph_.store(engine_.vehicle_mph(), std::memory_order_relaxed);

        const float rad_f = std::isfinite(rad_f_raw) ? rad_f_raw : 0.0f;
        const float rad_r = std::isfinite(rad_r_raw) ? rad_r_raw : 0.0f;
        delay_f_.push(rad_f);
        delay_r_.push(rad_r);

        const bool is_v8 = (engine_.cadence == CrankCadence::CROSSPLANE_V8);
        const float dist = std::clamp(mic_dist_m.load(std::memory_order_relaxed), 0.25f, 3.50f);
        const float ang_rad = std::clamp(mic_angle_deg.load(std::memory_order_relaxed), 0.0f, 75.0f) * (std::numbers::pi_v<float> / 180.0f);

        // 3D Tailpipe coordinates & exit vectors
        const Vec3 tip_f = is_v8 ? Vec3{0.0f, -0.58f, 0.28f} : Vec3{-0.15f, 0.24f, 0.30f};
        const Vec3 tip_r = is_v8 ? Vec3{0.0f,  0.58f, 0.28f} : Vec3{ 0.10f, 0.26f, 0.38f};
        const Vec3 ax_f  = is_v8 ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.985f, 0.174f, 0.0f};
        const Vec3 ax_r  = is_v8 ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.985f, 0.174f, 0.0f};

        // Stereo SM57 pair: distance behind exhaust, angle off-axis, height 0.65 m, 0.24 m capsule spacing
        const float side_sign = is_v8 ? 0.0f : 1.0f;
        const Vec3 mid_pos{dist * std::cos(ang_rad), side_sign * dist * std::sin(ang_rad) + (is_v8 ? 0.0f : 0.25f), 0.65f};
        const Vec3 aim_dir = norm3(Vec3{0.0f, is_v8 ? 0.0f : 0.25f, 0.34f} - mid_pos);
        const Vec3 lat_dir = norm3(Vec3{-aim_dir.y, aim_dir.x, 0.0f});
        const Vec3 cap_l = mid_pos - lat_dir * 0.12f;
        const Vec3 cap_r = mid_pos + lat_dir * 0.12f;

        constexpr float inv_c_fs = static_cast<float>(SAMPLE_RATE) / 343.0f;
        auto sample_capsule = [&](Vec3 cap, SM57Capsule& sm57) noexcept -> float {
            auto cardioid_tap = [&](const FracDelayLine<2048>& dl, Vec3 src, float refl) noexcept {
                const Vec3 v = cap - src;
                const float r = std::max(len3(v), 0.12f);
                const float cos_phi = dot3(aim_dir, (src - cap) * (1.0f / r));
                const float card = 0.5f * (1.0f + std::clamp(cos_phi, -1.0f, 1.0f));
                return dl.read_delay(r * inv_c_fs) * (1.10f / r) * card * refl;
            };
            auto direct_and_beaming = [&](const FracDelayLine<2048>& dl, Vec3 tip, Vec3 pipe_ax, bool is_front) noexcept {
                const Vec3 v_dir = cap - tip;
                const float r_dir = std::max(len3(v_dir), 0.12f);
                const float sig_d = cardioid_tap(dl, tip, 1.0f);
                const float cos_th = std::max(dot3(pipe_ax, v_dir * (1.0f / r_dir)), 0.0f);
                const float fc_beam = 1800.0f + 14000.0f * (cos_th * std::sqrt(cos_th));
                return is_front ? sm57.process_beam_f(sig_d, fc_beam) : sm57.process_beam_r(sig_d, fc_beam);
            };
            auto shop_bay_images = [&](const FracDelayLine<2048>& dl, Vec3 tip, float& out_1st, float& out_2nd) noexcept {
                // 6-surface workshop bay: 6.0m x 6.0m x 3.2m ceiling (floor refl=0.85, walls/ceiling refl=0.72)
                out_1st += cardioid_tap(dl, {tip.x, tip.y, -tip.z}, 0.85f);
                out_1st += cardioid_tap(dl, {tip.x, tip.y, 6.4f - tip.z}, 0.72f);
                out_1st += cardioid_tap(dl, {-6.0f - tip.x, tip.y, tip.z}, 0.72f);
                out_1st += cardioid_tap(dl, { 6.0f - tip.x, tip.y, tip.z}, 0.72f);
                out_1st += cardioid_tap(dl, {tip.x, -6.0f - tip.y, tip.z}, 0.72f);
                out_1st += cardioid_tap(dl, {tip.x,  6.0f - tip.y, tip.z}, 0.72f);
                // 2nd-order corner bounces (floor+walls & wall+wall)
                constexpr float r_fw = 0.85f * 0.72f;
                constexpr float r_ww = 0.72f * 0.72f;
                out_2nd += cardioid_tap(dl, {-6.0f - tip.x, tip.y, -tip.z}, r_fw);
                out_2nd += cardioid_tap(dl, { 6.0f - tip.x, tip.y, -tip.z}, r_fw);
                out_2nd += cardioid_tap(dl, {tip.x, -6.0f - tip.y, -tip.z}, r_fw);
                out_2nd += cardioid_tap(dl, {tip.x,  6.0f - tip.y, -tip.z}, r_fw);
                out_2nd += cardioid_tap(dl, {-6.0f - tip.x, -6.0f - tip.y, tip.z}, r_ww);
                out_2nd += cardioid_tap(dl, { 6.0f - tip.x, -6.0f - tip.y, tip.z}, r_ww);
                out_2nd += cardioid_tap(dl, {-6.0f - tip.x,  6.0f - tip.y, tip.z}, r_ww);
                out_2nd += cardioid_tap(dl, { 6.0f - tip.x,  6.0f - tip.y, tip.z}, r_ww);
            };
            const float direct_sig = direct_and_beaming(delay_f_, tip_f, ax_f, true) + direct_and_beaming(delay_r_, tip_r, ax_r, false);
            float refl_1st = 0.0f;
            float refl_2nd = 0.0f;
            shop_bay_images(delay_f_, tip_f, refl_1st, refl_2nd);
            shop_bay_images(delay_r_, tip_r, refl_1st, refl_2nd);
            const float raw_cap = direct_sig + sm57.process_room1(refl_1st) + sm57.process_room2(refl_2nd);
            return sm57.process(raw_cap, dist);
        };

        const float cap_out_l = sample_capsule(cap_l, sm57_l_);
        const float cap_out_r = sample_capsule(cap_r, sm57_r_);

        // Gain staging & SM57 transformer magnetic soft-saturation
        const float rpm_exp = 0.55f;
        const float rpm_scale_t = std::pow(1.0f + std::max(engine_.rpm - 900.0f, 0.0f) / 3600.0f, rpm_exp);
        const float load_scale_t = 1.0f + (is_v8 ? 0.55f : 0.45f) * std::clamp(engine_.throttle, 0.0f, 1.0f);
        const float base_div = is_v8 ? 24500.0f : 52000.0f;
        constexpr float a_g = (1.0f / static_cast<float>(SAMPLE_RATE)) / ((1.0f / static_cast<float>(SAMPLE_RATE)) + 0.002f);
        if (!gains_init_) { g_rpm_scale_ = rpm_scale_t; g_load_scale_ = load_scale_t; gains_init_ = true; }
        g_rpm_scale_ += a_g * (rpm_scale_t - g_rpm_scale_);
        g_load_scale_ += a_g * (load_scale_t - g_load_scale_);
        const float div = base_div * g_rpm_scale_ * g_load_scale_;

        auto shape_out = [&](float ch) noexcept {
            const float raw = ch / div;
            // Subtle SM57 transformer magnetic soft-saturation on extreme transient peaks
            const float sat = (std::abs(raw) > 0.65f)
                ? (std::copysign(0.65f, raw) + 0.21f * std::tanh((raw - std::copysign(0.65f, raw)) / 0.21f))
                : raw;
            return std::isfinite(sat) ? std::clamp(sat, -0.86f, 0.86f) : 0.0f;
        };
        return {shape_out(cap_out_l), shape_out(cap_out_r)};
    }

    ma_device device_{};
    bool initialized_{false};

    EngineSim engine_{};
    std::atomic<int> desired_exhaust_mode_{static_cast<int>(ExhaustMode::STAGGERED_DUALS)};
    std::atomic<int> desired_cadence_{static_cast<int>(CrankCadence::HARLEY_45)};
    std::atomic<bool> engine_mode_{true};
    std::atomic<bool> puff_trigger_{false};
    std::atomic<bool> space_held_{false};
    std::atomic<float> blip_timer_s_{0.0f};
    std::atomic<float> last_rpm_{900.0f};
    std::atomic<int> env_mode_{static_cast<int>(AcousticEnv::OpenAirGround)};

    FracDelayLine<2048> delay_f_{};
    FracDelayLine<2048> delay_r_{};
    SM57Capsule sm57_l_{};
    SM57Capsule sm57_r_{};
    DecimationFIR decim_{};
    ApertureLP1800 aperture_lp_{};
    SteelPipeShell steel_shell_{};
    ImageSourceReverb reverb_l_{};
    ImageSourceReverb reverb_r_{};
    float smoothed_throttle_{0.0f};
    bool gains_init_{false};
    float g_rpm_scale_{1.0f};
    float g_load_scale_{1.0f};
    float g_idle_boost_{1.0f};
    float g_overrun_{1.0f};
    std::atomic<float> last_mph_{0.0f};
    float dc_prev_in_{0.0f};
    float dc_prev_out_{0.0f};
    float prev_cb_sample_{0.0f};
    float ui_peak_hold_{0.0f};
    LockFreeSnapshotBuffer snapshot_buffer_{};
    SpscAudioTap<65536> audio_tap_{};
};

} // namespace vaile
