#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <numbers>
#include <vector>

#include "raylib.h"

namespace vaile {

class MelodicSpectrogram {
public:
    static constexpr int FFT_SIZE = 8192;
    static constexpr int HOP_SIZE = 2048;
    static constexpr int SPEC_W = 1408; // 1408 / (48000 / 2048) = 60.07 s
    static constexpr int SPEC_H = 256;
    static constexpr float SAMPLE_RATE = 48000.0f;
    static constexpr float F_MIN = 35.0f;
    static constexpr float F_MAX = 1250.0f;
    static constexpr float DB_RANGE = 90.0f;

    MelodicSpectrogram() : ring_(FFT_SIZE, 0.0f), hann_(FFT_SIZE, 0.0f), fft_buf_(FFT_SIZE) {
        pixels_.assign(static_cast<std::size_t>(SPEC_W * SPEC_H), Color{4, 6, 14, 255});
        for (int i = 0; i < FFT_SIZE; ++i) {
            hann_[i] = 0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(FFT_SIZE - 1)));
        }
        // Precompute log-frequency bin mapping for rows 0 (top=1250 Hz) .. SPEC_H-1 (bottom=35 Hz)
        const float log_min = std::log(F_MIN);
        const float log_max = std::log(F_MAX);
        const float hz_per_bin = SAMPLE_RATE / static_cast<float>(FFT_SIZE);
        for (int y = 0; y < SPEC_H; ++y) {
            const float t = 1.0f - static_cast<float>(y) / static_cast<float>(SPEC_H - 1);
            const float f = std::exp(log_min + t * (log_max - log_min));
            row_bin_[y] = f / hz_per_bin;
        }
    }

    ~MelodicSpectrogram() {
        if (gpu_ready_) {
            UnloadTexture(tex_);
        }
    }

    void init_gpu() {
        if (gpu_ready_) return;
        Image img{};
        img.data = pixels_.data();
        img.width = SPEC_W;
        img.height = SPEC_H;
        img.mipmaps = 1;
        img.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
        tex_ = LoadTextureFromImage(img);
        SetTextureFilter(tex_, TEXTURE_FILTER_BILINEAR);
        gpu_ready_ = true;
    }

    void feed_sample(float s) noexcept {
        if (frozen) return;
        ring_[ring_w_] = s;
        ring_w_ = (ring_w_ + 1) & (FFT_SIZE - 1);
        ++hop_accum_;
        if (hop_accum_ >= HOP_SIZE) {
            hop_accum_ = 0;
            compute_column();
        }
    }

    void draw(Rectangle rect, const char* preset_label, float rpm) {
        if (!gpu_ready_) {
            init_gpu();
        }
        if (dirty_cols_ > 0) {
            // Upload only newly written column(s) to GPU (< 0.1 ms)
            const int n = std::min(dirty_cols_, SPEC_W);
            for (int k = 0; k < n; ++k) {
                const int col = (write_col_ - n + k + SPEC_W) % SPEC_W;
                for (int y = 0; y < SPEC_H; ++y) {
                    col_buf_[y] = pixels_[static_cast<std::size_t>(y * SPEC_W + col)];
                }
                UpdateTextureRec(tex_, Rectangle{static_cast<float>(col), 0.0f, 1.0f, static_cast<float>(SPEC_H)}, col_buf_.data());
            }
            dirty_cols_ = 0;
        }

        // Draw background & 2-slice UV-wrapped ring texture so -60s is left and 0s (now) is right
        DrawRectangleRec(rect, Color{6, 8, 16, 255});
        const float split = static_cast<float>(write_col_) / static_cast<float>(SPEC_W);
        const float w_left = (1.0f - split) * rect.width;
        const float w_right = split * rect.width;
        if (w_left > 0.5f) {
            DrawTexturePro(
                tex_,
                Rectangle{static_cast<float>(write_col_), 0.0f, static_cast<float>(SPEC_W - write_col_), static_cast<float>(SPEC_H)},
                Rectangle{rect.x, rect.y, w_left, rect.height},
                Vector2{0.0f, 0.0f}, 0.0f, WHITE
            );
        }
        if (w_right > 0.5f) {
            DrawTexturePro(
                tex_,
                Rectangle{0.0f, 0.0f, static_cast<float>(write_col_), static_cast<float>(SPEC_H)},
                Rectangle{rect.x + w_left, rect.y, w_right, rect.height},
                Vector2{0.0f, 0.0f}, 0.0f, WHITE
            );
        }
        DrawRectangleLinesEx(rect, 1.0f, DARKGRAY);

        // Y-axis melodic frequency markers (35 .. 1250 Hz)
        constexpr std::array<int, 11> freqs{35, 55, 82, 110, 147, 220, 330, 440, 660, 880, 1250};
        const float log_min = std::log(F_MIN);
        const float log_max = std::log(F_MAX);
        for (int f : freqs) {
            const float t = (std::log(static_cast<float>(f)) - log_min) / (log_max - log_min);
            const float py = rect.y + (1.0f - t) * rect.height;
            DrawLineEx(Vector2{rect.x, py}, Vector2{rect.x + rect.width, py}, 1.0f, Color{255, 255, 255, 24});
            DrawText(TextFormat("%d", f), static_cast<int>(rect.x - 36.0f), static_cast<int>(py - 6.0f), 11, LIGHTGRAY);
        }

        // X-axis time markers (-60s, -45s, -30s, -15s, 0s)
        constexpr std::array<int, 5> times{-60, -45, -30, -15, 0};
        for (int s : times) {
            const float tx = rect.x + (static_cast<float>(s + 60) / 60.0f) * rect.width;
            DrawLineEx(Vector2{tx, rect.y}, Vector2{tx, rect.y + rect.height}, 1.0f, Color{255, 255, 255, 24});
            DrawText(TextFormat("%ds", s), static_cast<int>(tx - 10.0f), static_cast<int>(rect.y + rect.height + 3.0f), 11, LIGHTGRAY);
        }
        (void)preset_label;
        (void)rpm;
    }

    bool export_png(const char* preset_tag, float rpm, std::string* out_path = nullptr) const {
        std::string dir = "captures";
#ifdef _WIN32
        if (const char* up = std::getenv("USERPROFILE")) {
            if (up[0] != '\0') {
                dir = std::string(up) + "\\Pictures\\Vaile-Sim";
            }
        }
#endif
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        const std::time_t now = std::time(nullptr);
        char path[320]{};
        std::snprintf(path, sizeof(path), "%s/sm57_melodic_%s_%lld.png", dir.c_str(), preset_tag, static_cast<long long>(now));

        // Unroll circular buffer into chronological Image with margins for axes & header
        constexpr int ML = 48, MR = 16, MT = 28, MB = 24;
        const int W = ML + SPEC_W + MR;
        const int H = MT + SPEC_H + MB;
        Image img = GenImageColor(W, H, Color{12, 14, 20, 255});
        for (int x = 0; x < SPEC_W; ++x) {
            const int src_col = (write_col_ + x) % SPEC_W;
            for (int y = 0; y < SPEC_H; ++y) {
                ImageDrawPixel(&img, ML + x, MT + y, pixels_[static_cast<std::size_t>(y * SPEC_W + src_col)]);
            }
        }
        ImageDrawRectangleLines(&img, Rectangle{static_cast<float>(ML), static_cast<float>(MT), static_cast<float>(SPEC_W), static_cast<float>(SPEC_H)}, 1, DARKGRAY);
        if (IsWindowReady()) ImageDrawText(&img, TextFormat("SM57 Melodic Spectrogram (35-1250 Hz, 60s) | %s | RPM: %.0f", preset_tag, rpm), ML, 6, 14, GOLD);
        constexpr std::array<int, 11> freqs{35, 55, 82, 110, 147, 220, 330, 440, 660, 880, 1250};
        const float log_min = std::log(F_MIN);
        const float log_max = std::log(F_MAX);
        for (int f : freqs) {
            const float t = (std::log(static_cast<float>(f)) - log_min) / (log_max - log_min);
            const int py = MT + static_cast<int>((1.0f - t) * static_cast<float>(SPEC_H - 1));
            if (IsWindowReady()) ImageDrawText(&img, TextFormat("%d", f), 6, py - 5, 10, LIGHTGRAY);
        }
        constexpr std::array<int, 5> times{-60, -45, -30, -15, 0};
        for (int s : times) {
            const int tx = ML + static_cast<int>((static_cast<float>(s + 60) / 60.0f) * static_cast<float>(SPEC_W - 1));
            if (IsWindowReady()) ImageDrawText(&img, TextFormat("%ds", s), std::max(tx - 12, ML), MT + SPEC_H + 5, 10, LIGHTGRAY);
        }
        const bool ok = ExportImage(img, path);
        UnloadImage(img);
        if (ok && out_path) {
            *out_path = path;
        }
        return ok;
    }

    bool frozen{false};

private:
    static Color sunset_palette(float norm) noexcept {
        // Dark-blue -> violet -> red -> yellow Sunset palette
        const float t = std::clamp(norm, 0.0f, 1.0f);
        struct Stop { float t; float r, g, b; };
        constexpr std::array<Stop, 5> stops{{
            {0.00f,   4.0f,   6.0f,  18.0f},
            {0.25f,  26.0f,  24.0f, 110.0f},
            {0.52f, 125.0f,  30.0f, 150.0f},
            {0.78f, 225.0f,  55.0f,  35.0f},
            {1.00f, 255.0f, 235.0f,  75.0f},
        }};
        for (std::size_t i = 0; i + 1 < stops.size(); ++i) {
            if (t <= stops[i + 1].t) {
                const float u = (t - stops[i].t) / (stops[i + 1].t - stops[i].t);
                return Color{
                    static_cast<unsigned char>(stops[i].r + u * (stops[i + 1].r - stops[i].r)),
                    static_cast<unsigned char>(stops[i].g + u * (stops[i + 1].g - stops[i].g)),
                    static_cast<unsigned char>(stops[i].b + u * (stops[i + 1].b - stops[i].b)),
                    255
                };
            }
        }
        return Color{255, 235, 75, 255};
    }

    void compute_column() noexcept {
        for (int i = 0; i < FFT_SIZE; ++i) {
            const float x = ring_[(ring_w_ + i) & (FFT_SIZE - 1)] * hann_[i];
            fft_buf_[i] = std::complex<float>(x, 0.0f);
        }
        fft_radix2(fft_buf_.data(), FFT_SIZE);

        constexpr float inv_norm = 2.0f / static_cast<float>(FFT_SIZE);
        for (int y = 0; y < SPEC_H; ++y) {
            const float b = row_bin_[y];
            const int b0 = std::clamp(static_cast<int>(b), 0, FFT_SIZE / 2 - 2);
            const float frac = b - static_cast<float>(b0);
            const float m0 = std::abs(fft_buf_[b0]) * inv_norm;
            const float m1 = std::abs(fft_buf_[b0 + 1]) * inv_norm;
            const float mag = std::max(m0 + frac * (m1 - m0), 1e-6f);
            const float db = 20.0f * std::log10(mag);
            const float norm = (db + DB_RANGE) / DB_RANGE;
            pixels_[static_cast<std::size_t>(y * SPEC_W + write_col_)] = sunset_palette(norm);
        }
        write_col_ = (write_col_ + 1) % SPEC_W;
        dirty_cols_ = std::min(dirty_cols_ + 1, SPEC_W);
    }

    static void fft_radix2(std::complex<float>* a, int n) noexcept {
        for (int i = 1, j = 0; i < n; ++i) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(a[i], a[j]);
        }
        for (int len = 2; len <= n; len <<= 1) {
            const float ang = -2.0f * std::numbers::pi_v<float> / static_cast<float>(len);
            const std::complex<float> wlen(std::cos(ang), std::sin(ang));
            for (int i = 0; i < n; i += len) {
                std::complex<float> w(1.0f, 0.0f);
                for (int j = 0; j < len / 2; ++j) {
                    const std::complex<float> u = a[i + j];
                    const std::complex<float> v = a[i + j + len / 2] * w;
                    a[i + j] = u + v;
                    a[i + j + len / 2] = u - v;
                    w *= wlen;
                }
            }
        }
    }

    std::vector<float> ring_;
    std::vector<float> hann_;
    std::vector<std::complex<float>> fft_buf_;
    std::array<float, SPEC_H> row_bin_{};
    std::array<Color, SPEC_H> col_buf_{};
    std::vector<Color> pixels_{};
    int ring_w_{0};
    int hop_accum_{0};
    int write_col_{0};
    int dirty_cols_{0};
    Texture2D tex_{};
    bool gpu_ready_{false};
};

} // namespace vaile
