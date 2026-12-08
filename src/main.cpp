#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string_view>
#include <vector>

#include "raylib.h"

#include "audio.hpp"
#include "spectrograph.hpp"
#include "gas_dynamics.hpp"
#include "win_res.hpp"

#include <numbers>

namespace {

Color pressure_to_color(float p) {
    const float t = std::clamp((p - vaile::P_AMB) / (400000.0f - vaile::P_AMB), -0.35f, 1.0f);

    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;

    if (t < 0.0f) {
        const float k = std::clamp(-t / 0.35f, 0.0f, 1.0f);
        r = 0.10f + 0.15f * k;
        g = 0.25f * (1.0f - k);
        b = 0.75f + 0.25f * k;
    } else if (t < 0.25f) {
        const float k = t / 0.25f;
        r = 0.08f;
        g = 0.25f + 0.55f * k;
        b = 0.80f + 0.15f * k;
    } else if (t < 0.55f) {
        const float k = (t - 0.25f) / 0.30f;
        r = 0.08f + 0.85f * k;
        g = 0.80f + 0.15f * k;
        b = 0.95f * (1.0f - k);
    } else {
        const float k = (t - 0.55f) / 0.45f;
        r = 0.95f + 0.05f * k;
        g = 0.95f * (1.0f - 0.80f * k);
        b = 0.08f;
    }

    return Color{
        static_cast<unsigned char>(std::clamp(r, 0.0f, 1.0f) * 255.0f),
        static_cast<unsigned char>(std::clamp(g, 0.0f, 1.0f) * 255.0f),
        static_cast<unsigned char>(std::clamp(b, 0.0f, 1.0f) * 255.0f),
        255,
    };
}

void draw_pipe_bar(
    const std::array<vaile::Cell, vaile::NUM_CELLS>& cells,
    float x0,
    float y0,
    float w,
    float h,
    const char* label
) {
    const float cell_w = w / static_cast<float>(vaile::NUM_CELLS);
    DrawText(label, static_cast<int>(x0), static_cast<int>(y0 - 18.0f), 14, LIGHTGRAY);
    for (std::size_t i = 0; i < vaile::NUM_CELLS; ++i) {
        const float x = x0 + static_cast<float>(i) * cell_w;
        DrawRectangleRec(Rectangle{x, y0, cell_w + 0.5f, h}, pressure_to_color(cells[i].p));
        DrawRectangleLinesEx(Rectangle{x, y0, cell_w, h}, 1.0f, Color{20, 26, 36, 100});
    }
    DrawLineEx(Vector2{x0, y0}, Vector2{x0 + w, y0}, 1.5f, Color{40, 50, 68, 255});
    DrawLineEx(Vector2{x0, y0 + h}, Vector2{x0 + w, y0 + h}, 1.5f, Color{40, 50, 68, 255});
}

enum class FontRole {
    Body,
    Bebas,
    Gagalin
};

struct UiFonts {
    Font body{};
    Font bebas{};
    Font gagalin{};
    bool has_body{false};
    bool has_bebas{false};
    bool has_gagalin{false};

    void load() {
        auto load_res = [](int res_id, const char* ext, int px, Font& out, bool& ok) {
            int sz = 0;
            const unsigned char* data = vaile::res::get_rcdata_bytes(res_id, sz);
            if (data && sz > 0) {
                out = LoadFontFromMemory(ext, data, sz, px, nullptr, 0);
                if (out.texture.id > 0) {
                    SetTextureFilter(out.texture, TEXTURE_FILTER_BILINEAR);
                    ok = true;
                }
            }
        };
        load_res(102, ".ttf", 52, bebas, has_bebas);
        load_res(103, ".otf", 64, gagalin, has_gagalin);
        load_res(104, ".ttf", 34, body, has_body);
    }

    void unload() {
        if (has_body) UnloadFont(body);
        if (has_bebas) UnloadFont(bebas);
        if (has_gagalin) UnloadFont(gagalin);
    }

    Font get(FontRole role) const {
        if (role == FontRole::Gagalin && has_gagalin) return gagalin;
        if (role == FontRole::Bebas && has_bebas) return bebas;
        if (has_body) return body;
        if (has_bebas) return bebas;
        return GetFontDefault();
    }

    float spacing_for(FontRole role) const {
        if (role == FontRole::Bebas) return 1.15f;
        if (role == FontRole::Gagalin) return 0.7f;
        return 0.25f;
    }

    void text(const char* s, float x, float y, float size, Color c, FontRole role = FontRole::Body) const {
        DrawTextEx(get(role), s, Vector2{x, y}, size, spacing_for(role), c);
    }

    float width(const char* s, float size, FontRole role = FontRole::Body) const {
        return MeasureTextEx(get(role), s, size, spacing_for(role)).x;
    }
};

void draw_solidcraft_logo(float x, float y) {
    DrawRectangleRounded(Rectangle{x, y, 28.0f, 28.0f}, 0.24f, 6, Color{37, 99, 235, 255});
    DrawRectangleRoundedLinesEx(Rectangle{x, y, 28.0f, 28.0f}, 0.24f, 6, 1.0f, Color{96, 165, 250, 200});
    const Vector2 c{x + 14.0f, y + 14.0f};
    DrawPolyLinesEx(c, 6, 8.5f, 30.0f, 1.6f, WHITE);
    DrawLineEx(c, Vector2{c.x, c.y + 8.0f}, 1.4f, WHITE);
    DrawLineEx(c, Vector2{c.x - 7.0f, c.y - 4.0f}, 1.4f, WHITE);
    DrawLineEx(c, Vector2{c.x + 7.0f, c.y - 4.0f}, 1.4f, WHITE);
}

void draw_cad_card(const UiFonts& fonts, Rectangle r, const char* title) {
    DrawRectangleRounded(r, 0.03f, 8, Color{18, 22, 31, 248});
    DrawRectangleRoundedLinesEx(r, 0.03f, 8, 1.0f, Color{40, 50, 68, 255});
    DrawRectangle(static_cast<int>(r.x + 1), static_cast<int>(r.y + 1), static_cast<int>(r.width - 2), 28, Color{23, 28, 40, 255});
    DrawLineEx(Vector2{r.x, r.y + 29.0f}, Vector2{r.x + r.width, r.y + 29.0f}, 1.0f, Color{38, 48, 66, 255});
    DrawCircle(static_cast<int>(r.x + 14), static_cast<int>(r.y + 15), 3.8f, Color{71, 85, 105, 255});
    DrawCircle(static_cast<int>(r.x + 26), static_cast<int>(r.y + 15), 3.8f, Color{71, 85, 105, 255});
    DrawCircle(static_cast<int>(r.x + 38), static_cast<int>(r.y + 15), 3.8f, Color{59, 130, 246, 255});
    fonts.text(title, r.x + 54.0f, r.y + 7.0f, 15.0f, Color{148, 163, 184, 255}, FontRole::Bebas);
}

bool ui_btn(const UiFonts& fonts, Rectangle r, const char* label, Color bg, Color hov_bg, Color border, Color fg, float fsz = 15.0f) {
    const Vector2 mp = GetMousePosition();
    const bool hov = CheckCollisionPointRec(mp, r);
    DrawRectangleRounded(r, 0.18f, 6, hov ? hov_bg : bg);
    DrawRectangleRoundedLinesEx(r, 0.18f, 6, 1.0f, hov ? Color{96, 165, 250, 220} : border);
    const float tw = fonts.width(label, fsz, FontRole::Bebas);
    fonts.text(label, r.x + (r.width - tw) * 0.5f, r.y + (r.height - fsz) * 0.5f + 1.0f, fsz, fg, FontRole::Bebas);
    return hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

void draw_engine_cutaway(Rectangle vp, const vaile::SimSnapshot& snap) {
    const bool is_single = (snap.cadence == vaile::CrankCadence::SINGLE_CYL);
    const bool is_90 = (snap.cadence == vaile::CrankCadence::VTWIN_90);
    const float half_v_deg = is_single ? 0.0f : (is_90 ? 45.0f : 22.5f);

    const Vector2 crank_c{vp.x + vp.width * (is_single ? 0.42f : 0.50f), vp.y + vp.height * 0.72f};
    const float sc = std::min(vp.width / 380.0f, vp.height / 260.0f);
    const float crank_r = 21.0f * sc;
    const float rod_len = 74.0f * sc;

    // Derive physical crankpin angle from Front cylinder crank_deg
    const float crank_deg = snap.crank_f_deg - half_v_deg;
    const float crank_rad = crank_deg * (std::numbers::pi_v<float> / 180.0f);
    const Vector2 crank_pin{
        crank_c.x + std::sin(crank_rad) * crank_r,
        crank_c.y - std::cos(crank_rad) * crank_r
    };

    // Crankcase outer housing & counterweighted flywheel web
    DrawCircleV(crank_c, 45.0f * sc, Color{14, 18, 26, 255});
    DrawCircleLinesV(crank_c, 45.0f * sc, Color{42, 54, 74, 255});
    const float web_deg = crank_deg + 90.0f;
    DrawCircleSector(crank_c, 41.0f * sc, web_deg - 108.0f, web_deg + 108.0f, 32, Color{54, 66, 86, 255});
    DrawCircleSectorLines(crank_c, 41.0f * sc, web_deg - 108.0f, web_deg + 108.0f, 32, Color{94, 110, 136, 255});
    DrawLineEx(crank_c, crank_pin, 19.0f * sc, Color{70, 84, 108, 255});

    struct RodDraw { Vector2 pin; Color rod_c; };
    std::array<RodDraw, 2> rods{};
    std::array<Vector2, 2> exh_ports{};

    auto draw_curved_pipe = [&](Vector2 port, float dir_sign, const std::array<vaile::Cell, vaile::NUM_CELLS>& cells) {
        // Cubic Bezier exhaust header sweeping out of exhaust port and down/back across viewport
        const Vector2 p0 = port;
        const Vector2 p1{port.x + dir_sign * 42.0f * sc, port.y - 10.0f * sc};
        const Vector2 p2{port.x + dir_sign * 78.0f * sc, crank_c.y + 18.0f * sc};
        const Vector2 p3{std::clamp(port.x + dir_sign * 138.0f * sc, vp.x + 8.0f, vp.x + vp.width - 8.0f), crank_c.y + 34.0f * sc};
        auto bez = [&](float t) -> Vector2 {
            const float u = 1.0f - t;
            return Vector2{
                u*u*u*p0.x + 3.0f*u*u*t*p1.x + 3.0f*u*t*t*p2.x + t*t*t*p3.x,
                u*u*u*p0.y + 3.0f*u*u*t*p1.y + 3.0f*u*t*t*p2.y + t*t*t*p3.y
            };
        };
        // Outer metallic pipe casing
        Vector2 prev_o = bez(0.0f);
        for (std::size_t i = 1; i <= vaile::NUM_CELLS; ++i) {
            const Vector2 cur = bez(static_cast<float>(i) / static_cast<float>(vaile::NUM_CELLS));
            DrawLineEx(prev_o, cur, 12.0f * sc, Color{48, 58, 76, 255});
            prev_o = cur;
        }
        // Live 64-cell CFD pressure wave inside the pipe
        Vector2 prev_c = bez(0.0f);
        for (std::size_t i = 0; i < vaile::NUM_CELLS; ++i) {
            const Vector2 cur = bez(static_cast<float>(i + 1) / static_cast<float>(vaile::NUM_CELLS));
            DrawLineEx(prev_c, cur, 7.6f * sc, pressure_to_color(cells[i].p));
            prev_c = cur;
        }
    };

    auto draw_cyl = [&](int idx, float angle_deg, float cyc_deg, float p_cyl_pa, Color accent) {
        const float angle_rad = angle_deg * (std::numbers::pi_v<float> / 180.0f);
        const float dx = std::sin(angle_rad);
        const float dy = -std::cos(angle_rad);
        const float px = dy;
        const float py = -dx;

        // Exact slider-crank wrist-pin position from shared crank_pin
        const float rx = crank_pin.x - crank_c.x;
        const float ry = crank_pin.y - crank_c.y;
        const float s_along = rx * dx + ry * dy;
        const float s_perp = rx * px + ry * py;
        const float pist_d = s_along + std::sqrt(std::max(1.0f, rod_len * rod_len - s_perp * s_perp));
        const Vector2 wrist{crank_c.x + dx * pist_d, crank_c.y + dy * pist_d};
        rods[idx] = RodDraw{wrist, accent};

        const float bore_r = 25.0f * sc;
        const float cyl_bot = 52.0f * sc;
        const float cyl_top = 124.0f * sc;
        exh_ports[idx] = Vector2{crank_c.x + dx * (cyl_top + 10.0f * sc) + px * (bore_r + 7.0f * sc),
                                 crank_c.y + dy * (cyl_top + 10.0f * sc) + py * (bore_r + 7.0f * sc)};

        // Machined cooling fins on outer cylinder barrel
        for (int f = 0; f < 6; ++f) {
            const float fd = cyl_bot + (cyl_top - cyl_bot) * (0.14f + 0.14f * static_cast<float>(f));
            const Vector2 fl0{crank_c.x + dx * fd - px * (bore_r + 8.0f * sc), crank_c.y + dy * fd - py * (bore_r + 8.0f * sc)};
            const Vector2 fl1{crank_c.x + dx * fd - px * (bore_r + 1.5f * sc), crank_c.y + dy * fd - py * (bore_r + 1.5f * sc)};
            const Vector2 fr0{crank_c.x + dx * fd + px * (bore_r + 1.5f * sc), crank_c.y + dy * fd + py * (bore_r + 1.5f * sc)};
            const Vector2 fr1{crank_c.x + dx * fd + px * (bore_r + 8.0f * sc), crank_c.y + dy * fd + py * (bore_r + 8.0f * sc)};
            DrawLineEx(fl0, fl1, 2.2f * sc, Color{58, 72, 94, 255});
            DrawLineEx(fr0, fr1, 2.2f * sc, Color{58, 72, 94, 255});
        }

        // Cylinder bore interior & combustion pressure glow
        const Vector2 b_l{crank_c.x + dx * cyl_bot - px * bore_r, crank_c.y + dy * cyl_bot - py * bore_r};
        const Vector2 b_r{crank_c.x + dx * cyl_bot + px * bore_r, crank_c.y + dy * cyl_bot + py * bore_r};
        const Vector2 t_l{crank_c.x + dx * cyl_top - px * bore_r, crank_c.y + dy * cyl_top - py * bore_r};
        const Vector2 t_r{crank_c.x + dx * cyl_top + px * bore_r, crank_c.y + dy * cyl_top + py * bore_r};
        DrawTriangle(t_l, b_l, b_r, Color{11, 14, 20, 255});
        DrawTriangle(t_l, b_r, t_r, Color{11, 14, 20, 255});

        const float p_norm = std::clamp((p_cyl_pa - vaile::P_AMB) / 3800000.0f, 0.0f, 1.0f);
        if (p_norm > 0.02f) {
            const Vector2 cr_l{wrist.x + dx * 10.0f * sc - px * (bore_r - 1.5f * sc), wrist.y + dy * 10.0f * sc - py * (bore_r - 1.5f * sc)};
            const Vector2 cr_r{wrist.x + dx * 10.0f * sc + px * (bore_r - 1.5f * sc), wrist.y + dy * 10.0f * sc + py * (bore_r - 1.5f * sc)};
            const unsigned char ga = static_cast<unsigned char>(std::clamp(p_norm * 220.0f, 0.0f, 220.0f));
            const Color gc = (cyc_deg < 118.0f) ? Color{255, 140, 60, ga} : Color{accent.r, accent.g, accent.b, ga};
            DrawTriangle(t_l, cr_l, cr_r, gc);
            DrawTriangle(t_l, cr_r, t_r, gc);
        }

        // Cylinder sleeve walls & head casting (rose/violet industrial head accent)
        DrawLineEx(b_l, t_l, 3.0f * sc, Color{100, 116, 139, 255});
        DrawLineEx(b_r, t_r, 3.0f * sc, Color{100, 116, 139, 255});
        const Vector2 h_bl{crank_c.x + dx * cyl_top - px * (bore_r + 9.0f * sc), crank_c.y + dy * cyl_top - py * (bore_r + 9.0f * sc)};
        const Vector2 h_br{crank_c.x + dx * cyl_top + px * (bore_r + 9.0f * sc), crank_c.y + dy * cyl_top + py * (bore_r + 9.0f * sc)};
        const Vector2 h_tl{crank_c.x + dx * (cyl_top + 22.0f * sc) - px * (bore_r + 9.0f * sc), crank_c.y + dy * (cyl_top + 22.0f * sc) - py * (bore_r + 9.0f * sc)};
        const Vector2 h_tr{crank_c.x + dx * (cyl_top + 22.0f * sc) + px * (bore_r + 9.0f * sc), crank_c.y + dy * (cyl_top + 22.0f * sc) + py * (bore_r + 9.0f * sc)};
        DrawTriangle(h_tl, h_bl, h_br, Color{139, 92, 246, 55});
        DrawTriangle(h_tl, h_br, h_tr, Color{139, 92, 246, 55});
        DrawLineEx(h_bl, h_br, 2.5f * sc, Color{148, 163, 184, 255});
        DrawLineEx(h_tl, h_tr, 1.8f * sc, Color{71, 85, 105, 255});

        // Intake (left) & Exhaust (right) valves + springs + rotating overhead cam lobes
        const float exh_n = vaile::CylinderUnit::exhaust_lift_m(cyc_deg, vaile::HARLEY_SPEC) / vaile::HARLEY_SPEC.max_lift_m;
        const float int_n = (cyc_deg > vaile::HARLEY_SPEC.ivo_deg && cyc_deg < vaile::HARLEY_SPEC.ivc_deg)
            ? std::sin((cyc_deg - vaile::HARLEY_SPEC.ivo_deg) / (vaile::HARLEY_SPEC.ivc_deg - vaile::HARLEY_SPEC.ivo_deg) * std::numbers::pi_v<float>)
            : 0.0f;

        auto draw_valvetrain = [&](float side_s, float lift_n, float peak_deg, Color vc) {
            const float lift_px = lift_n * 8.5f * sc;
            const Vector2 v_seat{crank_c.x + dx * (cyl_top - 1.5f * sc - lift_px) + px * side_s, crank_c.y + dy * (cyl_top - 1.5f * sc - lift_px) + py * side_s};
            const Vector2 v_tip{crank_c.x + dx * (cyl_top + 26.0f * sc - lift_px) + px * side_s, crank_c.y + dy * (cyl_top + 26.0f * sc - lift_px) + py * side_s};
            // Valve spring coils
            const Vector2 sp_b{crank_c.x + dx * (cyl_top + 8.0f * sc) + px * side_s, crank_c.y + dy * (cyl_top + 8.0f * sc) + py * side_s};
            for (int c = 0; c < 4; ++c) {
                const float f = static_cast<float>(c) / 3.0f;
                const Vector2 sc_c{sp_b.x + (v_tip.x - sp_b.x) * f * 0.72f, sp_b.y + (v_tip.y - sp_b.y) * f * 0.72f};
                DrawLineEx(Vector2{sc_c.x - px * 3.8f * sc, sc_c.y - py * 3.8f * sc}, Vector2{sc_c.x + px * 3.8f * sc, sc_c.y + py * 3.8f * sc}, 1.4f * sc, Color{148, 163, 184, 200});
            }
            DrawLineEx(v_tip, v_seat, 2.4f * sc, vc);
            DrawLineEx(Vector2{v_seat.x - px * 6.5f * sc, v_seat.y - py * 6.5f * sc}, Vector2{v_seat.x + px * 6.5f * sc, v_seat.y + py * 6.5f * sc}, 3.0f * sc, vc);
            DrawCircleV(v_tip, 2.8f * sc, Color{203, 213, 225, 255});

            // Rotating cam lobe (0.5x crank speed, nose points toward valve at peak_deg)
            const Vector2 cam_c{crank_c.x + dx * (cyl_top + 37.5f * sc) + px * side_s, crank_c.y + dy * (cyl_top + 37.5f * sc) + py * side_s};
            const float cam_ang = angle_rad + ((cyc_deg - peak_deg) * 0.5f) * (std::numbers::pi_v<float> / 180.0f) + std::numbers::pi_v<float>;
            const Vector2 lobe_tip{cam_c.x + std::sin(cam_ang) * 7.5f * sc, cam_c.y - std::cos(cam_ang) * 7.5f * sc};
            DrawCircleV(cam_c, 7.2f * sc, vc);
            DrawCircleV(lobe_tip, 5.2f * sc, vc);
            DrawLineEx(cam_c, lobe_tip, 10.4f * sc, vc);
            DrawCircleV(cam_c, 2.0f * sc, Color{15, 23, 42, 255});
        };

        draw_valvetrain(-10.5f * sc, int_n, 467.0f, Color{59, 130, 246, 255});
        draw_valvetrain(+10.5f * sc, exh_n, 247.0f, Color{236, 72, 153, 255});

        // Machined piston + compression rings + wrist pin
        const Vector2 cr_l{wrist.x + dx * 10.0f * sc - px * (bore_r - 2.0f * sc), wrist.y + dy * 10.0f * sc - py * (bore_r - 2.0f * sc)};
        const Vector2 cr_r{wrist.x + dx * 10.0f * sc + px * (bore_r - 2.0f * sc), wrist.y + dy * 10.0f * sc + py * (bore_r - 2.0f * sc)};
        const Vector2 sk_l{wrist.x - dx * 9.0f * sc - px * (bore_r - 2.0f * sc), wrist.y - dy * 9.0f * sc - py * (bore_r - 2.0f * sc)};
        const Vector2 sk_r{wrist.x - dx * 9.0f * sc + px * (bore_r - 2.0f * sc), wrist.y - dy * 9.0f * sc + py * (bore_r - 2.0f * sc)};
        DrawTriangle(cr_l, sk_l, sk_r, Color{226, 232, 240, 255});
        DrawTriangle(cr_l, sk_r, cr_r, Color{226, 232, 240, 255});
        for (int r = 1; r <= 2; ++r) {
            const float rd = (10.0f - 3.2f * static_cast<float>(r)) * sc;
            DrawLineEx(
                Vector2{wrist.x + dx * rd - px * (bore_r - 2.0f * sc), wrist.y + dy * rd - py * (bore_r - 2.0f * sc)},
                Vector2{wrist.x + dx * rd + px * (bore_r - 2.0f * sc), wrist.y + dy * rd + py * (bore_r - 2.0f * sc)},
                1.2f * sc, Color{71, 85, 105, 255}
            );
        }
        DrawLineEx(cr_l, cr_r, 2.8f * sc, accent);
        DrawCircleV(wrist, 3.2f * sc, Color{15, 23, 42, 255});
    };

    if (is_single) {
        draw_cyl(0, 0.0f, snap.crank_f_deg, snap.p_cyl_f_pa, Color{59, 130, 246, 255});
        draw_curved_pipe(exh_ports[0], +1.0f, snap.cells);
    } else {
        draw_cyl(0, -half_v_deg, snap.crank_f_deg, snap.p_cyl_f_pa, Color{59, 130, 246, 255});
        draw_cyl(1, +half_v_deg, snap.crank_r_deg, snap.p_cyl_r_pa, Color{236, 72, 153, 255});
        draw_curved_pipe(exh_ports[0], -1.0f, snap.cells);
        draw_curved_pipe(exh_ports[1], +1.0f, snap.cells_r);
    }

    // Draw I-beam connecting rod(s) meeting at shared crankpin
    const int rod_count = is_single ? 1 : 2;
    for (int i = 0; i < rod_count; ++i) {
        DrawLineEx(crank_pin, rods[i].pin, 6.2f * sc, Color{186, 198, 216, 245});
        DrawLineEx(crank_pin, rods[i].pin, 2.2f * sc, Color{100, 116, 139, 180});
    }
    // Big-end journal, shared crankpin & main bearing
    DrawCircleV(crank_pin, 9.0f * sc, Color{203, 213, 225, 255});
    DrawCircleV(crank_pin, 4.0f * sc, Color{30, 41, 59, 255});
    DrawCircleV(crank_c, 9.5f * sc, Color{148, 163, 184, 255});
    DrawCircleV(crank_c, 4.0f * sc, Color{15, 23, 42, 255});
}

int run_shock_tube_verification() {
    vaile::GasPipe<vaile::NUM_CELLS> pipe;
    for (std::size_t i = 0; i < vaile::NUM_CELLS; ++i) {
        if (i < vaile::NUM_CELLS / 2) {
            pipe.cells[i] = vaile::Cell::from_pt(200000.0f, vaile::T_AMB, 0.0f);
        } else {
            pipe.cells[i] = vaile::Cell::from_pt(vaile::P_AMB, vaile::T_AMB, 0.0f);
        }
    }

    double initial_mass = 0.0;
    for (const auto& c : pipe.cells) {
        initial_mass += static_cast<double>(c.rho) * static_cast<double>(vaile::DX);
    }
    double net_outflow_mass = 0.0;

    for (int step_idx = 0; step_idx < 200; ++step_idx) {
        const auto [radiation, out_mass_flux] =
            pipe.step_with_outflow_flux(vaile::DT_PHYSICS, 0.0f, vaile::P_AMB, vaile::T_AMB);
        net_outflow_mass += static_cast<double>(out_mass_flux) * static_cast<double>(vaile::DT_PHYSICS);

        if (!std::isfinite(radiation)) {
            std::fprintf(stderr, "FAIL: non-finite acoustic radiation at step %d\n", step_idx);
            return 1;
        }
    }

    double final_mass = 0.0;
    for (const auto& c : pipe.cells) {
        final_mass += static_cast<double>(c.rho) * static_cast<double>(vaile::DX);
    }
    const double conservation_error = std::abs((final_mass - initial_mass) + net_outflow_mass);

    std::printf("Shock tube 200-step check: conservation_error=%.3e\n", conservation_error);
    if (conservation_error >= 1e-6) {
        std::fprintf(stderr, "FAIL: conservation_error %.3e >= 1e-6\n", conservation_error);
        return 1;
    }

    std::printf("PASS: mass conservation error < 1e-6\n");
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1) {
        vaile::res::attach_parent_console();
    }
    if (argc > 1 && std::string_view(argv[1]) == "--verify") {
        return run_shock_tube_verification();
    }
    if (argc >= 4 && std::string_view(argv[1]) == "--wav") {
        const char* wav_path = argv[2];
        const float seconds = std::clamp(std::strtof(argv[3], nullptr), 0.1f, 30.0f);
        const std::uint32_t sample_rate = 48000u;
        const std::uint32_t num_samples = static_cast<std::uint32_t>(seconds * static_cast<float>(sample_rate));

        vaile::AudioEngine wav_engine;
        wav_engine.run_headless_diag(true, 96000, 0.0f);

        std::vector<std::int16_t> pcm(num_samples);
        for (std::uint32_t i = 0; i < num_samples; ++i) {
            const float s = wav_engine.step_diag_signed(true, 0.0f);
            const int q = static_cast<int>(std::lround(std::clamp(s, -1.0f, 1.0f) * 32767.0f));
            pcm[i] = static_cast<std::int16_t>(std::clamp(q, -32768, 32767));
        }

        std::ofstream out(wav_path, std::ios::binary);
        if (!out) {
            std::fprintf(stderr, "Failed to open %s for writing\n", wav_path);
            return 1;
        }
        const std::uint32_t data_bytes = num_samples * sizeof(std::int16_t);
        const std::uint32_t riff_size = 36u + data_bytes;
        const std::uint32_t fmt_size = 16u;
        const std::uint16_t audio_fmt = 1u;
        const std::uint16_t channels = 1u;
        const std::uint32_t byte_rate = sample_rate * channels * sizeof(std::int16_t);
        const std::uint16_t block_align = channels * sizeof(std::int16_t);
        const std::uint16_t bits_per_sample = 16u;

        out.write("RIFF", 4);
        out.write(reinterpret_cast<const char*>(&riff_size), 4);
        out.write("WAVE", 4);
        out.write("fmt ", 4);
        out.write(reinterpret_cast<const char*>(&fmt_size), 4);
        out.write(reinterpret_cast<const char*>(&audio_fmt), 2);
        out.write(reinterpret_cast<const char*>(&channels), 2);
        out.write(reinterpret_cast<const char*>(&sample_rate), 4);
        out.write(reinterpret_cast<const char*>(&byte_rate), 4);
        out.write(reinterpret_cast<const char*>(&block_align), 2);
        out.write(reinterpret_cast<const char*>(&bits_per_sample), 2);
        out.write("data", 4);
        out.write(reinterpret_cast<const char*>(&data_bytes), 4);
        out.write(reinterpret_cast<const char*>(pcm.data()), data_bytes);
        out.close();

        std::printf("Wrote %s (%u samples, %u Hz, 16-bit mono)\n", wav_path, num_samples, sample_rate);
        return 0;
    }
    if (argc > 1 && std::string_view(argv[1]) == "--diag") {
        {
            vaile::AudioEngine puff_eng;
            const float pk0 = puff_eng.run_headless_diag(false, 1440, 0.0f); // 0..30 ms
            auto meas = [&](int n, int* zc_out = nullptr) {
                float p = 0.0f, prev = 0.0f;
                int zc = 0;
                for (int i = 0; i < n; ++i) {
                    const float s = puff_eng.step_diag_signed(false, 0.0f);
                    p = std::max(p, std::abs(s));
                    if ((prev <= 0.0f && s > 0.0f) || (prev >= 0.0f && s < 0.0f)) ++zc;
                    prev = s;
                }
                if (zc_out) *zc_out = zc;
                return p;
            };
            const float pk1 = meas(4320); // 30..120 ms
            int zc2 = 0;
            const float pk2 = meas(4800, &zc2); // 120..220 ms
            const float db2 = 20.0f * std::log10(std::max(pk2 / std::max(pk0, 1e-6f), 1e-6f));
            std::printf("SINGLE-PUFF RING-DOWN: 0-30ms=%.4f | 30-120ms=%.5f | 120-220ms=%.6f (%.1f dB, ZC=%d Hz) [dp=%.1f u=%.2f T=%.1f]\n", pk0, pk1, pk2, db2, zc2 * 5, puff_eng.t_dp(), puff_eng.t_u(), puff_eng.t_t());
        }
        vaile::AudioEngine diag_engine;
        vaile::MelodicSpectrogram diag_spec_evo;
        diag_engine.run_headless_diag(true, 96000, 0.0f);
        std::printf("=== HARLEY 2-CYLINDER FLUID BENCH (15-Line Telemetry: Idle -> WOT -> Decel) ===\n");
        for (int line = 0; line < 7; ++line) {
            int zc = 0;
            float prev_s = 0.0f;
            float pk = 0.0f;
            float max_d = 0.0f;
            const auto t0 = std::chrono::steady_clock::now();
            for (int i = 0; i < 6400; ++i) {
                const float s = diag_engine.step_diag_signed(true, 0.0f);
                diag_spec_evo.feed_sample(s);
                pk = std::max(pk, std::abs(s));
                max_d = std::max(max_d, std::abs(s - prev_s));
                if ((s >= 0.0f && prev_s < 0.0f) || (s < 0.0f && prev_s >= 0.0f)) {
                    ++zc;
                }
                prev_s = s;
            }
            const auto t1 = std::chrono::steady_clock::now();
            const float cb_us_512 = static_cast<float>(std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count()) * (512.0f / 6400.0f);
            std::printf(
                "EVO IDLE #%d: RPM=%4.0f | PeakF=%4.1f PeakR=%4.1f | EVO_F=%4.2f EVO_R=%4.2f | Audio=%5.3f | ZC=%4.0f Hz | dS=%.3f cb=%.0fus\n",
                line + 1,
                diag_engine.current_rpm(),
                diag_engine.last_peak_f_bar(),
                diag_engine.last_peak_r_bar(),
                diag_engine.last_evo_f_bar(),
                diag_engine.last_evo_r_bar(),
                pk,
                static_cast<float>(zc) * 0.5f / (6400.0f / 48000.0f),
                max_d,
                cb_us_512
            );
        }
        for (int line = 0; line < 5; ++line) {
            int zc = 0;
            float prev_s = 0.0f;
            float pk = 0.0f;
            for (int i = 0; i < 9600; ++i) {
                const float s = diag_engine.step_diag_signed(true, 1.0f);
                diag_spec_evo.feed_sample(s);
                pk = std::max(pk, std::abs(s));
                if ((s >= 0.0f && prev_s < 0.0f) || (s < 0.0f && prev_s >= 0.0f)) {
                    ++zc;
                }
                prev_s = s;
            }
            std::printf(
                "EVO WOT  #%d: RPM=%4.0f | PeakF=%4.1f PeakR=%4.1f | EVO_F=%4.2f EVO_R=%4.2f | Audio=%5.3f | ZC=%4.0f Hz\n",
                line + 1,
                diag_engine.current_rpm(),
                diag_engine.last_peak_f_bar(),
                diag_engine.last_peak_r_bar(),
                diag_engine.last_evo_f_bar(),
                diag_engine.last_evo_r_bar(),
                pk,
                static_cast<float>(zc) * 0.5f / 0.20f
            );
        }
        for (int line = 0; line < 3; ++line) {
            int zc = 0;
            float prev_s = 0.0f;
            float pk = 0.0f;
            for (int i = 0; i < 9600; ++i) {
                const float s = diag_engine.step_diag_signed(true, 0.0f);
                pk = std::max(pk, std::abs(s));
                if ((s >= 0.0f && prev_s < 0.0f) || (s < 0.0f && prev_s >= 0.0f)) {
                    ++zc;
                }
                prev_s = s;
            }
            std::printf(
                "EVO DECEL#%2d: RPM=%4.0f | EVO_F=%4.2f bar | EVO_R=%4.2f bar | Peak=%5.3f | ZC=%4.0f Hz\n",
                line + 1,
                diag_engine.current_rpm(),
                diag_engine.last_evo_f_bar(),
                diag_engine.last_evo_r_bar(),
                pk,
                static_cast<float>(zc) * 0.5f / 0.20f
            );
        }

        struct Win { float pk{0}; float max_d{0}; int clips{0}; float cb_us{0}; };
        auto run_win = [](vaile::AudioEngine& e, int n, float thr) {
            Win w;
            float prev = 0.0f;
            const auto t0 = std::chrono::steady_clock::now();
            for (int i = 0; i < n; ++i) {
                const float sm = e.step_diag_signed(true, thr);
                w.pk = std::max(w.pk, std::abs(sm));
                w.max_d = std::max(w.max_d, std::abs(sm - prev));
                if (std::abs(sm) >= 0.959f) ++w.clips;
                prev = sm;
            }
            const auto t1 = std::chrono::steady_clock::now();
            w.cb_us = static_cast<float>(std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count()) * (512.0f / static_cast<float>(n));
            return w;
        };
        auto accum = [](Win& tot, const Win& w) {
            tot.pk = std::max(tot.pk, w.pk);
            tot.max_d = std::max(tot.max_d, w.max_d);
            tot.clips += w.clips;
            tot.cb_us = std::max(tot.cb_us, w.cb_us);
        };
        auto decel_recovery = [&](vaile::AudioEngine& e, const char* tag) {
            Win tot;
            std::printf("--- %s FREE-REV DECEL RECOVERY (throttle 0 until idle) ---\n", tag);
            for (int k = 0; k < 40 && e.current_rpm() > 1150.0f; ++k) {
                const Win w = run_win(e, 12000, 0.0f);
                accum(tot, w);
                if (k % 2 == 0) {
                    std::printf("%s DECEL-REC t=%4.2fs: RPM=%4.0f | Peak=%5.3f | dS=%.3f | clips=%d | cb=%.0fus\n", tag, 0.25f * static_cast<float>(k + 1), e.current_rpm(), w.pk, w.max_d, w.clips, w.cb_us);
                }
            }
            for (int k = 0; k < 4; ++k) {
                const Win w = run_win(e, 12000, 0.0f);
                accum(tot, w);
                std::printf("%s IDLE-LAND #%d: RPM=%4.0f | Peak=%5.3f | dS=%.3f | clips=%d\n", tag, k + 1, e.current_rpm(), w.pk, w.max_d, w.clips);
            }
            std::printf("%s DECEL SUMMARY: peak=%.3f clips=%d max_cb=%.0fus\n", tag, tot.pk, tot.clips, tot.cb_us);
        };
        auto in_gear_shift = [&](vaile::AudioEngine& e, const char* tag, float shift_rpm, float launch_clutch) {
            Win tot;
            std::printf("--- %s IN-GEAR PULL + UPSHIFT 2nd -> 3rd ---\n", tag);
            e.run_headless_diag(true, 48000, 0.0f);
            e.set_clutch(launch_clutch);
            e.set_gear(2);
            for (int k = 0; k < 40 && e.current_rpm() < shift_rpm; ++k) {
                if (k == 4) { e.set_clutch(1.0f); }
                const Win w = run_win(e, 12000, 1.0f);
                accum(tot, w);
                if (k % 4 == 0) {
                    std::printf("%s PULL  gear=%d RPM=%4.0f MPH=%5.1f | Peak=%5.3f | dS=%.3f | clips=%d\n", tag, e.current_gear(), e.current_rpm(), e.vehicle_mph(), w.pk, w.max_d, w.clips);
                }
            }
            e.set_clutch(0.0f);
            Win w = run_win(e, 6000, 0.0f); accum(tot, w);
            std::printf("%s CLUTCH-IN gear=%d RPM=%4.0f MPH=%5.1f | Peak=%5.3f | dS=%.3f\n", tag, e.current_gear(), e.current_rpm(), e.vehicle_mph(), w.pk, w.max_d);
            e.set_gear(3);
            w = run_win(e, 6000, 0.0f); accum(tot, w);
            std::printf("%s SHIFT->3 gear=%d RPM=%4.0f MPH=%5.1f | Peak=%5.3f | dS=%.3f\n", tag, e.current_gear(), e.current_rpm(), e.vehicle_mph(), w.pk, w.max_d);
            e.set_clutch(1.0f);
            for (int k = 0; k < 6; ++k) {
                w = run_win(e, 12000, 1.0f); accum(tot, w);
                std::printf("%s 3rd-PULL #%d gear=%d RPM=%4.0f MPH=%5.1f | Peak=%5.3f | dS=%.3f | clips=%d\n", tag, k + 1, e.current_gear(), e.current_rpm(), e.vehicle_mph(), w.pk, w.max_d, w.clips);
            }
            std::printf("%s SHIFT SUMMARY: peak=%.3f clips=%d max_cb=%.0fus\n", tag, tot.pk, tot.clips, tot.cb_us);
        };
        decel_recovery(diag_engine, "EVO");
        {
            std::string p;
            if (diag_spec_evo.export_png("harley_diag", diag_engine.current_rpm(), &p)) {
                std::printf("Saved %s\n", p.c_str());
            }
        }
        {
            vaile::AudioEngine gear_evo;
            in_gear_shift(gear_evo, "EVO", 4800.0f, 0.35f);
        }
        return 0;
    }

    vaile::AudioEngine audio;
    audio.set_cold_start();
    if (!audio.start()) {
        std::fprintf(stderr, "Warning: could not initialize miniaudio playback device\n");
    }

    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(1280, 860, "Vaile-Sim — 45-Deg Harley 1D Exhaust CFD");
    SetWindowMinSize(1020, 720);
    SetTargetFPS(60);

    UiFonts fonts;
    fonts.load();

    float log_timer_s = 0.0f;
    vaile::MelodicSpectrogram spectrogram;
    std::string last_png_msg;
    bool mouse_crank_armed = false;

    while (!WindowShouldClose()) {
        const float dt_ui = std::min(GetFrameTime(), 0.02f);
        log_timer_s += dt_ui;

        if (IsKeyPressed(KEY_F11) || ((IsKeyDown(KEY_LEFT_ALT) || IsKeyDown(KEY_RIGHT_ALT)) && IsKeyPressed(KEY_ENTER))) {
            ToggleBorderlessWindowed();
        }
        if (IsKeyPressed(KEY_SPACE)) {
            audio.trigger_puff_or_blip();
        }
        audio.set_space_held(IsKeyDown(KEY_R) || IsKeyDown(KEY_SPACE) || IsKeyDown(KEY_W));
        if (IsKeyPressed(KEY_ONE)) {
            audio.set_cadence(vaile::CrankCadence::HARLEY_45);
        }
        if (IsKeyPressed(KEY_TWO)) {
            audio.set_cadence(vaile::CrankCadence::VTWIN_90);
        }
        if (IsKeyPressed(KEY_THREE)) {
            audio.set_cadence(vaile::CrankCadence::SINGLE_CYL);
        }
        if (IsKeyPressed(KEY_M)) {
            audio.toggle_engine_mode();
        }
        if (IsKeyPressed(KEY_P)) {
            audio.toggle_exhaust_mode();
        }
        if (IsKeyPressed(KEY_V)) {
            audio.cycle_env();
        }
        if (IsKeyPressed(KEY_LEFT_BRACKET) || IsKeyPressed(KEY_MINUS)) {
            const float next_cr = std::clamp(audio.compression_ratio.load(std::memory_order_relaxed) - 0.1f, 8.0f, 13.5f);
            audio.compression_ratio.store(next_cr, std::memory_order_relaxed);
        }
        if (IsKeyPressed(KEY_RIGHT_BRACKET) || IsKeyPressed(KEY_EQUAL)) {
            const float next_cr = std::clamp(audio.compression_ratio.load(std::memory_order_relaxed) + 0.1f, 8.0f, 13.5f);
            audio.compression_ratio.store(next_cr, std::memory_order_relaxed);
        }
        if (IsKeyPressed(KEY_UP) || IsKeyPressed(KEY_X)) { audio.shift_gear(+1); }
        if (IsKeyPressed(KEY_DOWN) || IsKeyPressed(KEY_Z)) { audio.shift_gear(-1); }
        if (IsKeyPressed(KEY_N)) { audio.set_gear(0); }
        {
            const float h_ui = static_cast<float>(GetScreenHeight());
            const float by = h_ui - 160.0f;
            const Rectangle b_dn{48.0f, by, 90.0f, 26.0f}, b_up{146.0f, by, 90.0f, 26.0f}, b_n{244.0f, by, 90.0f, 26.0f}, b_cl{342.0f, by, 110.0f, 26.0f};
            const Vector2 mp = GetMousePosition();
            const bool lmb_p = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
            if (lmb_p && CheckCollisionPointRec(mp, b_dn)) { audio.shift_gear(-1); }
            if (lmb_p && CheckCollisionPointRec(mp, b_up)) { audio.shift_gear(+1); }
            if (lmb_p && CheckCollisionPointRec(mp, b_n)) { audio.set_gear(0); }
            const bool clutch_in = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT) || IsKeyDown(KEY_C) || (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mp, b_cl));
            audio.set_clutch(clutch_in ? 0.0f : 1.0f);
        }
        if (IsKeyDown(KEY_RIGHT)) {
            const float next = std::clamp(audio.throttle.load(std::memory_order_relaxed) + 0.65f * dt_ui, 0.0f, 1.0f);
            audio.throttle.store(next, std::memory_order_relaxed);
        }
        if (IsKeyDown(KEY_LEFT)) {
            const float next = std::clamp(audio.throttle.load(std::memory_order_relaxed) - 0.65f * dt_ui, 0.0f, 1.0f);
            audio.throttle.store(next, std::memory_order_relaxed);
        }

        audio.drain_audio_tap([&](float s) { spectrogram.feed_sample(s); });
        const vaile::SimSnapshot snapshot = audio.read_snapshot();

        if (log_timer_s >= 0.20f) {
            log_timer_s = 0.0f;
            std::printf(
                "[EVO] RPM=%4.0f Thr=%3.0f%% P_cyl_F=%5.2fbar P_cyl_R=%5.2fbar | Peak=%.3f ZC=%4.0fHz dS=%.3f cb=%.0fus\n",
                snapshot.rpm,
                snapshot.throttle * 100.0f,
                snapshot.p_cyl_f_pa / 100000.0f,
                snapshot.p_cyl_r_pa / 100000.0f,
                snapshot.peak_audio,
                snapshot.zc_freq_hz,
                snapshot.max_delta,
                snapshot.cb_us
            );
            std::fflush(stdout);
        }

        BeginDrawing();
        ClearBackground(Color{13, 16, 23, 255});

        const float w = static_cast<float>(GetScreenWidth());
        const float h = static_cast<float>(GetScreenHeight());

        // Subtle CAD blueprint grid
        for (int gx = 0; gx < static_cast<int>(w); gx += 28) {
            DrawLine(gx, 56, gx, static_cast<int>(h), Color{20, 25, 35, 255});
        }
        for (int gy = 56; gy < static_cast<int>(h); gy += 28) {
            DrawLine(0, gy, static_cast<int>(w), gy, Color{20, 25, 35, 255});
        }

        // Top industrial navigation bar (matching installer.exe)
        DrawRectangle(0, 0, static_cast<int>(w), 56, Color{16, 20, 29, 255});
        DrawLine(0, 56, static_cast<int>(w), 56, Color{34, 41, 56, 255});
        draw_solidcraft_logo(24.0f, 14.0f);
        fonts.text("VAILE-SIM", 62.0f, 15.0f, 25.0f, Color{243, 245, 249, 255}, FontRole::Gagalin);
        fonts.text("S: Crank   K: Kill   R/SPACE: WOT   UP/DN: Gear   SHIFT: Clutch   1/2/3: Engine   F11: Full",
            195.0f, 20.0f, 13.5f, Color{148, 163, 184, 255}, FontRole::Body);

        auto draw_pill = [&](float rx, float rw, const char* txt, Color bg, Color border, Color fg) {
            const Rectangle pr{rx, 15.0f, rw, 26.0f};
            DrawRectangleRounded(pr, 0.18f, 6, bg);
            DrawRectangleRoundedLinesEx(pr, 0.18f, 6, 1.0f, border);
            const float tw = fonts.width(txt, 15.0f, FontRole::Bebas);
            fonts.text(txt, pr.x + (pr.width - tw) * 0.5f, pr.y + 5.0f, 15.0f, fg, FontRole::Bebas);
            return CheckCollisionPointRec(GetMousePosition(), pr) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        };
        const bool is_single_ui = (snapshot.cadence == vaile::CrankCadence::SINGLE_CYL);
        const bool is_90_ui = (snapshot.cadence == vaile::CrankCadence::VTWIN_90);
        const bool is_45_ui = !is_single_ui && !is_90_ui;
        if (draw_pill(w - 548.0f, 96.0f, "1: 45 V-TWIN", is_45_ui ? Color{37, 99, 235, 255} : Color{22, 28, 40, 255}, Color{59, 130, 246, 180}, is_45_ui ? WHITE : Color{148, 163, 184, 255})) {
            audio.set_cadence(vaile::CrankCadence::HARLEY_45);
        }
        if (draw_pill(w - 446.0f, 96.0f, "2: 90 V-TWIN", is_90_ui ? Color{37, 99, 235, 255} : Color{22, 28, 40, 255}, Color{59, 130, 246, 180}, is_90_ui ? WHITE : Color{148, 163, 184, 255})) {
            audio.set_cadence(vaile::CrankCadence::VTWIN_90);
        }
        if (draw_pill(w - 344.0f, 96.0f, "3: SINGLE", is_single_ui ? Color{37, 99, 235, 255} : Color{22, 28, 40, 255}, Color{59, 130, 246, 180}, is_single_ui ? WHITE : Color{148, 163, 184, 255})) {
            audio.set_cadence(vaile::CrankCadence::SINGLE_CYL);
        }
        const char* gear_names[] = {"N", "1", "2", "3", "4", "5", "6"};
        const int gi = std::clamp(snapshot.gear, 0, 6);
        draw_pill(w - 240.0f, 102.0f, TextFormat("%.0f RPM", snapshot.rpm), Color{22, 28, 40, 255}, Color{59, 130, 246, 150}, Color{96, 165, 250, 255});
        draw_pill(w - 132.0f, 112.0f, TextFormat("GEAR %s | %.0f MPH", gear_names[gi], snapshot.mph), Color{244, 246, 250, 255}, Color{244, 246, 250, 255}, Color{13, 16, 23, 255});

        const float mx = 24.0f;
        const float gap = 16.0f;
        const float top_y = 72.0f;
        const float top_h = std::clamp(h * 0.36f, 250.0f, 340.0f);
        const float eng_w = 410.0f;
        const float pipe_card_w = std::max(w - 2.0f * mx - eng_w - gap, 320.0f);

        // Left Card: Live Mechanical Cutaway + Curved CFD Exhaust Header(s)
        const Rectangle eng_card{mx, top_y, eng_w, top_h};
        const char* eng_title = is_single_ui ? "601CC SINGLE // LIVE CUTAWAY & HEADER"
            : (is_90_ui ? "90-DEG V-TWIN // LIVE CUTAWAY & HEADERS" : "45-DEG HARLEY // LIVE CUTAWAY & HEADERS");
        draw_cad_card(fonts, eng_card, eng_title);
        draw_engine_cutaway(Rectangle{eng_card.x + 10.0f, eng_card.y + 34.0f, eng_card.width - 20.0f, eng_card.height - 44.0f}, snapshot);

        // Right Card: 1D Pipe Pressure P(x,t) + Valve Lift
        const Rectangle pipe_card{mx + eng_w + gap, top_y, pipe_card_w, top_h};
        draw_cad_card(fonts, pipe_card, TextFormat("1D EXHAUST CFD (%zu CELLS) & C2 VALVE LIFT", vaile::NUM_CELLS));

        const float px = pipe_card.x + 16.0f;
        const float pw = pipe_card.width - 32.0f;
        const float cell_w = pw / static_cast<float>(vaile::NUM_CELLS);
        const float trace_top = pipe_card.y + 42.0f;
        const float trace_h = (pipe_card.height - 62.0f) * 0.44f;
        const float trace_bot = trace_top + trace_h;

        DrawRectangleRec(Rectangle{px, trace_top, pw, trace_h}, Color{12, 15, 22, 255});
        DrawRectangleLinesEx(Rectangle{px, trace_top, pw, trace_h}, 1.0f, Color{32, 41, 56, 255});
        constexpr float p_min = 60000.0f;
        constexpr float p_max = 460000.0f;
        const float amb_y = trace_bot - ((vaile::P_AMB - p_min) / (p_max - p_min)) * trace_h;
        DrawLineEx(Vector2{px, amb_y}, Vector2{px + pw, amb_y}, 1.0f, Color{45, 58, 78, 180});

        for (std::size_t i = 1; i < vaile::NUM_CELLS; ++i) {
            const float x0 = px + (static_cast<float>(i) - 0.5f) * cell_w;
            const float x1 = px + (static_cast<float>(i) + 0.5f) * cell_w;
            const float n0 = std::clamp((snapshot.cells[i - 1].p - p_min) / (p_max - p_min), 0.0f, 1.0f);
            const float n1 = std::clamp((snapshot.cells[i].p - p_min) / (p_max - p_min), 0.0f, 1.0f);
            DrawLineEx(Vector2{x0, trace_bot - n0 * trace_h}, Vector2{x1, trace_bot - n1 * trace_h}, 2.2f, Color{59, 130, 246, 255});

            if (!is_single_ui) {
                const float r0 = std::clamp((snapshot.cells_r[i - 1].p - p_min) / (p_max - p_min), 0.0f, 1.0f);
                const float r1 = std::clamp((snapshot.cells_r[i].p - p_min) / (p_max - p_min), 0.0f, 1.0f);
                DrawLineEx(Vector2{x0, trace_bot - r0 * trace_h}, Vector2{x1, trace_bot - r1 * trace_h}, 2.0f, Color{236, 72, 153, 255});
            }
        }

        // Stacked 64-cell pipe bars
        const float bar1_y = trace_bot + 16.0f;
        fonts.text("FRONT PIPE [BLUE]", px, bar1_y - 14.0f, 12.5f, Color{100, 116, 139, 255}, FontRole::Bebas);
        draw_pipe_bar(snapshot.cells, px, bar1_y, pw, 16.0f, "");
        const float bar2_y = bar1_y + 34.0f;
        if (!is_single_ui) {
            fonts.text("REAR PIPE [PINK]", px, bar2_y - 14.0f, 12.5f, Color{100, 116, 139, 255}, FontRole::Bebas);
            draw_pipe_bar(snapshot.cells_r, px, bar2_y, pw, 16.0f, "");
        }

        // C2 Valve Lift Curve (0..720 deg)
        const float lift_top = is_single_ui ? (bar1_y + 32.0f) : (bar2_y + 34.0f);
        const float lift_h = std::max(pipe_card.y + pipe_card.height - 14.0f - lift_top, 36.0f);
        DrawRectangleRec(Rectangle{px, lift_top, pw, lift_h}, Color{12, 15, 22, 255});
        DrawRectangleLinesEx(Rectangle{px, lift_top, pw, lift_h}, 1.0f, Color{32, 41, 56, 255});
        fonts.text(is_single_ui
            ? TextFormat("C2 EXHAUST LIFT  //  FRONT: %.1f MM", snapshot.lift_f_m * 1000.0f)
            : TextFormat("C2 EXHAUST LIFT  //  FRONT: %.1f MM  |  REAR: %.1f MM", snapshot.lift_f_m * 1000.0f, snapshot.lift_r_m * 1000.0f),
            px, lift_top - 15.0f, 13.0f, Color{148, 163, 184, 255}, FontRole::Bebas);
        const auto& ui_spec = vaile::HARLEY_SPEC;
        for (int deg = 0; deg < 720; deg += 4) {
            const float x0 = px + (static_cast<float>(deg) / 720.0f) * pw;
            const float x1 = px + (static_cast<float>(deg + 4) / 720.0f) * pw;
            const float l0 = vaile::CylinderUnit::exhaust_lift_m(static_cast<float>(deg), ui_spec) / ui_spec.max_lift_m;
            const float l1 = vaile::CylinderUnit::exhaust_lift_m(static_cast<float>(deg + 4), ui_spec) / ui_spec.max_lift_m;
            DrawLineEx(Vector2{x0, lift_top + lift_h - l0 * (lift_h - 6.0f)}, Vector2{x1, lift_top + lift_h - l1 * (lift_h - 6.0f)}, 1.6f, Color{71, 85, 105, 255});
        }
        const float fx = px + (snapshot.crank_f_deg / 720.0f) * pw;
        const float fy = lift_top + lift_h - (snapshot.lift_f_m / ui_spec.max_lift_m) * (lift_h - 6.0f);
        DrawCircleV(Vector2{fx, fy}, 5.0f, Color{59, 130, 246, 255});
        if (!is_single_ui) {
            const float rx = px + (snapshot.crank_r_deg / 720.0f) * pw;
            const float ry = lift_top + lift_h - (snapshot.lift_r_m / ui_spec.max_lift_m) * (lift_h - 6.0f);
            DrawCircleV(Vector2{rx, ry}, 5.0f, Color{236, 72, 153, 255});
        }

        // Middle Card: Live 60s Melodic-Range Spectrogram (35 - 1,250 Hz)
        const float spec_card_y = top_y + top_h + 14.0f;
        const float bot_h = 112.0f;
        const float spec_card_h = std::max(h - bot_h - 14.0f - 14.0f - spec_card_y, 160.0f);
        const Rectangle spec_card{mx, spec_card_y, w - 2.0f * mx, spec_card_h};
        draw_cad_card(fonts, spec_card, "SM57 MELODIC SPECTROGRAM (35 - 1,250 HZ  |  60S ROLLING)");

        const Rectangle btn_freeze{spec_card.x + spec_card.width - 236.0f, spec_card.y + 4.0f, 104.0f, 21.0f};
        const Rectangle btn_save{spec_card.x + spec_card.width - 124.0f, spec_card.y + 4.0f, 112.0f, 21.0f};
        if (ui_btn(fonts, btn_freeze, spectrogram.frozen ? "RESUME" : "FREEZE", Color{28, 35, 50, 255}, Color{38, 48, 68, 255},
            spectrogram.frozen ? Color{249, 115, 22, 220} : Color{56, 70, 96, 255}, spectrogram.frozen ? ORANGE : WHITE, 13.5f)) {
            spectrogram.frozen = !spectrogram.frozen;
        }
        const char* spec_tag = is_single_ui ? "single" : (is_90_ui ? "vtwin90" : "harley45");
        if (ui_btn(fonts, btn_save, "SAVE 60S PNG", Color{28, 35, 50, 255}, Color{38, 48, 68, 255}, Color{59, 130, 246, 200}, Color{96, 165, 250, 255}, 13.5f)) {
            if (spectrogram.export_png(spec_tag, snapshot.rpm, &last_png_msg)) {
                vaile::res::open_file(last_png_msg.c_str());
            } else {
                last_png_msg = "PNG EXPORT FAILED";
            }
        }
        if (!last_png_msg.empty()) {
            fonts.text(last_png_msg.c_str(), spec_card.x + 480.0f, spec_card.y + 7.0f, 12.5f, Color{74, 222, 128, 255}, FontRole::Body);
        }
        spectrogram.draw(Rectangle{spec_card.x + 14.0f, spec_card.y + 36.0f, spec_card.width - 28.0f, spec_card.height - 48.0f}, spec_tag, snapshot.rpm);

        // Bottom Controls, Telemetry & Sliders Card
        const Rectangle bot_card{mx, h - bot_h - 14.0f, w - 2.0f * mx, bot_h};
        DrawRectangleRounded(bot_card, 0.06f, 8, Color{18, 22, 31, 248});
        DrawRectangleRoundedLinesEx(bot_card, 0.06f, 8, 1.0f, Color{40, 50, 68, 255});

        {
            const float by = bot_card.y + 12.0f;
            const float bx = bot_card.x + 16.0f;
            const bool is_running = snapshot.ignition_on && snapshot.rpm >= 300.0f && !snapshot.starter_engaged;
            const Rectangle b_start{bx, by, 108.0f, 26.0f};
            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                mouse_crank_armed = false;
            }
            if (is_running) {
                mouse_crank_armed = false;
                if (ui_btn(fonts, b_start, "KILL [K]", Color{68, 24, 32, 255}, Color{98, 32, 42, 255}, Color{239, 68, 68, 220}, Color{254, 202, 202, 255}, 14.5f)
                    || IsKeyPressed(KEY_K)) {
                    audio.set_ignition(false);
                }
            } else {
                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(GetMousePosition(), b_start)) {
                    mouse_crank_armed = true;
                }
                const bool cranking = IsKeyDown(KEY_S) || (mouse_crank_armed && IsMouseButtonDown(MOUSE_BUTTON_LEFT));
                audio.set_starter(cranking);
                ui_btn(fonts, b_start, cranking ? "CRANKING..." : "START [S]",
                    cranking ? Color{220, 120, 20, 255} : Color{22, 101, 52, 255},
                    cranking ? Color{234, 140, 30, 255} : Color{29, 130, 68, 255},
                    cranking ? Color{251, 191, 36, 255} : Color{74, 222, 128, 220}, WHITE, 14.5f);
            }
            if (IsKeyPressed(KEY_K)) {
                mouse_crank_armed = false;
                audio.set_ignition(false);
            }

            const float gx = bx + 116.0f;
            if (ui_btn(fonts, Rectangle{gx, by, 82.0f, 26.0f}, "GEAR - [DN]", Color{26, 33, 46, 255}, Color{38, 48, 68, 255}, Color{56, 70, 96, 255}, WHITE, 14.0f)) {
                audio.shift_gear(-1);
            }
            if (ui_btn(fonts, Rectangle{gx + 88.0f, by, 82.0f, 26.0f}, "GEAR + [UP]", Color{26, 33, 46, 255}, Color{38, 48, 68, 255}, Color{56, 70, 96, 255}, WHITE, 14.0f)) {
                audio.shift_gear(+1);
            }
            if (ui_btn(fonts, Rectangle{gx + 176.0f, by, 88.0f, 26.0f}, "NEUTRAL [N]", Color{26, 33, 46, 255}, Color{38, 48, 68, 255}, Color{56, 70, 96, 255}, WHITE, 14.0f)) {
                audio.set_gear(0);
            }
            const Rectangle b_cl{gx + 270.0f, by, 98.0f, 26.0f};
            ui_btn(fonts, b_cl, "CLUTCH [SHIFT]", Color{26, 33, 46, 255}, Color{38, 48, 68, 255}, Color{56, 70, 96, 255}, WHITE, 14.0f);
            const bool clutch_in = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT) || IsKeyDown(KEY_C) || (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(GetMousePosition(), b_cl));
            audio.set_clutch(clutch_in ? 0.0f : 1.0f);

            const char* mode_str = snapshot.engine_mode ? "4-STROKE" : "SINGLE-PUFF";
            const char* exh_str = (snapshot.exhaust_mode == vaile::ExhaustMode::STAGGERED_DUALS) ? "DUAL PIPES" : "2-INTO-1";
            fonts.text(
                TextFormat("%s | %s   |   THR: %3.0f%%   |   P_F: %4.2f BAR   |   P_R: %4.2f BAR   |   CLUTCH: %3.0f%%",
                    mode_str, exh_str, snapshot.throttle * 100.0f, snapshot.p_cyl_f_pa / 100000.0f, snapshot.p_cyl_r_pa / 100000.0f, snapshot.clutch * 100.0f),
                gx + 382.0f, by + 4.0f, 16.0f, Color{148, 163, 184, 255}, FontRole::Bebas
            );
        }

        // Audio Output Meter + Environmental Reverb Tag
        const float meter_y = bot_card.y + 48.0f;
        const float bar_x = bot_card.x + 116.0f;
        const float meter_w = 240.0f;
        const float meter_h = 12.0f;
        fonts.text("AUDIO OUTPUT", bot_card.x + 16.0f, meter_y - 2.0f, 14.5f, Color{148, 163, 184, 255}, FontRole::Bebas);
        DrawRectangleRounded(Rectangle{bar_x, meter_y, meter_w, meter_h}, 0.5f, 4, Color{24, 30, 44, 255});
        const float fill_w = std::clamp(snapshot.peak_audio, 0.0f, 1.0f) * meter_w;
        const Color bar_color = (snapshot.peak_audio > 0.85f) ? Color{236, 72, 153, 255} : ((snapshot.peak_audio > 0.30f) ? Color{139, 92, 246, 255} : Color{59, 130, 246, 255});
        if (fill_w > 2.0f) {
            DrawRectangleRounded(Rectangle{bar_x, meter_y, fill_w, meter_h}, 0.5f, 4, bar_color);
        }
        const char* env_str = "Shop Reverb (3%)";
        if (snapshot.env == vaile::AcousticEnv::OpenAirGround) env_str = "Open Air Ground Bounce";
        else if (snapshot.env == vaile::AcousticEnv::Dry) env_str = "Dry";
        fonts.text(
            TextFormat("Peak: %.2f   |   ZC: %.0f Hz   |   Space: %s", snapshot.peak_audio, snapshot.zc_freq_hz, env_str),
            bar_x + meter_w + 16.0f, meter_y - 2.0f, 14.0f, Color{186, 198, 216, 255}, FontRole::Body
        );

        // Compression Ratio, SM57 Distance & Angle sliders
        const float cr_y = bot_card.y + 78.0f;
        const float cr_x = bot_card.x + 150.0f;
        const float cr_w = 200.0f;
        const float cr_h = 10.0f;
        const Rectangle cr_hit{cr_x - 8.0f, cr_y - 6.0f, cr_w + 16.0f, cr_h + 12.0f};
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(GetMousePosition(), cr_hit)) {
            const float t_cr = std::clamp((GetMousePosition().x - cr_x) / cr_w, 0.0f, 1.0f);
            audio.compression_ratio.store(8.0f + t_cr * (13.5f - 8.0f), std::memory_order_relaxed);
        }
        const float cr_val = std::clamp(audio.compression_ratio.load(std::memory_order_relaxed), 8.0f, 13.5f);
        const float cr_frac = (cr_val - 8.0f) / (13.5f - 8.0f);
        fonts.text("COMPRESSION ([-/+])", bot_card.x + 16.0f, cr_y - 3.0f, 14.0f, Color{148, 163, 184, 255}, FontRole::Bebas);
        DrawRectangleRounded(Rectangle{cr_x, cr_y, cr_w, cr_h}, 0.5f, 4, Color{24, 30, 44, 255});
        DrawRectangleRounded(Rectangle{cr_x, cr_y, std::max(8.0f, cr_frac * cr_w), cr_h}, 0.5f, 4, Color{59, 130, 246, 255});
        DrawCircleV(Vector2{cr_x + cr_frac * cr_w, cr_y + cr_h * 0.5f}, 6.0f, WHITE);
        fonts.text(TextFormat("%.1f:1", cr_val), cr_x + cr_w + 12.0f, cr_y - 3.0f, 14.0f, Color{96, 165, 250, 255}, FontRole::Body);

        {
            const float sx = cr_x + cr_w + 78.0f;
            const float sw = 150.0f;
            const Rectangle d_hit{sx + 82.0f, cr_y - 6.0f, sw + 16.0f, cr_h + 12.0f};
            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(GetMousePosition(), d_hit)) {
                const float t_d = std::clamp((GetMousePosition().x - (sx + 90.0f)) / sw, 0.0f, 1.0f);
                audio.mic_dist_m.store(0.25f + t_d * 3.25f, std::memory_order_relaxed);
            }
            const float d_val = audio.mic_dist_m.load(std::memory_order_relaxed);
            const float d_frac = std::clamp((d_val - 0.25f) / 3.25f, 0.0f, 1.0f);
            fonts.text("SM57 DIST", sx, cr_y - 3.0f, 14.0f, Color{148, 163, 184, 255}, FontRole::Bebas);
            DrawRectangleRounded(Rectangle{sx + 90.0f, cr_y, sw, cr_h}, 0.5f, 4, Color{24, 30, 44, 255});
            DrawRectangleRounded(Rectangle{sx + 90.0f, cr_y, std::max(8.0f, d_frac * sw), cr_h}, 0.5f, 4, Color{139, 92, 246, 255});
            DrawCircleV(Vector2{sx + 90.0f + d_frac * sw, cr_y + cr_h * 0.5f}, 6.0f, WHITE);
            fonts.text(TextFormat("%.2fm", d_val), sx + 90.0f + sw + 10.0f, cr_y - 3.0f, 14.0f, Color{167, 139, 250, 255}, FontRole::Body);

            const float ax = sx + 90.0f + sw + 74.0f;
            const Rectangle a_hit{ax + 82.0f, cr_y - 6.0f, sw + 16.0f, cr_h + 12.0f};
            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(GetMousePosition(), a_hit)) {
                const float t_a = std::clamp((GetMousePosition().x - (ax + 90.0f)) / sw, 0.0f, 1.0f);
                audio.mic_angle_deg.store(t_a * 75.0f, std::memory_order_relaxed);
            }
            const float a_val = audio.mic_angle_deg.load(std::memory_order_relaxed);
            const float a_frac = std::clamp(a_val / 75.0f, 0.0f, 1.0f);
            fonts.text("SM57 ANG", ax, cr_y - 3.0f, 14.0f, Color{148, 163, 184, 255}, FontRole::Bebas);
            DrawRectangleRounded(Rectangle{ax + 90.0f, cr_y, sw, cr_h}, 0.5f, 4, Color{24, 30, 44, 255});
            DrawRectangleRounded(Rectangle{ax + 90.0f, cr_y, std::max(8.0f, a_frac * sw), cr_h}, 0.5f, 4, Color{236, 72, 153, 255});
            DrawCircleV(Vector2{ax + 90.0f + a_frac * sw, cr_y + cr_h * 0.5f}, 6.0f, WHITE);
            fonts.text(TextFormat("%.0f deg", a_val), ax + 90.0f + sw + 10.0f, cr_y - 3.0f, 14.0f, Color{244, 114, 182, 255}, FontRole::Body);
        }

        EndDrawing();
    }

    fonts.unload();
    CloseWindow();
    return 0;
}
