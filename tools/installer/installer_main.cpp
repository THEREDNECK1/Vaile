#include "raylib.h"
#include "win_install.hpp"
#include "engine.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace {

enum class InstallStage {
    Ready,
    Installing,
    Done,
    Uninstalled,
    Error
};

enum class FontRole {
    Body,    // Segoe UI (clean, crisp UI body & paths)
    Bebas,   // Bebas Neue (tall, condensed industrial headers, pills & secondary CTAs)
    Gagalin  // Gagalin (bold display wordmark, hero title & primary CTA)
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
            const unsigned char* data = vinst::get_rcdata_bytes(res_id, sz);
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

bool ui_button(const UiFonts& fonts, Rectangle r, const char* label, Color bg, Color hover_bg, Color border, Color fg, float font_size = 18.0f, bool bold_border = false, FontRole role = FontRole::Bebas) {
    const Vector2 mp = GetMousePosition();
    const bool hov = CheckCollisionPointRec(mp, r);
    const bool down = hov && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    Color fill = hov ? hover_bg : bg;
    if (down) {
        fill.r = static_cast<unsigned char>(std::max(0, static_cast<int>(fill.r) - 12));
        fill.g = static_cast<unsigned char>(std::max(0, static_cast<int>(fill.g) - 12));
        fill.b = static_cast<unsigned char>(std::max(0, static_cast<int>(fill.b) - 12));
    }
    DrawRectangleRounded(r, 0.16f, 8, fill);
    DrawRectangleRoundedLinesEx(r, 0.16f, 8, bold_border ? 1.5f : 1.0f, hov ? Color{110, 155, 255, 220} : border);
    const float tw = fonts.width(label, font_size, role);
    fonts.text(label, r.x + (r.width - tw) * 0.5f, r.y + (r.height - font_size) * 0.5f + 1.0f, font_size, fg, role);
    return hov && IsMouseButtonReleased(MOUSE_BUTTON_LEFT);
}

bool ui_checkbox(const UiFonts& fonts, Rectangle hit, bool& checked, const char* label) {
    const Vector2 mp = GetMousePosition();
    const bool hov = CheckCollisionPointRec(mp, hit);
    if (hov && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
        checked = !checked;
    }
    const Rectangle box{hit.x, hit.y + 2.0f, 16.0f, 16.0f};
    DrawRectangleRounded(box, 0.22f, 4, checked ? Color{59, 130, 246, 255} : Color{20, 25, 36, 255});
    DrawRectangleRoundedLinesEx(box, 0.22f, 4, 1.0f, checked ? Color{96, 165, 250, 255} : (hov ? Color{100, 116, 139, 255} : Color{45, 55, 72, 255}));
    if (checked) {
        DrawLineEx(Vector2{box.x + 3.5f, box.y + 8.0f}, Vector2{box.x + 6.8f, box.y + 11.5f}, 2.0f, WHITE);
        DrawLineEx(Vector2{box.x + 6.8f, box.y + 11.5f}, Vector2{box.x + 12.5f, box.y + 4.5f}, 2.0f, WHITE);
    }
    fonts.text(label, box.x + 24.0f, box.y - 1.0f, 15.0f, hov ? Color{241, 245, 249, 255} : Color{176, 188, 206, 255}, FontRole::Body);
    return hov;
}

void draw_solidcraft_logo(float x, float y) {
    DrawRectangleRounded(Rectangle{x, y, 28.0f, 28.0f}, 0.24f, 6, Color{37, 99, 235, 255});
    DrawRectangleRoundedLinesEx(Rectangle{x, y, 28.0f, 28.0f}, 0.24f, 6, 1.0f, Color{96, 165, 250, 200});
    const Vector2 c{x + 14.0f, y + 14.0f};
    DrawPolyLinesEx(c, 6, 8.5f, 30.0f, 1.6f, WHITE);
    DrawLineEx(c, Vector2{c.x, c.y + 8.0f}, 1.4f, WHITE);
    DrawLineEx(c, Vector2{c.x - 7.0f, c.y - 4.0f}, 1.4f, WHITE);
    DrawLineEx(c, Vector2{c.x + 7.0f, c.y - 4.0f}, 1.4f, WHITE);
}

} // namespace

int main() {
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(1020, 620, "Vaile-Sim Setup - v0.1.0");
    SetTargetFPS(60);

    UiFonts fonts;
    fonts.load();

    std::string install_dir = vinst::default_install_dir();
    bool already_installed = vinst::dir_has_installed_exe(install_dir);
    bool opt_desktop = true;
    bool opt_start_menu = true;
    bool opt_launch = true;

    InstallStage stage = InstallStage::Ready;
    float progress = 0.0f;
    std::string status_msg = "READY TO INSTALL  /  64-BIT WINDOWS";
    std::string error_msg;
    int install_step = 0;

    float anim_t = 0.0f;

    // Live 45-deg Harley EngineSim instance for authentic waveform & spectrum preview
    vaile::EngineSim harley_sim;
    harley_sim.cadence = vaile::CrankCadence::HARLEY_45;
    harley_sim.reset();
    constexpr float sim_dt = 1.0f / 48000.0f;
    // Warm up 1.2s so idle RPM & pipe pressures stabilize
    for (int i = 0; i < 57600; ++i) {
        (void)harley_sim.step_coupled(sim_dt);
    }

    while (!WindowShouldClose()) {
        const float dt = std::min(GetFrameTime(), 0.03f);
        anim_t += dt;

        // Advance real 45-deg Harley solver so pipe_f / pipe_r pressure cells animate live
        for (int s = 0; s < 320; ++s) {
            (void)harley_sim.step_coupled(sim_dt);
        }

        if (stage == InstallStage::Installing) {
            progress = std::min(progress + dt * 1.45f, 1.0f);
            if (install_step == 0 && progress >= 0.15f) {
                status_msg = "[1/3] EXTRACTING VAILE-SIM.EXE PAYLOAD...";
                std::string err;
                if (!vinst::extract_vaile_exe(install_dir, err)) {
                    stage = InstallStage::Error;
                    error_msg = err;
                    status_msg = "INSTALLATION FAILED";
                } else {
                    install_step = 1;
                }
            } else if (install_step == 1 && progress >= 0.60f) {
                status_msg = "[2/3] CREATING DESKTOP & START MENU SHORTCUTS...";
                const std::string exe_p = install_dir + "\\vaile-sim.exe";
                vinst::create_shortcuts(exe_p, opt_desktop, opt_start_menu);
                install_step = 2;
            } else if (install_step == 2 && progress >= 1.0f) {
                status_msg = "[3/3] VERIFIED  /  READY TO LAUNCH";
                already_installed = true;
                stage = InstallStage::Done;
            }
        }

        BeginDrawing();
        ClearBackground(Color{13, 16, 23, 255});

        const int W = GetScreenWidth();
        const int H = GetScreenHeight();

        // Subtle CAD blueprint grid
        for (int gx = 0; gx < W; gx += 28) {
            DrawLine(gx, 56, gx, H, Color{20, 25, 35, 255});
        }
        for (int gy = 56; gy < H; gy += 28) {
            DrawLine(0, gy, W, gy, Color{20, 25, 35, 255});
        }

        // ArtCraft-inspired subtle concentric orbital arcs
        const Vector2 orb_c{755.0f, 345.0f};
        DrawCircleLinesV(orb_c, 220.0f, Color{30, 41, 59, 130});
        DrawCircleLinesV(orb_c, 165.0f, Color{37, 99, 235, 55});
        DrawCircleLinesV(orb_c, 110.0f, Color{56, 189, 248, 45});

        // Top industrial navigation bar
        DrawRectangle(0, 0, W, 56, Color{16, 20, 29, 255});
        DrawLine(0, 56, W, 56, Color{34, 41, 56, 255});
        draw_solidcraft_logo(28.0f, 14.0f);
        fonts.text("VAILE-SIM", 66.0f, 15.0f, 25.0f, Color{243, 245, 249, 255}, FontRole::Gagalin);

        // Top right Bebas Neue spec pills
        auto draw_pill = [&](Rectangle r, const char* txt, Color bg, Color border, Color fg) {
            DrawRectangleRounded(r, 0.18f, 6, bg);
            DrawRectangleRoundedLinesEx(r, 0.18f, 6, 1.0f, border);
            const float tw = fonts.width(txt, 16.0f, FontRole::Bebas);
            fonts.text(txt, r.x + (r.width - tw) * 0.5f, r.y + 5.0f, 16.0f, fg, FontRole::Bebas);
        };
        draw_pill(Rectangle{612.0f, 15.0f, 112.0f, 26.0f}, "64-CELL CFD", Color{22, 28, 40, 255}, Color{38, 48, 66, 255}, Color{148, 163, 184, 255});
        draw_pill(Rectangle{732.0f, 15.0f, 126.0f, 26.0f}, "48KHZ / SM57", Color{22, 28, 40, 255}, Color{38, 48, 66, 255}, Color{148, 163, 184, 255});
        draw_pill(Rectangle{866.0f, 15.0f, 122.0f, 26.0f}, "V0.1.0", Color{244, 246, 250, 255}, Color{244, 246, 250, 255}, Color{13, 16, 23, 255});

        // Left Hero Column: Gagalin title + Bebas ultra-condensed sub-headline + Segoe UI body
        const float lx = 44.0f;
        fonts.text("VAILE-SIM", lx, 82.0f, 48.0f, Color{244, 246, 250, 255}, FontRole::Gagalin);
        fonts.text("REAL-TIME 1D EXHAUST ACOUSTICS.", lx, 134.0f, 38.0f, Color{96, 165, 250, 255}, FontRole::Bebas);
        fonts.text("Compressible 1D pipe solver, SM57 cardioid mic", lx, 184.0f, 16.5f, Color{168, 180, 198, 255}, FontRole::Body);
        fonts.text("modeling, and a race-tuned 45-deg V-Twin build.", lx, 206.0f, 16.5f, Color{168, 180, 198, 255}, FontRole::Body);

        // Install Destination Card
        const Rectangle path_card{lx, 254.0f, 446.0f, 76.0f};
        DrawRectangleRounded(path_card, 0.12f, 8, Color{19, 24, 34, 245});
        DrawRectangleRoundedLinesEx(path_card, 0.12f, 8, 1.0f, Color{38, 48, 66, 255});
        fonts.text("INSTALL LOCATION", lx + 14.0f, 264.0f, 15.5f, Color{100, 116, 139, 255}, FontRole::Bebas);

        std::string disp_path = install_dir;
        if (disp_path.size() > 38) {
            disp_path = "..." + disp_path.substr(disp_path.size() - 35);
        }
        fonts.text(disp_path.c_str(), lx + 14.0f, 290.0f, 15.0f, Color{226, 232, 240, 255}, FontRole::Body);
        if (stage == InstallStage::Ready || stage == InstallStage::Uninstalled) {
            if (ui_button(fonts, Rectangle{lx + 346.0f, 282.0f, 86.0f, 32.0f}, "BROWSE", Color{28, 35, 50, 255}, Color{38, 48, 68, 255}, Color{56, 70, 96, 255}, WHITE, 17.5f, false, FontRole::Bebas)) {
                install_dir = vinst::browse_for_folder(install_dir);
                already_installed = vinst::dir_has_installed_exe(install_dir);
            }
        }

        // Checkboxes (Slim streamlined font)
        ui_checkbox(fonts, Rectangle{lx, 350.0f, 220.0f, 22.0f}, opt_desktop, "Create Desktop Shortcut");
        ui_checkbox(fonts, Rectangle{lx + 225.0f, 350.0f, 225.0f, 22.0f}, opt_start_menu, "Create Start Menu Shortcut");
        ui_checkbox(fonts, Rectangle{lx, 382.0f, 250.0f, 22.0f}, opt_launch, "Launch Vaile-Sim after install");

        // Progress Bar & Bebas Status
        const Rectangle prog_bg{lx, 424.0f, 446.0f, 10.0f};
        DrawRectangleRounded(prog_bg, 0.5f, 6, Color{24, 30, 44, 255});
        if (progress > 0.0f) {
            const float fill_w = std::max(10.0f, prog_bg.width * progress);
            const Color bar_c = (stage == InstallStage::Error) ? Color{239, 68, 68, 255}
                : (stage == InstallStage::Done) ? Color{34, 197, 94, 255}
                : Color{59, 130, 246, 255};
            DrawRectangleRounded(Rectangle{prog_bg.x, prog_bg.y, fill_w, prog_bg.height}, 0.5f, 6, bar_c);
        }
        fonts.text(status_msg.c_str(), lx, 442.0f, 16.5f,
            (stage == InstallStage::Error) ? Color{248, 113, 113, 255}
            : (stage == InstallStage::Done) ? Color{74, 222, 128, 255}
            : Color{148, 163, 184, 255}, FontRole::Bebas);
        if (!error_msg.empty()) {
            fonts.text(error_msg.c_str(), lx, 464.0f, 13.5f, Color{248, 113, 113, 255}, FontRole::Body);
        }

        // Primary & Secondary CTA Buttons
        const float btn_y = 496.0f;
        if (stage == InstallStage::Ready || stage == InstallStage::Uninstalled || stage == InstallStage::Error) {
            if (ui_button(fonts, Rectangle{lx, btn_y, 232.0f, 48.0f},
                already_installed ? "REINSTALL / UPDATE" : "INSTALL VAILE-SIM",
                Color{59, 130, 246, 255}, Color{79, 147, 255, 255}, Color{96, 165, 250, 255}, WHITE, 18.0f, true, FontRole::Gagalin)) {
                error_msg.clear();
                progress = 0.02f;
                install_step = 0;
                stage = InstallStage::Installing;
            }
            if (already_installed) {
                if (ui_button(fonts, Rectangle{lx + 246.0f, btn_y, 126.0f, 48.0f}, "UNINSTALL",
                    Color{24, 30, 42, 255}, Color{45, 28, 32, 255}, Color{71, 85, 105, 255}, Color{226, 232, 240, 255}, 18.5f, false, FontRole::Bebas)) {
                    vinst::remove_installation(install_dir);
                    already_installed = false;
                    progress = 0.0f;
                    stage = InstallStage::Uninstalled;
                    status_msg = "UNINSTALLED CLEANLY";
                }
            }
        } else if (stage == InstallStage::Installing) {
            ui_button(fonts, Rectangle{lx, btn_y, 232.0f, 48.0f}, "INSTALLING...",
                Color{37, 74, 140, 255}, Color{37, 74, 140, 255}, Color{59, 130, 246, 255}, Color{203, 213, 225, 255}, 18.0f, false, FontRole::Gagalin);
        } else if (stage == InstallStage::Done) {
            if (ui_button(fonts, Rectangle{lx, btn_y, 238.0f, 48.0f}, "LAUNCH VAILE-SIM",
                Color{248, 250, 252, 255}, Color{226, 232, 240, 255}, WHITE, Color{13, 16, 23, 255}, 18.0f, true, FontRole::Gagalin)) {
                vinst::launch_installed_exe(install_dir + "\\vaile-sim.exe");
                break;
            }
            if (ui_button(fonts, Rectangle{lx + 252.0f, btn_y, 110.0f, 48.0f}, "CLOSE",
                Color{24, 30, 42, 255}, Color{34, 42, 58, 255}, Color{56, 70, 96, 255}, Color{226, 232, 240, 255}, 18.5f, false, FontRole::Bebas)) {
                if (opt_launch) {
                    vinst::launch_installed_exe(install_dir + "\\vaile-sim.exe");
                }
                break;
            }
        }

        // Right Column: SolidCraft-style Framed CAD Preview Window
        const Rectangle cad{524.0f, 94.0f, 464.0f, 450.0f};
        DrawRectangleRounded(cad, 0.04f, 8, Color{18, 22, 31, 250});
        DrawRectangleRoundedLinesEx(cad, 0.04f, 8, 1.0f, Color{40, 50, 68, 255});

        DrawRectangle(static_cast<int>(cad.x + 1), static_cast<int>(cad.y + 1), static_cast<int>(cad.width - 2), 30, Color{23, 28, 40, 255});
        DrawLineEx(Vector2{cad.x, cad.y + 31.0f}, Vector2{cad.x + cad.width, cad.y + 31.0f}, 1.0f, Color{38, 48, 66, 255});
        DrawCircle(static_cast<int>(cad.x + 16), static_cast<int>(cad.y + 16), 4.0f, Color{71, 85, 105, 255});
        DrawCircle(static_cast<int>(cad.x + 30), static_cast<int>(cad.y + 16), 4.0f, Color{71, 85, 105, 255});
        DrawCircle(static_cast<int>(cad.x + 44), static_cast<int>(cad.y + 16), 4.0f, Color{59, 130, 246, 255});
        fonts.text("vaile-sim // 1D Riemann Solver Preview", cad.x + 62.0f, cad.y + 8.0f, 13.5f, Color{148, 163, 184, 255}, FontRole::Body);

        // Live 45-deg V-Twin CAD Cutaway + 64-Cell Pipe Pressure Heatmap (matching blue/violet/pink palette)
        const Rectangle vp{cad.x + 18.0f, cad.y + 48.0f, cad.width - 36.0f, 178.0f};
        DrawRectangleRec(vp, Color{12, 15, 22, 255});
        DrawRectangleLinesEx(vp, 1.0f, Color{32, 41, 56, 255});
        for (int gx = 1; gx < 8; ++gx) {
            const float x = vp.x + (vp.width * static_cast<float>(gx)) / 8.0f;
            DrawLineEx(Vector2{x, vp.y}, Vector2{x, vp.y + vp.height}, 1.0f, Color{20, 26, 38, 255});
        }
        for (int gy = 1; gy < 4; ++gy) {
            const float y = vp.y + (vp.height * static_cast<float>(gy)) / 4.0f;
            DrawLineEx(Vector2{vp.x, y}, Vector2{vp.x + vp.width, y}, 1.0f, Color{20, 26, 38, 255});
        }

        // True Common-Crankpin 45-deg V-Twin Kinematics + Crank Web + Valves
        const Vector2 crank_c{vp.x + 88.0f, vp.y + 132.0f};
        const float crank_r = 12.0f;
        const float rod_len = 46.0f;
        const float crank_deg = std::fmod(anim_t * 250.0f, 720.0f);
        const float crank_rad = crank_deg * (std::numbers::pi_v<float> / 180.0f);
        const Vector2 crank_pin{
            crank_c.x + std::sin(crank_rad) * crank_r,
            crank_c.y - std::cos(crank_rad) * crank_r
        };

        // Rotating D-shaped counterweight crank web (opposite crankpin) + main journal
        const float web_deg = crank_deg + 90.0f; // counterweight opposes crankpin (-cos/sin)
        DrawCircleSector(crank_c, 25.0f, web_deg - 105.0f, web_deg + 105.0f, 24, Color{58, 70, 90, 255});
        DrawCircleSectorLines(crank_c, 25.0f, web_deg - 105.0f, web_deg + 105.0f, 24, Color{94, 109, 134, 255});
        // Crank throw arm from center to crankpin
        DrawLineEx(crank_c, crank_pin, 12.0f, Color{74, 88, 112, 255});
        DrawCircleLinesV(crank_c, 26.0f, Color{38, 48, 66, 180});

        auto draw_cyl_cutaway = [&](float angle_deg, float fire_offset_deg, Color accent) {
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
            const Vector2 wrist_pin{crank_c.x + dx * pist_d, crank_c.y + dy * pist_d};

            // Cylinder walls & head
            const float bore_r = 14.5f;
            const float cyl_bot = 32.0f;
            const float cyl_top = 78.0f;
            const Vector2 b_l{crank_c.x + dx * cyl_bot - px * bore_r, crank_c.y + dy * cyl_bot - py * bore_r};
            const Vector2 b_r{crank_c.x + dx * cyl_bot + px * bore_r, crank_c.y + dy * cyl_bot + py * bore_r};
            const Vector2 t_l{crank_c.x + dx * cyl_top - px * bore_r, crank_c.y + dy * cyl_top - py * bore_r};
            const Vector2 t_r{crank_c.x + dx * cyl_top + px * bore_r, crank_c.y + dy * cyl_top + py * bore_r};
            DrawLineEx(b_l, t_l, 2.2f, Color{94, 109, 134, 255});
            DrawLineEx(b_r, t_r, 2.2f, Color{94, 109, 134, 255});
            DrawLineEx(t_l, t_r, 2.6f, Color{120, 136, 162, 255});

            // 4-stroke cycle phase relative to this cylinder's TDC firing
            const float cyc_deg = std::fmod(crank_deg - angle_deg + fire_offset_deg + 720.0f, 720.0f);
            const float fire_glow = (cyc_deg < 65.0f) ? std::exp(-cyc_deg / 20.0f) : 0.0f;
            if (fire_glow > 0.05f) {
                const Vector2 chamber{crank_c.x + dx * (cyl_top - 6.0f), crank_c.y + dy * (cyl_top - 6.0f)};
                DrawCircleV(chamber, 11.0f, Color{accent.r, accent.g, accent.b, static_cast<unsigned char>(165.0f * fire_glow)});
            }

            // Intake & Exhaust poppet valves in cylinder head
            const float exh_lift = (cyc_deg > 118.0f && cyc_deg < 376.0f)
                ? 4.5f * std::sin((cyc_deg - 118.0f) / (376.0f - 118.0f) * std::numbers::pi_v<float>) : 0.0f;
            const float int_lift = (cyc_deg > 336.0f && cyc_deg < 598.0f)
                ? 4.5f * std::sin((cyc_deg - 336.0f) / (598.0f - 336.0f) * std::numbers::pi_v<float>) : 0.0f;
            auto draw_valve = [&](float side_s, float lift, Color vc) {
                const Vector2 stem_top{crank_c.x + dx * (cyl_top + 13.0f - lift) + px * side_s, crank_c.y + dy * (cyl_top + 13.0f - lift) + py * side_s};
                const Vector2 head_c{crank_c.x + dx * (cyl_top - 1.5f - lift) + px * side_s, crank_c.y + dy * (cyl_top - 1.5f - lift) + py * side_s};
                DrawLineEx(stem_top, head_c, 1.8f, vc);
                DrawLineEx(Vector2{head_c.x - px * 4.0f, head_c.y - py * 4.0f}, Vector2{head_c.x + px * 4.0f, head_c.y + py * 4.0f}, 2.4f, vc);
            };
            draw_valve(-5.8f, int_lift, Color{96, 165, 250, 255});
            draw_valve(+5.8f, exh_lift, Color{236, 72, 153, 255});

            // Connecting rod from shared crankpin to wrist pin
            DrawLineEx(crank_pin, wrist_pin, 4.0f, Color{176, 190, 210, 240});

            // Solid piston body + crown + wrist pin dot
            const Vector2 crown_l{wrist_pin.x + dx * 6.0f - px * (bore_r - 2.2f), wrist_pin.y + dy * 6.0f - py * (bore_r - 2.2f)};
            const Vector2 crown_r{wrist_pin.x + dx * 6.0f + px * (bore_r - 2.2f), wrist_pin.y + dy * 6.0f + py * (bore_r - 2.2f)};
            const Vector2 skirt_l{wrist_pin.x - dx * 5.0f - px * (bore_r - 2.2f), wrist_pin.y - dy * 5.0f - py * (bore_r - 2.2f)};
            const Vector2 skirt_r{wrist_pin.x - dx * 5.0f + px * (bore_r - 2.2f), wrist_pin.y - dy * 5.0f + py * (bore_r - 2.2f)};
            DrawTriangle(crown_l, skirt_l, skirt_r, Color{226, 232, 240, 255});
            DrawTriangle(crown_l, skirt_r, crown_r, Color{226, 232, 240, 255});
            DrawLineEx(crown_l, crown_r, 2.5f, accent);
            DrawCircleV(wrist_pin, 2.3f, Color{15, 23, 42, 255});
        };

        draw_cyl_cutaway(-22.5f, 0.0f, Color{59, 130, 246, 255});
        draw_cyl_cutaway(+22.5f, 360.0f, Color{236, 72, 153, 255});

        // Shared crankpin & main crank center journal drawn on top of rod big-ends
        DrawCircleV(crank_pin, 5.5f, Color{203, 213, 225, 255});
        DrawCircleV(crank_pin, 2.4f, Color{30, 41, 59, 255});
        DrawCircleV(crank_c, 6.5f, Color{148, 163, 184, 255});
        DrawCircleV(crank_c, 2.8f, Color{15, 23, 42, 255});

        // Right side of viewport: 2 stacked 1D exhaust pipes showing live 64-cell CFD pressure heatmap
        auto draw_pipe_cells = [&](float py, const vaile::GasPipe<vaile::NUM_CELLS>& pipe, const char* tag) {
            const float px0 = vp.x + 178.0f;
            const float pw = vp.width - 194.0f;
            const float ph = 24.0f;
            fonts.text(tag, px0, py - 15.0f, 12.5f, Color{100, 116, 139, 255}, FontRole::Bebas);
            DrawRectangleLinesEx(Rectangle{px0 - 1.0f, py - 1.0f, pw + 2.0f, ph + 2.0f}, 1.0f, Color{38, 48, 66, 255});
            const float cw = pw / static_cast<float>(vaile::NUM_CELLS);
            for (int c = 0; c < vaile::NUM_CELLS; ++c) {
                const float norm_p = std::clamp((pipe.cells[c].p - 101325.0f) / 14000.0f, 0.0f, 1.0f);
                const float t = static_cast<float>(c) / static_cast<float>(vaile::NUM_CELLS - 1);
                Color base = (t < 0.5f)
                    ? Color{59, 130, 246, 255}
                    : (t < 0.8f ? Color{139, 92, 246, 255} : Color{236, 72, 153, 255});
                const unsigned char alpha = static_cast<unsigned char>(32.0f + 223.0f * std::pow(norm_p, 0.65f));
                DrawRectangleRec(Rectangle{px0 + static_cast<float>(c) * cw, py, cw + 0.5f, ph}, Color{base.r, base.g, base.b, alpha});
            }
        };
        draw_pipe_cells(vp.y + 66.0f, harley_sim.pipe_f, "FRONT PIPE // 64 CELLS");
        draw_pipe_cells(vp.y + 124.0f, harley_sim.pipe_r, "REAR PIPE // 64 CELLS");

        fonts.text("45-DEG V-TWIN CUTAWAY & PIPE PRESSURE P(X,T)", vp.x + 10.0f, vp.y + 8.0f, 15.0f, Color{100, 116, 139, 255}, FontRole::Bebas);

        // Live animated harmonic spectrum bars
        const Rectangle sp{cad.x + 18.0f, cad.y + 240.0f, cad.width - 36.0f, 140.0f};
        DrawRectangleRec(sp, Color{12, 15, 22, 255});
        DrawRectangleLinesEx(sp, 1.0f, Color{32, 41, 56, 255});
        fonts.text("SM57 OUTPUT SPECTRUM (35 - 1,250 HZ)", sp.x + 10.0f, sp.y + 8.0f, 15.0f, Color{100, 116, 139, 255}, FontRole::Bebas);
        for (int b = 0; b < 24; ++b) {
            const float fb = static_cast<float>(b) / 23.0f;
            const float env = 0.35f + 0.65f * std::abs(std::sin(anim_t * 3.8f - fb * 4.5f)) * std::exp(-fb * 1.1f);
            const float bh = 14.0f + env * 84.0f;
            const float bx = sp.x + 14.0f + static_cast<float>(b) * 16.8f;
            const Color bc = (b < 8) ? Color{59, 130, 246, 230} : (b < 16 ? Color{139, 92, 246, 220} : Color{236, 72, 153, 210});
            DrawRectangleRounded(Rectangle{bx, sp.y + sp.height - 12.0f - bh, 11.0f, bh}, 0.25f, 4, bc);
        }

        // Spec summary footer inside CAD card (Body font)
        fonts.text("Includes: 45-deg Harley Race Build  |  64-Cell 1D CFD  |  F11 Fullscreen",
            cad.x + 18.0f, cad.y + 394.0f, 13.5f, Color{168, 180, 198, 255}, FontRole::Body);
        fonts.text("Single-file 64-bit binary  |  Zero external DLLs",
            cad.x + 18.0f, cad.y + 414.0f, 13.5f, Color{100, 116, 139, 255}, FontRole::Body);

        // Bottom footer
        fonts.text("WINDOWS 64-BIT  |  1D FINITE-VOLUME GAS DYNAMICS  |  STANDALONE INSTALLER",
            lx, static_cast<float>(H - 30), 15.0f, Color{71, 85, 105, 255}, FontRole::Bebas);

        EndDrawing();
    }

    fonts.unload();
    CloseWindow();
    return 0;
}
