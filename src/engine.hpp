#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "gas_dynamics.hpp"

namespace vaile {

enum class ExhaustMode : int {
    TWO_INTO_ONE = 0,
    STAGGERED_DUALS = 1,
};

enum class CrankCadence : int {
    HARLEY_45 = 0,     // 315 deg / 405 deg uneven 45-deg V-twin (1,202 cc)
    EVEN_360 = 1,      // 360 deg / 360 deg even-fire twin
    CROSSPLANE_V8 = 2, // 90 deg cross-plane V8
    VTWIN_90 = 3,      // 270 deg / 450 deg uneven 90-deg V-twin (1,202 cc)
    SINGLE_CYL = 4,    // 720 deg single cylinder (601 cc)
};

struct EngineSpec {
    float bore_m;
    float stroke_m;
    float rod_m;
    float comp_ratio;
    float d_intake_valve;
    float d_exhaust_valve;
    float max_lift_m;
    float evo_deg;
    float evc_deg;
    float ivo_deg;
    float ivc_deg;
    float idle_stop_throttle;
    float j_flywheel;
};

// Preset 1: 45-deg Harley Evo V-Twin (1,202 cc: 88.9 mm bore x 96.8 mm stroke)
inline constexpr EngineSpec HARLEY_SPEC{
    0.0889f, // 88.9 mm bore
    0.0968f, // 96.8 mm stroke -> 1,202 cc total
    0.1759f, // 175.9 mm rod
    11.4f,   // 11.4:1 high-compression race pistons
    0.0445f, // 44.5 mm oversized race intake valve
    0.0485f, // 48.5 mm race exhaust valve
    0.0155f, // 15.5 mm (0.610") big race cam lift
    118.0f,  // EVO 118 deg ATDC
    376.0f,  // EVC 16 deg ATDC intake (258 deg duration, 40 deg race overlap)
    336.0f,  // IVO 24 deg BTDC intake
    598.0f,  // IVC 58 deg ABDC compression (7,500 RPM breathing)
    0.014f,  // idle air bypass -> lumpy race cam idle
    0.082f,  // 0.082 kg*m^2 lightened race flywheel for snappy throttle response
};

// Preset 2: 90-deg Cross-Plane V8 (7.0L / 427 ci: 107.95 mm bore x 95.5 mm stroke)
inline constexpr EngineSpec V8_350_SPEC{
    0.10795f, // 107.95 mm (4.250") bore
    0.09550f, // 95.50 mm (3.760") stroke -> 6,993 cc (427 ci) Big-Block V8
    0.15580f, // 155.8 mm (6.135") big-block rod
    11.5f,    // 11.5:1 race compression
    0.05560f, // 55.6 mm (2.19") intake valve
    0.04780f, // 47.8 mm (1.88") exhaust valve
    0.0172f,  // 17.2 mm (0.677") solid-roller race cam lift
    114.0f,   // EVO 114 deg ATDC
    382.0f,   // EVC 22 deg ATDC overlap (268 deg duration)
    326.0f,   // IVO 34 deg BTDC overlap (56 deg aggressive race cam overlap)
    612.0f,   // IVC 72 deg ABDC (7,500 RPM high-rev breathing)
    0.0042f, // Idle air bypass -> choppy race idle
    0.280f,  // Lightened billet flywheel for snappy throttle response
};

using HarleySpec = EngineSpec;

struct DrivelineSpec {
    int num_gears;
    std::array<float, 6> ratios;
    float primary;
    float final_drive;
    float mass_kg;
    float wheel_r_m;
    float cda_m2;
    float clutch_cap_nm;
};

inline constexpr DrivelineSpec HARLEY_DRIVE{5, {3.60f, 2.30f, 1.55f, 1.12f, 0.85f, 0.0f}, 1.44f, 2.19f, 360.0f, 0.33f, 0.39f, 260.0f};
inline constexpr DrivelineSpec V8_DRIVE{6, {3.10f, 1.95f, 1.35f, 1.00f, 0.75f, 0.58f}, 1.00f, 3.73f, 1650.0f, 0.34f, 0.80f, 1100.0f};

class CylinderUnit {
public:
    float crank_deg{115.0f};
    float prev_deg{115.0f};
    float m_cyl{0.0f};
    float u_cyl{0.0f};
    float m_trapped{0.0f};
    float p_man{P_AMB * 0.40f};
    float comb_heat_added{0.0f};
    float cycle_var{1.0f};
    float last_evo_p_cyl_pa{P_AMB};
    float last_peak_p_cyl_pa{P_AMB};
    float cycle_peak_p_pa{P_AMB};
    float last_exh_lift_m{0.0f};
    bool spark_cut{false};

    void reset_to_ambient(float start_deg, const EngineSpec& spec = HARLEY_SPEC, float cr_override = -1.0f) noexcept {
        const float cr = (cr_override > 1.5f) ? cr_override : spec.comp_ratio;
        crank_deg = start_deg;
        prev_deg = start_deg;
        const float v = volume_at_deg(crank_deg, spec, cr);
        m_cyl = (P_AMB * v) / (R_AIR * T_AMB);
        u_cyl = m_cyl * CV_AIR * T_AMB;
        m_trapped = m_cyl;
        p_man = P_AMB * 0.40f;
        comb_heat_added = 0.0f;
        cycle_var = 1.0f;
        last_evo_p_cyl_pa = P_AMB;
        last_peak_p_cyl_pa = P_AMB;
        cycle_peak_p_pa = P_AMB;
        last_exh_lift_m = 0.0f;
        spark_cut = false;
    }

    void charge_blowdown(float cr_override = -1.0f) noexcept {
        constexpr float p_charge = 480000.0f;
        constexpr float t_charge = 1450.0f;
        const float cr = (cr_override > 1.5f) ? cr_override : HARLEY_SPEC.comp_ratio;
        crank_deg = HARLEY_SPEC.evo_deg;
        prev_deg = HARLEY_SPEC.evo_deg;
        const float v = volume_at_deg(crank_deg, HARLEY_SPEC, cr);
        m_cyl = (p_charge * v) / (R_AIR * t_charge);
        u_cyl = m_cyl * CV_AIR * t_charge;
    }

    [[nodiscard]] float temperature_k() const noexcept {
        if (!std::isfinite(m_cyl) || !std::isfinite(u_cyl) || m_cyl <= 1e-7f) {
            return T_AMB;
        }
        return std::clamp(u_cyl / (m_cyl * CV_AIR), 200.0f, 3600.0f);
    }

    [[nodiscard]] float pressure_pa(const EngineSpec& spec = HARLEY_SPEC, float cr_override = -1.0f) const noexcept {
        const float cr = (cr_override > 1.5f) ? cr_override : spec.comp_ratio;
        const float v = volume_at_deg(crank_deg, spec, cr);
        if (!std::isfinite(m_cyl) || !std::isfinite(u_cyl) || m_cyl <= 1e-7f || v <= 1e-8f) {
            return P_AMB;
        }
        return std::clamp((m_cyl * R_AIR * temperature_k()) / v, 25000.0f, 9000000.0f);
    }

    /// Smooth C1 exhaust cam flank: L(theta) = L_max * s * sqrt(s) (or sin^1.28 for big-block V8).
    [[nodiscard]] static float exhaust_lift_m(float deg, const EngineSpec& spec = HARLEY_SPEC, float exp_override = 1.5f) noexcept {
        if (deg < spec.evo_deg || deg > spec.evc_deg) {
            return 0.0f;
        }
        const float phase = (deg - spec.evo_deg) / (spec.evc_deg - spec.evo_deg);
        const float s = std::max(std::sin(std::numbers::pi_v<float> * phase), 0.0f);
        if (exp_override < 1.45f) {
            return spec.max_lift_m * std::pow(s, exp_override) * seating_envelope(deg, spec);
        }
        return spec.max_lift_m * (s * std::sqrt(s)) * seating_envelope(deg, spec);
    }

    /// C2 smootherstep seating envelope over the first/last 5 deg of the exhaust opening window.
    [[nodiscard]] static float seating_envelope(float deg, const EngineSpec& spec) noexcept {
        constexpr float RAMP_DEG = 5.0f;
        const float d = std::min(deg - spec.evo_deg, spec.evc_deg - deg);
        const float t = std::clamp(d / RAMP_DEG, 0.0f, 1.0f);
        return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
    }

    /// C2 smooth raised-cosine intake valve lift.
    [[nodiscard]] static float intake_lift_m(float deg, const EngineSpec& spec = HARLEY_SPEC) noexcept {
        if (deg < spec.ivo_deg || deg > spec.ivc_deg) {
            return 0.0f;
        }
        const float phase = (deg - spec.ivo_deg) / (spec.ivc_deg - spec.ivo_deg);
        const float s = std::sin(std::numbers::pi_v<float> * phase);
        return spec.max_lift_m * s * s;
    }

    [[nodiscard]] static float dx_dtheta_m(float deg, const EngineSpec& spec = HARLEY_SPEC) noexcept {
        const float crank_r = spec.stroke_m * 0.5f;
        const float rad = deg * (std::numbers::pi_v<float> / 180.0f);
        const float s = std::sin(rad);
        const float c = std::cos(rad);
        const float root = std::sqrt(std::max(spec.rod_m * spec.rod_m - crank_r * crank_r * s * s, 1e-6f));
        return crank_r * s + (crank_r * crank_r * s * c) / root;
    }

    [[nodiscard]] float instantaneous_torque_nm(const EngineSpec& spec = HARLEY_SPEC, float cr_override = -1.0f) const noexcept {
        const float a_piston = std::numbers::pi_v<float> * (spec.bore_m * 0.5f) * (spec.bore_m * 0.5f);
        return (pressure_pa(spec, cr_override) - P_AMB) * a_piston * dx_dtheta_m(crank_deg, spec);
    }

    void step_thermo(float d_deg, float dt, float eff_throttle, float current_rpm, std::uint32_t& rng_state, const EngineSpec& spec = HARLEY_SPEC, float cr_override = -1.0f, float lift_exp = 1.5f, bool rev_cut_active = false) noexcept {
        const float cr = (cr_override > 1.5f) ? cr_override : spec.comp_ratio;
        const float v_old = volume_at_deg(crank_deg, spec, cr);
        const float p_old = pressure_pa(spec, cr);
        cycle_peak_p_pa = std::max(cycle_peak_p_pa, p_old);

        prev_deg = crank_deg;
        crank_deg += d_deg;
        if (crank_deg >= 720.0f) {
            crank_deg -= 720.0f;
            comb_heat_added = 0.0f;
            last_peak_p_cyl_pa = cycle_peak_p_pa;
            cycle_peak_p_pa = p_old;
            rng_state ^= rng_state << 13;
            rng_state ^= rng_state >> 17;
            rng_state ^= rng_state << 5;
            const float n = static_cast<float>(static_cast<std::int32_t>(rng_state)) * (1.0f / 2147483648.0f);
            // Cammy overlap lope at idle: larger cycle-to-cycle scatter below 1,150 RPM & closed throttle
            const float lope_w = (1.0f - std::clamp((current_rpm - 800.0f) / 400.0f, 0.0f, 1.0f))
                               * (1.0f - std::clamp((eff_throttle - 0.04f) / 0.08f, 0.0f, 1.0f));
            const float var_amp = 0.025f + 0.055f * lope_w; // lumpy big-cam overlap idle scatter
            cycle_var = 1.0f + var_amp * n;
        }

        if (prev_deg < spec.evo_deg && crank_deg >= spec.evo_deg) {
            last_evo_p_cyl_pa = p_old;
        }
        if (prev_deg < spec.ivc_deg && crank_deg >= spec.ivc_deg) {
            const float a_p = std::numbers::pi_v<float> * (spec.bore_m * 0.5f) * (spec.bore_m * 0.5f);
            const float v_disp = a_p * spec.stroke_m;
            const float m_max_ivc = 0.94f * RHO_AMB * v_disp;
            m_trapped = std::min(m_cyl, m_max_ivc);
        }

        const float v_new = volume_at_deg(crank_deg, spec, cr);
        u_cyl -= p_old * (v_new - v_old);

        // Latch ignition-cut rev limiter at spark timing (2 deg ATDC) so burns never abort mid-stroke
        if (prev_deg < 2.0f && crank_deg >= 2.0f) {
            spark_cut = rev_cut_active;
        }

        // Fast race Wiebe combustion heat release (faster squish burn & higher Otto efficiency at high CR)
        if (!spark_cut && crank_deg >= 2.0f && crank_deg <= 38.0f) {
            const float theta_since_ign = crank_deg - 2.0f;
            const float burn_dur = std::clamp(34.0f - (cr - 8.0f) * 2.0f, 22.0f, 36.0f);
            const float x = std::clamp(theta_since_ign / burn_dur, 0.0f, 1.0f);
            const float wiebe = 1.0f - std::exp(-5.0f * x * x * x);

            constexpr float afr = 13.4f; // race power enrichment
            constexpr float lhv = 44.0e6f;
            const float eta_otto_scale = std::clamp(0.86f + (cr - 10.2f) * 0.042f, 0.76f, 1.04f);
            const float eta_comb = 0.74f * eta_otto_scale;
            const float q_total = (std::max(m_trapped, 1e-6f) / afr) * lhv * eta_comb * cycle_var;
            const float q_target = q_total * wiebe;
            if (q_target > comb_heat_added) {
                u_cyl += (q_target - comb_heat_added);
                comb_heat_added = q_target;
            }
        }

        // Throttled intake plenum with realistic high-RPM closed-throttle vacuum (0.22-0.30 bar decel -> 1.00 bar WOT)
        const float thr = std::clamp(eff_throttle, 0.0f, 1.0f);
        const float s_thr = std::sqrt(thr);
        const float thr_pow075 = s_thr * std::sqrt(s_thr);
        const float vacuum_floor = (current_rpm > 1400.0f)
            ? 0.22f
            : (0.22f + 0.06f * (1.0f - std::clamp((current_rpm - 900.0f) / 500.0f, 0.0f, 1.0f)));
        const float p_man_target = P_AMB * (vacuum_floor + (1.0f - vacuum_floor) * thr_pow075);
        p_man += (dt / 0.020f) * (p_man_target - p_man);

        const float in_lift = intake_lift_m(crank_deg, spec);
        if (in_lift > 0.00002f) {
            constexpr float cd_in = 0.94f;
            const float a_piston = std::numbers::pi_v<float> * (spec.bore_m * 0.5f) * (spec.bore_m * 0.5f);
            const float a_in = std::min(cd_in * std::numbers::pi_v<float> * spec.d_intake_valve * in_lift, a_piston * 0.55f);
            constexpr float r_crit = 0.52828178f;
            constexpr float inv_gamma_exp = -(GAMMA - 1.0f) / GAMMA;
            constexpr float t_plenum = 305.0f;
            const float p_c = pressure_pa(spec, cr);
            const float t_c = temperature_k();

            if (p_man > p_c) {
                const float pr = std::clamp(p_c / p_man, r_crit, 1.0f);
                const float m2 = (2.0f / (GAMMA - 1.0f)) * (std::exp(inv_gamma_exp * std::log(pr)) - 1.0f);
                const float m = std::sqrt(std::max(m2, 0.0f));
                const float t_t = t_plenum / (1.0f + 0.5f * (GAMMA - 1.0f) * m * m);
                const float rho_t = (p_man * pr) / (R_AIR * t_t);
                const float u_t = m * std::sqrt(GAMMA * R_AIR * t_t);
                const float mdot = rho_t * u_t * a_in;
                const float hdot = mdot * (CP_AIR * t_t + 0.5f * u_t * u_t);
                m_cyl += mdot * dt;
                u_cyl += hdot * dt;
            } else if (p_c > p_man) {
                const float pr = std::clamp(p_man / p_c, r_crit, 1.0f);
                const float m2 = (2.0f / (GAMMA - 1.0f)) * (std::exp(inv_gamma_exp * std::log(pr)) - 1.0f);
                const float m = std::sqrt(std::max(m2, 0.0f));
                const float t_t = t_c / (1.0f + 0.5f * (GAMMA - 1.0f) * m * m);
                const float rho_t = (p_c * pr) / (R_AIR * t_t);
                const float u_t = m * std::sqrt(GAMMA * R_AIR * t_t);
                const float mdot = rho_t * u_t * a_in;
                const float hdot = mdot * (CP_AIR * t_t + 0.5f * u_t * u_t);
                const float m_min = (25000.0f * v_new) / (R_AIR * std::max(t_c, 200.0f));
                const float dm = std::min(mdot * dt, std::max(m_cyl - m_min, 0.0f));
                m_cyl -= dm;
                u_cyl = std::max(u_cyl - hdot * dt, m_cyl * CV_AIR * 200.0f);
            }
        }

        last_exh_lift_m = exhaust_lift_m(crank_deg, spec, lift_exp);
    }

    void apply_valve_exchange(float mdot_valve_kgs, float hdot_valve_w, float dt, float vol) noexcept {
        if (std::isfinite(mdot_valve_kgs) && std::isfinite(hdot_valve_w)) {
            const float t_c = temperature_k();
            const float m_min = (25000.0f * vol) / (R_AIR * std::max(t_c, 200.0f));
            const float max_extract = std::max(m_cyl - m_min, 0.0f);
            const float dm = std::clamp(mdot_valve_kgs * dt, -0.008f, max_extract);
            m_cyl -= dm;
            u_cyl = std::max(u_cyl - hdot_valve_w * dt, m_cyl * CV_AIR * 200.0f);
        }
        if (!std::isfinite(m_cyl) || !std::isfinite(u_cyl)) {
            reset_to_ambient(crank_deg, HARLEY_SPEC);
        }
    }

    [[nodiscard]] static float volume_at_deg(float deg, const EngineSpec& spec = HARLEY_SPEC, float cr_override = -1.0f) noexcept {
        const float cr = std::clamp((cr_override > 1.5f) ? cr_override : spec.comp_ratio, 6.0f, 16.0f);
        const float a_piston = std::numbers::pi_v<float> * (spec.bore_m * 0.5f) * (spec.bore_m * 0.5f);
        const float v_disp = a_piston * spec.stroke_m;
        const float v_clear = v_disp / (cr - 1.0f);
        const float crank_r = spec.stroke_m * 0.5f;
        const float rad = deg * (std::numbers::pi_v<float> / 180.0f);
        const float s = std::sin(rad);
        const float c = std::cos(rad);
        const float x = crank_r * (1.0f - c) + spec.rod_m - std::sqrt(std::max(spec.rod_m * spec.rod_m - crank_r * crank_r * s * s, 1e-6f));
        return v_clear + a_piston * x;
    }
};

/// 45-deg V-Twin (1,340 cc) + 90-deg Cross-Plane V8 (5.7L / 350 ci) Fluid Bench.
class EngineSim {
public:
    ExhaustMode exhaust_mode{ExhaustMode::STAGGERED_DUALS};
    CrankCadence cadence{CrankCadence::HARLEY_45};
    float rpm{900.0f};
    float throttle{0.032f};
    float compression_ratio{HARLEY_SPEC.comp_ratio};
    bool engine_mode{true};
    bool ignition_on{true};
    bool starter_engaged{false};

    // Manual transmission / clutch / vehicle (0 = neutral; clutch 0.0 disengaged .. 1.0 locked)
    int gear{0};
    float clutch_target{1.0f};
    float clutch{1.0f};
    float veh_speed_mps{0.0f};

    CylinderUnit front{};
    CylinderUnit rear{};
    std::array<CylinderUnit, 4> v8_l{};
    std::array<CylinderUnit, 4> v8_r{};

    GasPipe<NUM_CELLS> pipe_f{};
    GasPipe<NUM_CELLS> pipe_r{};

    EngineSim() noexcept {
        reset();
    }

    void reset_pipes_only() noexcept {
        if (cadence == CrankCadence::CROSSPLANE_V8) {
            pipe_f.configure(1.85f, 0.0700f, V8_350_SPEC.d_exhaust_valve, 300.0f, 1450.0f, 0.58f);
            pipe_r.configure(1.92f, 0.0700f, V8_350_SPEC.d_exhaust_valve, 300.0f, 1450.0f, 0.58f);
        } else {
            pipe_f.configure(0.86f, 0.0570f, HARLEY_SPEC.d_exhaust_valve, 300.0f, 1450.0f, 0.62f);
            pipe_r.configure(1.08f, 0.0570f, HARLEY_SPEC.d_exhaust_valve, 300.0f, 1450.0f, 0.62f);
        }
    }

    void reset_v8_banks() noexcept {
        // Chevy 1-8-4-3-6-5-7-2 cross-plane firing order:
        // Left bank (1, 3, 5, 7): 0, 270, 450, 540 deg
        // Right bank (8, 4, 6, 2): 90, 180, 360, 630 deg
        constexpr std::array<float, 4> l_offsets{0.0f, 270.0f, 450.0f, 540.0f};
        constexpr std::array<float, 4> r_offsets{90.0f, 180.0f, 360.0f, 630.0f};
        for (int i = 0; i < 4; ++i) {
            v8_l[i].reset_to_ambient(std::fmod(V8_350_SPEC.evo_deg + l_offsets[i], 720.0f), V8_350_SPEC, compression_ratio);
            v8_r[i].reset_to_ambient(std::fmod(V8_350_SPEC.evo_deg + r_offsets[i], 720.0f), V8_350_SPEC, compression_ratio);
        }
        if (cadence == CrankCadence::CROSSPLANE_V8) {
            front = v8_l[0];
            rear = v8_r[0];
        }
    }

    [[nodiscard]] float vehicle_mph() const noexcept {
        return veh_speed_mps * 2.23694f;
    }

    void set_stopped() noexcept {
        reset();
        rpm = 0.0f;
        omega_ = 0.0f;
        ignition_on = false;
        starter_engaged = false;
    }

    void reset() noexcept {
        veh_speed_mps = 0.0f;
        locked_ = false;
        prev_gear_ = gear;
        rev_limiter_cut_ = false;
        rpm = 950.0f;
        omega_ = rpm * (2.0f * std::numbers::pi_v<float> / 60.0f);
        throttle = (cadence == CrankCadence::CROSSPLANE_V8) ? V8_350_SPEC.idle_stop_throttle : HARLEY_SPEC.idle_stop_throttle;
        front.reset_to_ambient(HARLEY_SPEC.evo_deg, HARLEY_SPEC, compression_ratio);
        const float offset_deg = (cadence == CrankCadence::HARLEY_45) ? 405.0f
            : ((cadence == CrankCadence::VTWIN_90) ? 450.0f : 360.0f);
        rear.reset_to_ambient(std::fmod(HARLEY_SPEC.evo_deg + offset_deg, 720.0f), HARLEY_SPEC, compression_ratio);
        reset_v8_banks();
        reset_pipes_only();
        single_puff_active_ = false;
        blowdown_env_ = 0.0f;
        prev_q_port_ = 0.0f;
        q_lp_35_ = 0.0f;
        prev_q_f_ = prev_q_r_ = q_lp_f_ = q_lp_r_ = dq_lp_f_ = dq_lp_r_ = q_p1_f_ = q_p2_f_ = q_p1_r_ = q_p2_r_ = 0.0f;
        ka_35_.reset();
        ka_f_.reset();
        ka_r_.reset();
        shear_f_.reset();
        shear_r_.reset();
        steel_f_.reset();
        steel_r_.reset();
        prev_p_int_f_ = prev_p_int_r_ = P_AMB;
        prev_lift_f_ = prev_lift_r_ = 0.0f;
        jet_bp_lp_ = 0.0f;
        jet_bp_hp_ = 0.0f;
        jet_rng_ = 0x9E3779B9u;
    }

    void set_cadence(CrankCadence next_cadence) noexcept {
        if (next_cadence == cadence) {
            return;
        }
        cadence = next_cadence;
        if (cadence == CrankCadence::CROSSPLANE_V8) {
            reset_v8_banks();
        } else {
            front.reset_to_ambient(HARLEY_SPEC.evo_deg, HARLEY_SPEC, compression_ratio);
            const float offset_deg = (cadence == CrankCadence::HARLEY_45) ? 405.0f
                : ((cadence == CrankCadence::VTWIN_90) ? 450.0f : 360.0f);
            rear.reset_to_ambient(std::fmod(HARLEY_SPEC.evo_deg + offset_deg, 720.0f), HARLEY_SPEC, compression_ratio);
            if (cadence == CrankCadence::SINGLE_CYL) {
                pipe_r.reset();
            }
        }
        blowdown_env_ = 0.0f;
    }

    void trigger_single_puff() noexcept {
        single_puff_active_ = true;
        puff_remaining_s_ = 0.0065f;
        front.charge_blowdown(compression_ratio);
    }

    [[nodiscard]] bool is_puff_active() const noexcept {
        return single_puff_active_ || engine_mode;
    }

    [[nodiscard]] float step_coupled(float dt) noexcept {
        const auto [rf, rr] = step_coupled_stereo(dt);
        return rf + rr;
    }

    [[nodiscard]] std::pair<float, float> step_coupled_stereo(float dt) noexcept {
        if (!engine_mode) {
            float valve_lift = 0.0f;
            if (single_puff_active_) {
                const float progress = std::clamp(1.0f - (puff_remaining_s_ / 0.0065f), 0.0f, 1.0f);
                const float s = std::sin(std::numbers::pi_v<float> * progress);
                valve_lift = HARLEY_SPEC.max_lift_m * s * s;
                puff_remaining_s_ = std::max(puff_remaining_s_ - dt, 0.0f);
                if (puff_remaining_s_ <= 0.0f) {
                    single_puff_active_ = false;
                }
            }
            front.last_exh_lift_m = valve_lift;
            const auto ex = pipe_f.step_segment(dt, BoundaryType::VALVE, front.pressure_pa(HARLEY_SPEC, compression_ratio), front.temperature_k(), valve_lift, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
            front.apply_valve_exchange(ex.mdot_left_in, ex.hdot_left_in, dt, CylinderUnit::volume_at_deg(front.crank_deg, HARLEY_SPEC, compression_ratio));

            const float a_hp = dt / (dt + 1.0f / (2.0f * std::numbers::pi_v<float> * 35.0f));
            q_lp_35_ += a_hp * (ex.radiated_pa - q_lp_35_);
            const float rad_35 = ka_35_.process(ex.radiated_pa - q_lp_35_, dt);
            const float dp_int = std::max(0.0f, pipe_f.cells[2].p - prev_p_int_f_);
            prev_p_int_f_ = pipe_f.cells[2].p;
            const float v_close = (prev_lift_f_ > 0.0f && valve_lift <= 0.0f) ? 3500.0f : 0.0f;
            prev_lift_f_ = valve_lift;
            const float shear = shear_f_.process(pipe_f.cells[NUM_CELLS - 1], dt, jet_rng_);
            const float steel = steel_f_.process(dp_int + v_close);
            return {rad_35 + shear + steel, 0.0f};
        }

        const bool is_v8 = (cadence == CrankCadence::CROSSPLANE_V8);
        const bool is_single = (cadence == CrankCadence::SINGLE_CYL);
        const EngineSpec& spec = is_v8 ? V8_350_SPEC : HARLEY_SPEC;
        const float eff_throttle = std::clamp(std::max(throttle, spec.idle_stop_throttle), 0.0f, 1.0f);

        float tau_gas = 0.0f;
        if (is_v8) {
            for (int i = 0; i < 4; ++i) {
                tau_gas += v8_l[i].instantaneous_torque_nm(spec, compression_ratio) + v8_r[i].instantaneous_torque_nm(spec, compression_ratio);
            }
        } else if (is_single) {
            tau_gas = front.instantaneous_torque_nm(spec, compression_ratio);
        } else {
            tau_gas = front.instantaneous_torque_nm(spec, compression_ratio) + rear.instantaneous_torque_nm(spec, compression_ratio);
        }

        // Overrun pump drag fades in/out smoothly (no step at the idle-catch RPM) so decel lands on idle without torque lurch
        const float drag_t = std::clamp((rpm - 1000.0f) / 250.0f, 0.0f, 1.0f);
        const float drag_gate = (throttle < 0.05f) ? drag_t * drag_t * (3.0f - 2.0f * drag_t) : 0.0f;
        const float pump_drag = drag_gate * 0.3f * ((is_v8 ? 38.0f : 8.0f) + (is_v8 ? 0.14f : 0.035f) * omega_);
        float tau_friction = is_v8
            ? (160.0f + 0.08f * omega_ + 0.00010f * omega_ * omega_ + pump_drag)
            : (29.0f + 0.045f * omega_ + 0.000045f * omega_ * omega_ + pump_drag);
        if (is_single) {
            tau_friction *= 0.52f;
        }
        // ---- Manual gearbox / progressive clutch / road load ----
        const DrivelineSpec& dl = is_v8 ? V8_DRIVE : HARLEY_DRIVE;
        clutch += (std::clamp(clutch_target, 0.0f, 1.0f) - clutch) * (dt / (dt + 0.040f));
        const int g = std::clamp(gear, 0, dl.num_gears);
        if (g != prev_gear_) {
            locked_ = false;
            prev_gear_ = g;
        }
        const float v = veh_speed_mps;
        const float f_road = 0.015f * dl.mass_kg * 9.81f * std::tanh(v / 0.5f) + 0.5f * 1.2f * dl.cda_m2 * v * std::abs(v);
        // Catch-only idle air controller (only active when ignition is on and running)
        if (ignition_on && rpm >= 300.0f) {
            const float idle_target = is_v8 ? 740.0f : 900.0f;
            const float kp = is_v8 ? 0.22f : 0.10f;
            const float tau_max = is_v8 ? 65.0f : 25.0f;
            const float closed = std::clamp((0.06f - throttle) / 0.03f, 0.0f, 1.0f);
            const float deficit = std::max(idle_target - rpm, 0.0f);
            tau_friction -= closed * std::min(kp * deficit, tau_max);
            const float rev_limit = 7750.0f;
            const float over_t = std::clamp((rpm - (rev_limit - 250.0f)) / 250.0f, 0.0f, 1.0f);
            tau_friction += (over_t * over_t) * (is_v8 ? 220.0f : 60.0f) + std::max(rpm - rev_limit, 0.0f) * (is_v8 ? 0.8f : 0.2f);
        }
        // Smoothly taper friction to zero at 0 rad/s and apply geared 12V starter motor torque (~240 Nm stall at crank)
        tau_friction *= std::tanh(omega_ / 4.0f);
        const float tau_starter = starter_engaged ? (240.0f * std::clamp(1.0f - omega_ / 28.0f, 0.0f, 1.0f)) : 0.0f;
        constexpr float rev_cut_hi = 7500.0f;
        constexpr float rev_cut_lo = 7320.0f;
        if (rpm >= rev_cut_hi) {
            rev_limiter_cut_ = true;
        } else if (rpm <= rev_cut_lo) {
            rev_limiter_cut_ = false;
        }
        if (std::isfinite(tau_gas) && std::isfinite(tau_friction)) {
            if (g == 0) {
                locked_ = false;
                omega_ = std::max(omega_ + ((tau_gas + tau_starter - tau_friction) / spec.j_flywheel) * dt, 0.0f);
                veh_speed_mps = std::max(v - (f_road / dl.mass_kg) * dt, 0.0f);
            } else {
                const float g_total = dl.ratios[g - 1] * dl.primary * dl.final_drive;
                const float omega_in = (v / dl.wheel_r_m) * g_total;
                const float slip = omega_ - omega_in;
                if (locked_ && clutch < 0.99f) {
                    locked_ = false;
                } else if (!locked_ && clutch > 0.995f && std::abs(slip) < 8.0f) {
                    locked_ = true;
                }
                if (locked_) {
                    // Rigid drivetrain: I_total = I_fly + m r^2 / G^2
                    const float i_total = spec.j_flywheel + dl.mass_kg * dl.wheel_r_m * dl.wheel_r_m / (g_total * g_total);
                    const float tau_road = f_road * dl.wheel_r_m / g_total;
                    omega_ = std::max(omega_ + ((tau_gas + tau_starter - tau_friction - tau_road) / i_total) * dt, 0.0f);
                    veh_speed_mps = std::max(omega_ * dl.wheel_r_m / g_total, 0.0f);
                } else {
                    // Progressive slip: torque capacity grows with clutch^2, smooth tanh slip characteristic
                    const float tau_clutch = dl.clutch_cap_nm * clutch * clutch * std::tanh(slip / 6.0f);
                    omega_ = std::max(omega_ + ((tau_gas + tau_starter - tau_friction - tau_clutch) / spec.j_flywheel) * dt, 0.0f);
                    veh_speed_mps = std::max(v + ((tau_clutch * g_total / dl.wheel_r_m - f_road) / dl.mass_kg) * dt, 0.0f);
                }
            }
        }
        rpm = omega_ * (60.0f / (2.0f * std::numbers::pi_v<float>));

        const float d_deg = (rpm * 360.0f / 60.0f) * dt;
        SegmentExchange ex_f{};
        SegmentExchange ex_r{};
        float bd_target = 0.0f;

        if (is_v8) {
            auto step_bank = [&](std::array<CylinderUnit, 4>& bank, GasPipe<NUM_CELLS>& pipe, SegmentExchange& ex_out) noexcept {
                float sum_lift = 0.0f;
                float weighted_p = 0.0f;
                float weighted_t = 0.0f;
                for (auto& cyl : bank) {
                    cyl.step_thermo(d_deg, dt, eff_throttle, rpm, rng_state_, spec, compression_ratio, 1.28f, rev_limiter_cut_);
                    if (cyl.last_exh_lift_m > 0.0f) {
                        const float l = cyl.last_exh_lift_m;
                        sum_lift += l;
                        weighted_p += l * cyl.pressure_pa(spec, compression_ratio);
                        weighted_t += l * cyl.temperature_k();
                    }
                }
                const float eff_p = (sum_lift > 1e-6f) ? (weighted_p / sum_lift) : P_AMB;
                const float eff_t = (sum_lift > 1e-6f) ? (weighted_t / sum_lift) : T_AMB;
                const float eff_lift = std::min(sum_lift, spec.max_lift_m * 1.15f);
                ex_out = pipe.step_segment(dt, BoundaryType::VALVE, eff_p, eff_t, eff_lift, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
                if (sum_lift > 1e-6f) {
                    for (auto& cyl : bank) {
                        if (cyl.last_exh_lift_m > 0.0f) {
                            const float share = cyl.last_exh_lift_m / sum_lift;
                            cyl.apply_valve_exchange(ex_out.mdot_left_in * share, ex_out.hdot_left_in * share, dt, CylinderUnit::volume_at_deg(cyl.crank_deg, spec, compression_ratio));
                        }
                    }
                }
                const float pr = std::clamp((eff_p - P_AMB) / P_AMB, 0.0f, 6.0f);
                return std::max(ex_out.mdot_left_in, 0.0f) * pr;
            };
            bd_target = step_bank(v8_l, pipe_f, ex_f) + step_bank(v8_r, pipe_r, ex_r);
            front = v8_l[0];
            rear = v8_r[0];
        } else if (is_single) {
            const bool spark_off = !ignition_on || rev_limiter_cut_ || (rpm < 165.0f);
            front.step_thermo(d_deg, dt, eff_throttle, rpm, rng_state_, spec, compression_ratio, 1.5f, spark_off);
            ex_f = pipe_f.step_segment(dt, BoundaryType::VALVE, front.pressure_pa(spec, compression_ratio), front.temperature_k(), front.last_exh_lift_m, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
            front.apply_valve_exchange(ex_f.mdot_left_in, ex_f.hdot_left_in, dt, CylinderUnit::volume_at_deg(front.crank_deg, spec, compression_ratio));
            rear.last_exh_lift_m = 0.0f;
        } else {
            const bool spark_off = !ignition_on || rev_limiter_cut_ || (rpm < 165.0f);
            front.step_thermo(d_deg, dt, eff_throttle, rpm, rng_state_, spec, compression_ratio, 1.5f, spark_off);
            rear.step_thermo(d_deg, dt, eff_throttle, rpm, rng_state_, spec, compression_ratio, 1.5f, spark_off);
            ex_f = pipe_f.step_segment(dt, BoundaryType::VALVE, front.pressure_pa(spec, compression_ratio), front.temperature_k(), front.last_exh_lift_m, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
            ex_r = pipe_r.step_segment(dt, BoundaryType::VALVE, rear.pressure_pa(spec, compression_ratio), rear.temperature_k(), rear.last_exh_lift_m, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
            front.apply_valve_exchange(ex_f.mdot_left_in, ex_f.hdot_left_in, dt, CylinderUnit::volume_at_deg(front.crank_deg, spec, compression_ratio));
            rear.apply_valve_exchange(ex_r.mdot_left_in, ex_r.hdot_left_in, dt, CylinderUnit::volume_at_deg(rear.crank_deg, spec, compression_ratio));
        }

        // 100% pure DC-blocked (35 Hz) outgoing Riemann pressure p_out_ac + ka tilt + Lighthill exit-lip shear + 16-mode steel ring
        const float a_hp = dt / (dt + 1.0f / (2.0f * std::numbers::pi_v<float> * 35.0f));
        q_lp_f_ += a_hp * (ex_f.radiated_pa - q_lp_f_);
        q_lp_r_ += a_hp * (ex_r.radiated_pa - q_lp_r_);
        const float dp_int_f = std::max(0.0f, pipe_f.cells[2].p - prev_p_int_f_);
        const float dp_int_r = std::max(0.0f, pipe_r.cells[2].p - prev_p_int_r_);
        prev_p_int_f_ = pipe_f.cells[2].p;
        prev_p_int_r_ = pipe_r.cells[2].p;
        const float lift_now_f = is_v8 ? v8_l[0].last_exh_lift_m : front.last_exh_lift_m;
        const float lift_now_r = is_v8 ? v8_r[0].last_exh_lift_m : rear.last_exh_lift_m;
        const float v_close_f = (prev_lift_f_ > 0.0f && lift_now_f <= 0.0f) ? 3500.0f : 0.0f;
        const float v_close_r = (prev_lift_r_ > 0.0f && lift_now_r <= 0.0f) ? 3500.0f : 0.0f;
        prev_lift_f_ = lift_now_f;
        prev_lift_r_ = lift_now_r;
        const float shear_f = shear_f_.process(pipe_f.cells[NUM_CELLS - 1], dt, jet_rng_);
        const float shear_r = shear_r_.process(pipe_r.cells[NUM_CELLS - 1], dt, jet_rng_);
        const float steel_f = steel_f_.process(dp_int_f + v_close_f);
        const float steel_r = steel_r_.process(dp_int_r + v_close_r);
        return {
            ka_f_.process(ex_f.radiated_pa - q_lp_f_, dt) + shear_f + steel_f,
            ka_r_.process(ex_r.radiated_pa - q_lp_r_, dt) + shear_r + steel_r
        };
    }

    void fill_ui_cells(std::array<Cell, NUM_CELLS>& out_f, std::array<Cell, NUM_CELLS>& out_r) const noexcept {
        out_f = pipe_f.cells;
        out_r = pipe_r.cells;
    }

private:
    bool locked_{false};
    int prev_gear_{0};
    bool rev_limiter_cut_{false};
    float omega_{900.0f * (2.0f * std::numbers::pi_v<float> / 60.0f)};
    bool single_puff_active_{false};
    float puff_remaining_s_{0.0f};
    std::uint32_t rng_state_{0x6C078965u};
    std::uint32_t jet_rng_{0x9E3779B9u};
    float blowdown_env_{0.0f};
    float prev_q_port_{0.0f};
    float q_lp_35_{0.0f};
    float prev_q_f_{0.0f};
    float prev_q_r_{0.0f};
    float q_lp_f_{0.0f};
    float q_lp_r_{0.0f};
    float dq_lp_f_{0.0f};
    float dq_lp_r_{0.0f};
    float q_p1_f_{0.0f}; float q_p2_f_{0.0f}; float q_p1_r_{0.0f}; float q_p2_r_{0.0f};
    struct KaRadiationTilt {
        float x1{0.0f};
        float y1{0.0f};
        float lp{0.0f};
        void reset() noexcept { x1 = y1 = lp = 0.0f; }
        [[nodiscard]] float process(float x, float dt) noexcept {
            // 1st-order lead-lag (+9 dB above 380 Hz) cascaded with 4,800 Hz tip-radiation LPF
            constexpr float f_z = 380.0f;
            constexpr float f_p = 1070.9855f; // 380 * 10^(9/20)
            const float kz = std::tan(std::numbers::pi_v<float> * f_z * dt);
            const float kp = std::tan(std::numbers::pi_v<float> * f_p * dt);
            const float inv_kz = 1.0f / std::max(kz, 1e-5f);
            const float inv_kp = 1.0f / std::max(kp, 1e-5f);
            const float a0 = 1.0f + inv_kp;
            const float a1 = 1.0f - inv_kp;
            const float b0 = 1.0f + inv_kz;
            const float b1 = 1.0f - inv_kz;
            const float y = (b0 * x + b1 * x1 - a1 * y1) / a0;
            x1 = x;
            y1 = y;
            const float a_lp = dt / (dt + 1.0f / (2.0f * std::numbers::pi_v<float> * 4800.0f));
            lp += a_lp * (y - lp);
            return std::isfinite(lp) ? lp : 0.0f;
        }
    };
    struct ExitVortexShear {
        float hp_lp{0.0f};
        float lp{0.0f};
        void reset() noexcept { hp_lp = lp = 0.0f; }
        [[nodiscard]] float process(const Cell& exit_c, float dt, std::uint32_t& rng) noexcept {
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            const float n = static_cast<float>(static_cast<std::int32_t>(rng)) * (1.0f / 2147483648.0f);
            const float a_hp = dt / (dt + 1.0f / (2.0f * std::numbers::pi_v<float> * 900.0f));
            const float a_lp = dt / (dt + 1.0f / (2.0f * std::numbers::pi_v<float> * 7500.0f));
            hp_lp += a_hp * (n - hp_lp);
            lp += a_lp * ((n - hp_lp) - lp);
            if (exit_c.u <= 8.0f) {
                return 0.0f;
            }
            const float c_exit = std::max(exit_c.sound_speed(), 200.0f);
            const float m_exit = std::min(std::abs(exit_c.u) / c_exit, 1.5f);
            const float mom_flux = exit_c.rho * exit_c.u * exit_c.u;
            const float amp = std::min(6.0f * mom_flux * (m_exit * m_exit * m_exit), 9500.0f);
            return std::isfinite(lp) ? (amp * lp) : 0.0f;
        }
    };

    struct SteelModalBank {
        static constexpr int NUM_MODES = 16;
        std::array<float, NUM_MODES> a1{};
        std::array<float, NUM_MODES> a2{};
        std::array<float, NUM_MODES> g{};
        std::array<float, NUM_MODES> y1{};
        std::array<float, NUM_MODES> y2{};
        SteelModalBank() noexcept {
            constexpr std::array<float, NUM_MODES> freqs{
                950.0f, 1120.0f, 1290.0f, 1480.0f, 1670.0f, 1890.0f, 2110.0f, 2360.0f,
                2610.0f, 2890.0f, 3180.0f, 3490.0f, 3810.0f, 4140.0f, 4470.0f, 4800.0f
            };
            constexpr float fs = 48000.0f;
            for (int i = 0; i < NUM_MODES; ++i) {
                const float f = freqs[i];
                const float q = 65.0f - 30.0f * (static_cast<float>(i) / static_cast<float>(NUM_MODES - 1));
                const float r = std::exp(-std::numbers::pi_v<float> * f / (q * fs));
                a1[i] = 2.0f * r * std::cos(2.0f * std::numbers::pi_v<float> * f / fs);
                a2[i] = -r * r;
                g[i] = 0.0028f * (1.0f - r);
            }
        }
        void reset() noexcept {
            y1.fill(0.0f);
            y2.fill(0.0f);
        }
        [[nodiscard]] float process(float excit) noexcept {
            const float x = std::min(excit, 18000.0f);
            float sum = 0.0f;
            for (int i = 0; i < NUM_MODES; ++i) {
                const float y = g[i] * x + a1[i] * y1[i] + a2[i] * y2[i];
                y2[i] = y1[i];
                y1[i] = y;
                sum += y;
            }
            return std::isfinite(sum) ? sum : 0.0f;
        }
    };

    KaRadiationTilt ka_35_{};
    KaRadiationTilt ka_f_{};
    KaRadiationTilt ka_r_{};
    ExitVortexShear shear_f_{};
    ExitVortexShear shear_r_{};
    SteelModalBank steel_f_{};
    SteelModalBank steel_r_{};
    float prev_p_int_f_{P_AMB};
    float prev_p_int_r_{P_AMB};
    float prev_lift_f_{0.0f};
    float prev_lift_r_{0.0f};
    float jet_bp_lp_{0.0f};
    float jet_bp_hp_{0.0f};
};

} // namespace vaile
