#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <utility>

namespace vaile {

inline constexpr std::size_t NUM_CELLS = 64;
inline constexpr float PIPE_LENGTH = 0.95f;
inline constexpr float DX = PIPE_LENGTH / static_cast<float>(NUM_CELLS);

inline constexpr float GAMMA = 1.4f;
inline constexpr float R_AIR = 287.058f; // J/(kg*K)
inline constexpr float CP_AIR = GAMMA * R_AIR / (GAMMA - 1.0f);
inline constexpr float CV_AIR = R_AIR / (GAMMA - 1.0f);
inline constexpr float P_AMB = 101325.0f; // Pa
inline constexpr float T_AMB = 293.15f;   // K
inline constexpr float RHO_AMB = P_AMB / (R_AIR * T_AMB);
inline constexpr float DT_PHYSICS = 1.0f / 48000.0f; // 48 kHz (1:1 audio rate, 32-cell RK2 < 3 ms)

inline constexpr float D_VALVE = 0.0500f; // 50.0 mm race exhaust valve
inline constexpr float D_PIPE = 0.0570f;  // 57.0 mm (2.25") default
inline constexpr float DARCY_F = 0.018f;
inline constexpr float H_CONV = 55.0f;  // W/(m^2*K), standard convective heat transfer
inline constexpr float T_WALL = 300.0f; // K (ambient passive wall; never heats cold air)
inline constexpr float MU_EFF = 0.0015f;  // Pa*s (nonlinear shock steepening, straight-pipe rasp)
inline constexpr float PR_AIR = 0.71f;

struct Cell {
    float rho; // Density (kg/m^3)
    float u;   // Flow velocity (m/s)
    float p;   // Static pressure (Pa)
    float t;   // Temperature (K)

    static constexpr Cell ambient() noexcept {
        return Cell{RHO_AMB, 0.0f, P_AMB, T_AMB};
    }

    static Cell from_pt(float p, float t, float u) noexcept {
        const float p_clamped = std::clamp(p, 20000.0f, 900000.0f);
        const float t_clamped = std::clamp(t, 200.0f, 2200.0f);
        const float rho = std::max(p_clamped / (R_AIR * t_clamped), 0.08f);
        return Cell{rho, std::clamp(u, -280.0f, 420.0f), p_clamped, t_clamped};
    }

    [[nodiscard]] std::array<float, 3> to_conserved() const noexcept {
        const float e_total = p / ((GAMMA - 1.0f) * rho) + 0.5f * u * u;
        return {rho, rho * u, rho * e_total};
    }

    [[nodiscard]] std::array<float, 3> euler_flux() const noexcept {
        const auto u_vec = to_conserved();
        return {
            rho * u,
            rho * u * u + p,
            u * (u_vec[2] + p),
        };
    }

    [[nodiscard]] float sound_speed() const noexcept {
        return std::sqrt(GAMMA * R_AIR * t);
    }
};

enum class BoundaryType : int {
    VALVE = 0,
    JUNCTION = 1,
    OPEN_END_ANGE = 2,
    INTAKE_PORT = 3,
};

struct SegmentExchange {
    float radiated_pa{0.0f};
    float mdot_left_in{0.0f};
    float hdot_left_in{0.0f};
    float mdot_right_out{0.0f};
    float hdot_right_out{0.0f};
};

struct JunctionBranch {
    const Cell* cell;
    float area_m2;
    float dir; // +1.0 if pipe right face enters junction, -1.0 if pipe left face leaves junction
};

struct JunctionState {
    float pressure_Pa{P_AMB};
    float temperature_K{T_AMB};
};

/// Riemann-invariant constant-pressure merge junction (enforces sum(rho_i * u_i * A_i) = 0).
[[nodiscard]] inline JunctionState solve_riemann_junction(
    const JunctionBranch* branches,
    std::size_t count
) noexcept {
    float sum_y = 0.0f;
    float sum_yp_zu = 0.0f;
    float sum_w_inflow = 0.0f;
    float sum_t_inflow = 0.0f;
    float sum_yt = 0.0f;

    for (std::size_t i = 0; i < count; ++i) {
        const Cell& c = *branches[i].cell;
        const float a = branches[i].area_m2;
        const float sound_c = c.sound_speed();
        const float z = std::max(c.rho * sound_c, 25.0f);
        const float y = a / z;
        const float u_in = branches[i].dir * c.u;

        sum_y += y;
        sum_yp_zu += y * (c.p + z * u_in);
        sum_yt += y * c.t;
        if (u_in > 0.5f) {
            const float w = a * c.rho * u_in;
            sum_w_inflow += w;
            sum_t_inflow += w * c.t;
        }
    }

    if (sum_y <= 1e-12f) {
        return JunctionState{P_AMB, T_AMB};
    }

    const float p_j = std::clamp(sum_yp_zu / sum_y, 25000.0f, 900000.0f);
    const float t_j = (sum_w_inflow > 1e-6f)
        ? std::clamp(sum_t_inflow / sum_w_inflow, 200.0f, 2200.0f)
        : std::clamp(sum_yt / sum_y, 200.0f, 2200.0f);
    return JunctionState{p_j, t_j};
}

[[nodiscard]] inline float van_albada_slope(float dl, float dr) noexcept {
    if (dl * dr <= 0.0f) {
        return 0.0f;
    }
    return (2.0f * dl * dr) / (dl + dr);
}

[[nodiscard]] inline std::array<float, 3> hll_flux(const Cell& left, const Cell& right) noexcept {
    const float a_l = left.sound_speed();
    const float a_r = right.sound_speed();
    const float s_l = std::min(left.u - a_l, right.u - a_r);
    const float s_r = std::max(left.u + a_l, right.u + a_r);

    const auto f_l = left.euler_flux();
    if (s_l >= 0.0f) {
        return f_l;
    }
    const auto f_r = right.euler_flux();
    if (s_r <= 0.0f) {
        return f_r;
    }

    const auto u_l = left.to_conserved();
    const auto u_r = right.to_conserved();
    const float inv_ds = 1.0f / std::max(s_r - s_l, 1e-6f);
    return {
        (s_r * f_l[0] - s_l * f_r[0] + s_l * s_r * (u_r[0] - u_l[0])) * inv_ds,
        (s_r * f_l[1] - s_l * f_r[1] + s_l * s_r * (u_r[1] - u_l[1])) * inv_ds,
        (s_r * f_l[2] - s_l * f_r[2] + s_l * s_r * (u_r[2] - u_l[2])) * inv_ds,
    };
}

template <std::size_t N = NUM_CELLS>
class GasPipe {
public:
    std::array<Cell, N> cells{};
    float pipe_length{PIPE_LENGTH};
    float dx{PIPE_LENGTH / static_cast<float>(N)};
    float d_pipe{D_PIPE};
    float a_pipe{std::numbers::pi_v<float> * (D_PIPE * 0.5f) * (D_PIPE * 0.5f)};
    float d_valve{D_VALVE};
    float t_wall{T_WALL};
    float cd_valve{0.78f};
    float refl_hz{760.0f};
    float refl_k{0.23f};

    GasPipe() noexcept {
        reset();
    }

    void reset() noexcept {
        cells.fill(Cell::ambient());
        dp_lp_refl_ = 0.0f;
        prev_tail_u_ = 0.0f;
        rad_prev1_ = rad_prev2_ = 0.0f; mdot_prev1_ = mdot_prev2_ = 0.0f;
    }

    void configure(float length_m, float pipe_diam_m, float valve_diam_m = D_VALVE, float wall_temp_k = T_WALL, float open_refl_hz = 760.0f, float open_refl_k = 0.23f) noexcept {
        pipe_length = length_m;
        dx = length_m / static_cast<float>(N);
        d_pipe = pipe_diam_m;
        a_pipe = std::numbers::pi_v<float> * (pipe_diam_m * 0.5f) * (pipe_diam_m * 0.5f);
        d_valve = valve_diam_m;
        t_wall = wall_temp_k;
        refl_hz = open_refl_hz;
        refl_k = open_refl_k;
        reset();
    }

    [[nodiscard]] float total_mass_per_area() const noexcept {
        float sum = 0.0f;
        for (const auto& c : cells) {
            sum += c.rho * dx;
        }
        return sum;
    }

    SegmentExchange step_segment(
        float dt,
        BoundaryType left_type,
        float left_p,
        float left_t,
        float left_valve_lift,
        BoundaryType right_type,
        float right_p,
        float right_t
    ) noexcept {
        float max_speed = 350.0f;
        for (const auto& c : cells) {
            max_speed = std::max(max_speed, std::abs(c.u) + c.sound_speed());
        }
        const int substeps = (max_speed * dt > 0.90f * dx) ? 2 : 1;
        const float sub_dt = dt / static_cast<float>(substeps);
        SegmentExchange acc{};
        for (int s = 0; s < substeps; ++s) {
            const auto sub = step_segment_single(sub_dt, left_type, left_p, left_t, left_valve_lift, right_type, right_p, right_t);
            acc.radiated_pa += sub.radiated_pa;
            acc.mdot_left_in += sub.mdot_left_in;
            acc.hdot_left_in += sub.hdot_left_in;
            acc.mdot_right_out += sub.mdot_right_out;
            acc.hdot_right_out += sub.hdot_right_out;
        }
        const float inv_s = 1.0f / static_cast<float>(substeps);
        acc.radiated_pa *= inv_s;
        acc.mdot_left_in *= inv_s;
        acc.hdot_left_in *= inv_s;
        acc.mdot_right_out *= inv_s;
        acc.hdot_right_out *= inv_s;
        return acc;
    }

private:
    SegmentExchange step_segment_single(
        float dt,
        BoundaryType left_type,
        float left_p,
        float left_t,
        float left_valve_lift,
        BoundaryType right_type,
        float right_p,
        float right_t
    ) noexcept {
        const RhsResult k1 = compute_rhs(cells, dp_lp_refl_, prev_tail_u_, dt, left_type, left_p, left_t, left_valve_lift, right_type, right_p, right_t);
        std::array<Cell, N> stage1{};
        for (std::size_t i = 0; i < N; ++i) {
            auto u1 = cells[i].to_conserved();
            for (std::size_t k = 0; k < 3; ++k) {
                u1[k] += dt * k1.rhs[i][k];
            }
            stage1[i] = conserved_to_cell(u1);
        }
        const RhsResult k2 = compute_rhs(stage1, k1.dp_lp_refl_next, stage1[N - 1].u, dt, left_type, left_p, left_t, left_valve_lift, right_type, right_p, right_t);
        for (std::size_t i = 0; i < N; ++i) {
            auto u_next = cells[i].to_conserved();
            for (std::size_t k = 0; k < 3; ++k) {
                u_next[k] += 0.5f * dt * (k1.rhs[i][k] + k2.rhs[i][k]);
            }
            cells[i] = conserved_to_cell(u_next);
        }
        dp_lp_refl_ = 0.5f * (k1.dp_lp_refl_next + k2.dp_lp_refl_next);
        prev_tail_u_ = cells[N - 1].u;
        const float rad_now = 0.5f * (k1.radiated_pa + k2.radiated_pa);
        const float rad_f = 0.20f * rad_prev2_ + 0.60f * rad_prev1_ + 0.20f * rad_now;
        rad_prev2_ = rad_prev1_;
        rad_prev1_ = rad_now;
        return SegmentExchange{
            rad_f,
            0.5f * (k1.mdot_left_in + k2.mdot_left_in),
            0.5f * (k1.hdot_left_in + k2.hdot_left_in),
            0.5f * (k1.mdot_right_out + k2.mdot_right_out),
            0.5f * (k1.hdot_right_out + k2.hdot_right_out)
        };
    }

public:
    std::pair<float, float> step_with_outflow_flux(
        float dt,
        float valve_lift = 0.0f,
        float p_port = P_AMB,
        float t_port = T_AMB
    ) noexcept {
        const auto ex = step_segment(dt, BoundaryType::VALVE, p_port, t_port, valve_lift, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
        return {ex.radiated_pa, ex.mdot_right_out / a_pipe};
    }

private:
    float rad_prev1_{0.0f};
    float rad_prev2_{0.0f};
    float mdot_prev1_{0.0f};
    float mdot_prev2_{0.0f};
    float dp_lp_refl_{0.0f};
    float prev_tail_u_{0.0f};

    struct RhsResult {
        std::array<std::array<float, 3>, N> rhs{};
        float radiated_pa{0.0f};
        float mdot_left_in{0.0f};
        float hdot_left_in{0.0f};
        float mdot_right_out{0.0f};
        float hdot_right_out{0.0f};
        float dp_lp_refl_next{0.0f};
    };

    [[nodiscard]] static Cell conserved_to_cell(const std::array<float, 3>& u_cons) noexcept {
        const float rho = std::isfinite(u_cons[0]) ? std::max(u_cons[0], 0.08f) : RHO_AMB;
        const float u_raw = std::isfinite(u_cons[1]) ? (u_cons[1] / rho) : 0.0f;
        const float e_int_pre = std::isfinite(u_cons[2]) ? std::max(u_cons[2] / rho - 0.5f * u_raw * u_raw, 1.0f) : (P_AMB / ((GAMMA - 1.0f) * rho));
        const float p = std::clamp((GAMMA - 1.0f) * rho * e_int_pre, 20000.0f, 900000.0f);
        const float t = std::clamp(p / (rho * R_AIR), 200.0f, 2200.0f);
        const float u = std::clamp(u_raw, -650.0f, 650.0f);
        return Cell{rho, u, p, t};
    }

    [[nodiscard]] RhsResult compute_rhs(
        const std::array<Cell, N>& state,
        float dp_lp_refl_in,
        float prev_tail_u_in,
        float dt,
        BoundaryType left_type,
        float left_p,
        float left_t,
        float left_valve_lift,
        BoundaryType right_type,
        float right_p,
        float right_t
    ) const noexcept {
        RhsResult res;
        res.dp_lp_refl_next = dp_lp_refl_in;
        std::array<std::array<float, 3>, N + 1> fluxes{};

        if (left_type == BoundaryType::VALVE) {
            const auto in = compute_valve_flow(state[0], left_valve_lift, left_p, left_t);
            fluxes[0] = in.flux;
            res.mdot_left_in = in.mdot_kgs;
            res.hdot_left_in = in.hdot_w;
        } else if (left_type == BoundaryType::INTAKE_PORT) {
            const float mdot_out = std::clamp(left_p, -0.5f, 0.5f);
            const float rho_f = state[0].rho;
            const float u_face = std::clamp(-mdot_out / std::max(rho_f * a_pipe, 1e-4f), -180.0f, 180.0f);
            const float e_f = CV_AIR * state[0].t + 0.5f * u_face * u_face;
            fluxes[0] = {rho_f * u_face, rho_f * u_face * u_face + state[0].p, (rho_f * e_f + state[0].p) * u_face};
            res.mdot_left_in = -mdot_out;
            res.hdot_left_in = fluxes[0][2] * a_pipe;
        } else {
            fluxes[0] = compute_junction_face_flux(state[0], left_p, left_t, true);
            res.mdot_left_in = fluxes[0][0] * a_pipe;
            res.hdot_left_in = fluxes[0][2] * a_pipe;
        }

        const float inv_dx = 1.0f / dx;
        constexpr float k_eff = (MU_EFF * CP_AIR) / PR_AIR;
        for (std::size_t i = 1; i < N; ++i) {
            const Cell& cm2 = (i >= 2) ? state[i - 2] : state[0];
            const Cell& cm1 = state[i - 1];
            const Cell& c0 = state[i];
            const Cell& cp1 = (i + 1 < N) ? state[i + 1] : state[N - 1];

            const float rho_l = std::max(cm1.rho + 0.5f * van_albada_slope(cm1.rho - cm2.rho, c0.rho - cm1.rho), 0.08f);
            const float u_l = cm1.u + 0.5f * van_albada_slope(cm1.u - cm2.u, c0.u - cm1.u);
            const float p_l = std::max(cm1.p + 0.5f * van_albada_slope(cm1.p - cm2.p, c0.p - cm1.p), 15000.0f);
            const float t_l = std::clamp(p_l / (rho_l * R_AIR), 180.0f, 3600.0f);

            const float rho_r = std::max(c0.rho - 0.5f * van_albada_slope(c0.rho - cm1.rho, cp1.rho - c0.rho), 0.08f);
            const float u_r = c0.u - 0.5f * van_albada_slope(c0.u - cm1.u, cp1.u - c0.u);
            const float p_r = std::max(c0.p - 0.5f * van_albada_slope(c0.p - cm1.p, cp1.p - c0.p), 15000.0f);
            const float t_r = std::clamp(p_r / (rho_r * R_AIR), 180.0f, 3600.0f);

            fluxes[i] = hll_flux(Cell::from_pt(p_l, t_l, u_l), Cell::from_pt(p_r, t_r, u_r));

            const float du_dx = (state[i].u - state[i - 1].u) * inv_dx;
            const float dt_dx = (state[i].t - state[i - 1].t) * inv_dx;
            const float tau_xx = (4.0f / 3.0f) * MU_EFF * du_dx;
            const float q_x = -k_eff * dt_dx;
            const float u_face = 0.5f * (state[i - 1].u + state[i].u);

            fluxes[i][1] -= tau_xx;
            fluxes[i][2] -= (u_face * tau_xx - q_x);
        }

        if (right_type == BoundaryType::OPEN_END_ANGE) {
            const auto [out_flux, rad_pa, next_refl] = compute_open_end_ange(state, res.dp_lp_refl_next, prev_tail_u_in, right_p, dt);
            fluxes[N] = out_flux;
            res.radiated_pa = rad_pa;
            res.dp_lp_refl_next = next_refl;
            res.mdot_right_out = out_flux[0] * a_pipe;
            res.hdot_right_out = out_flux[2] * a_pipe;
        } else {
            fluxes[N] = compute_junction_face_flux(state[N - 1], right_p, right_t, false);
            res.mdot_right_out = fluxes[N][0] * a_pipe;
            res.hdot_right_out = fluxes[N][2] * a_pipe;
        }

        for (std::size_t i = 0; i < N; ++i) {
            const Cell& cell = state[i];
            for (std::size_t k = 0; k < 3; ++k) {
                res.rhs[i][k] = -inv_dx * (fluxes[i + 1][k] - fluxes[i][k]);
            }
            const float abs_u = std::abs(cell.u);
            const float flow_conv_factor = std::min(abs_u / 10.0f, 1.0f);
            const float h_local = H_CONV * flow_conv_factor;
            res.rhs[i][1] += -(DARCY_F / (2.0f * d_pipe)) * cell.rho * cell.u * abs_u;
            const float dt_cool = std::max(0.0f, cell.t - 320.0f); // only cool hot gas, never heat cold air (prevents 365 Hz Rijke whistle)
            res.rhs[i][2] += -(4.0f * (h_local * dt_cool) / d_pipe);
        }

        return res;
    }

public:
    struct InflowResult {
        std::array<float, 3> flux;
        float mdot_kgs;
        float hdot_w;
    };

    [[nodiscard]] InflowResult compute_valve_flow(const Cell& cell0, float valve_lift, float p_cyl, float t_cyl) const noexcept {
        if (valve_lift <= 0.0f) {
            return InflowResult{{0.0f, cell0.p, 0.0f}, 0.0f, 0.0f};
        }
        const float alpha_seat = std::clamp(valve_lift / 0.00015f, 0.0f, 1.0f);

        const float a_fwd = std::min(cd_valve * std::numbers::pi_v<float> * d_valve * valve_lift, a_pipe * 0.90f);
        const float a_rev = std::min(0.25f * std::numbers::pi_v<float> * d_valve * valve_lift, a_pipe * 0.40f);
        constexpr float r_crit = 0.52828178f; // (2 / (GAMMA + 1))^(GAMMA / (GAMMA - 1))
        constexpr float inv_gamma_exp = -(GAMMA - 1.0f) / GAMMA;

        // Smooth C-infinity blend across p_cyl == cell0.p (no Cd jump, no sqrt(0) infinite-slope cusp)
        const float dp = p_cyl - cell0.p;
        const float w_fwd = 0.5f * (1.0f + std::tanh(dp / 1500.0f));
        const float a_eff = a_rev + w_fwd * (a_fwd - a_rev);
        const float p_hi = std::max(p_cyl, cell0.p);
        const float p_lo = std::min(p_cyl, cell0.p);
        const float t_up = cell0.t + w_fwd * (t_cyl - cell0.t);
        const float pr = std::clamp(p_lo / std::max(p_hi, 1.0f), r_crit, 1.0f);
        const float m2 = (2.0f / (GAMMA - 1.0f)) * (std::exp(inv_gamma_exp * std::log(pr)) - 1.0f);
        // Smoothly round the sqrt(m2) cusp near zero pressure drop (m2 < ~1e-3)
        const float m = std::sqrt(m2 + 1e-4f) - 1e-2f;
        const float t_t = t_up / (1.0f + 0.5f * (GAMMA - 1.0f) * m * m);
        const float p_t = p_hi * pr;
        const float rho_t = std::max(p_t / (R_AIR * t_t), 0.08f);
        const float sign_u = 2.0f * w_fwd - 1.0f;
        const float u_t = sign_u * m * std::sqrt(GAMMA * R_AIR * t_t);
        const float mdot = rho_t * u_t * a_eff;
        const float mass_flux = mdot / a_pipe;
        const float h_total = CP_AIR * t_t + 0.5f * u_t * u_t;
        const float f0 = alpha_seat * mass_flux;
        const float f1 = cell0.p + alpha_seat * ((mass_flux * u_t + p_t) - cell0.p);
        const float f2 = alpha_seat * (mass_flux * h_total);
        return InflowResult{{f0, f1, f2}, alpha_seat * mdot, alpha_seat * mdot * h_total};
    }

private:
    [[nodiscard]] std::array<float, 3> compute_junction_face_flux(
        const Cell& boundary_cell,
        float p_j,
        float t_j,
        bool is_left_face
    ) const noexcept {
        const float z_local = std::max(boundary_cell.rho * boundary_cell.sound_speed(), 25.0f);
        if (is_left_face) {
            const float u_ghost = std::clamp(boundary_cell.u + (p_j - boundary_cell.p) / z_local, -280.0f, 420.0f);
            const float w_out = 0.5f * (1.0f + std::tanh(u_ghost * 0.5f));
            const float t_ghost = boundary_cell.t + w_out * (t_j - boundary_cell.t);
            const float rho_ghost = std::max(p_j / (R_AIR * t_ghost), 0.08f);
            return hll_flux(Cell{rho_ghost, u_ghost, p_j, t_ghost}, boundary_cell);
        }

        const float u_ghost = std::clamp(boundary_cell.u + (boundary_cell.p - p_j) / z_local, -280.0f, 420.0f);
        const float w_out = 0.5f * (1.0f + std::tanh(u_ghost * 0.5f));
        const float t_ghost = t_j + w_out * (boundary_cell.t - t_j);
        const float rho_ghost = std::max(p_j / (R_AIR * t_ghost), 0.08f);
        return hll_flux(boundary_cell, Cell{rho_ghost, u_ghost, p_j, t_ghost});
    }

    struct OpenEndResult {
        std::array<float, 3> flux;
        float radiated_pa;
        float dp_lp_refl_next;
    };

    /// Pure deterministic open-end radiation (p_ghost = P_AMB, asymmetric du/dt acceleration, zero white noise).
    [[nodiscard]] OpenEndResult compute_open_end_ange(
        const std::array<Cell, N>& state,
        float dp_lp_refl_in,
        float prev_tail_u_in,
        float p_ext,
        float dt
    ) const noexcept {
        const Cell& tail = state[N - 1];
        const float cell_a = tail.sound_speed();
        const float dp = tail.p - p_ext;
        const float z_tail = std::max(tail.rho * cell_a, 25.0f);
        const float j_plus = dp + z_tail * tail.u;
        const float alpha = dt / (dt + 1.0f / (2.0f * std::numbers::pi_v<float> * refl_hz));
        float dp_lp_next = dp_lp_refl_in + alpha * (j_plus - dp_lp_refl_in);
        if (!std::isfinite(dp_lp_next)) {
            dp_lp_next = 0.0f;
        }

        // Characteristic open-end reflection: J- = -refl_k * LP(J+), guaranteeing |R(f)| <= refl_k < 1.0 at all frequencies
        const float j_minus = -refl_k * dp_lp_next;
        const float p_ghost = std::clamp(p_ext + 0.5f * (j_plus + j_minus), 35000.0f, 300000.0f);
        const float u_ghost = std::clamp(0.5f * (j_plus - j_minus) / z_tail, -650.0f, 650.0f);
        // C-infinity outflow -> inflow blend: outflow ghost carries hot tail gas, inflow ghost draws ambient air
        const float w_out = 0.5f * (1.0f + std::tanh(tail.u * 0.5f));
        const float t_ghost = T_AMB + w_out * (tail.t - T_AMB);
        const float rho_ghost = std::max(p_ghost / (R_AIR * t_ghost), 0.08f);
        const std::array<float, 3> flux = hll_flux(tail, Cell{rho_ghost, u_ghost, p_ghost, t_ghost});

        // 3-cell spatial exit window for outgoing Riemann characteristic p+
        auto p_char = [&](const Cell& c) noexcept {
            return 0.5f * ((c.p - p_ext) + c.rho * c.sound_speed() * c.u);
        };
        const float p_out = (N >= 3)
            ? (0.25f * p_char(state[N - 3]) + 0.50f * p_char(state[N - 2]) + 0.25f * p_char(state[N - 1]))
            : p_char(tail);
        const float p_rad = (1.0f - refl_k) * p_out;
        const float radiated_pa = std::isfinite(p_rad) ? p_rad : 0.0f;
        return OpenEndResult{flux, radiated_pa, dp_lp_next};
    }

    /// 16-cell intake runner step driven by cylinder intake suction, radiating open-bellmouth induction sound.
public:
    [[nodiscard]] float step_intake_runner(float dt, float mdot_into_cyl_kgs, float eff_throttle) noexcept {
        step_segment(dt, BoundaryType::INTAKE_PORT, mdot_into_cyl_kgs, T_AMB, 0.0f, BoundaryType::OPEN_END_ANGE, P_AMB, T_AMB);
        const Cell& bell = cells[N - 1];
        const float a_local = bell.sound_speed();
        const float raw_rad = (bell.p - P_AMB) + 0.35f * bell.rho * a_local * bell.u;
        const float throttle_gate = 0.12f + 0.88f * std::clamp(eff_throttle, 0.0f, 1.0f);
        return std::isfinite(raw_rad) ? (raw_rad * throttle_gate) : 0.0f;
    }
};

} // namespace vaile
