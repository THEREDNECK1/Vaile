use std::f32::consts::PI;

pub const NUM_CELLS: usize = 32;
pub const PIPE_LENGTH: f32 = 0.8; // meters
pub const DX: f32 = PIPE_LENGTH / NUM_CELLS as f32;

pub const GAMMA: f32 = 1.4;
pub const R_AIR: f32 = 287.058; // J/(kg·K)
pub const P_AMB: f32 = 101325.0; // Pa
pub const T_AMB: f32 = 293.15; // K
pub const RHO_AMB: f32 = P_AMB / (R_AIR * T_AMB);

const D_VALVE: f32 = 0.027; // m
const D_PIPE: f32 = 0.030; // m
const A_PIPE: f32 = PI * 0.015 * 0.015; // m^2
const DARCY_F: f32 = 0.038;
const H_CONV: f32 = 260.0; // W/(m^2·K)
const T_WALL: f32 = 450.0; // K

#[derive(Clone, Copy, Debug)]
pub struct Cell {
    pub rho: f32, // Density (kg/m^3)
    pub u: f32,   // Flow velocity (m/s)
    pub p: f32,   // Static pressure (Pa)
    pub t: f32,   // Temperature (K)
}

impl Cell {
    pub fn ambient() -> Self {
        Self {
            rho: RHO_AMB,
            u: 0.0,
            p: P_AMB,
            t: T_AMB,
        }
    }

    pub fn from_pt(p: f32, t: f32, u: f32) -> Self {
        let p_clamped = p.clamp(20000.0, 900000.0);
        let t_clamped = t.clamp(200.0, 2200.0);
        let rho = (p_clamped / (R_AIR * t_clamped)).max(0.08);
        Self {
            rho,
            u: u.clamp(-250.0, 500.0),
            p: p_clamped,
            t: t_clamped,
        }
    }

    /// Conserved state vector U = [rho, rho * u, rho * E].
    #[inline]
    fn to_conserved(self) -> [f32; 3] {
        let e_total = self.p / ((GAMMA - 1.0) * self.rho) + 0.5 * self.u * self.u;
        [self.rho, self.rho * self.u, self.rho * e_total]
    }

    /// Physical Euler flux vector F(U) = [rho * u, rho * u^2 + p, u * (rho * E + p)].
    #[inline]
    fn euler_flux(self) -> [f32; 3] {
        let u_vec = self.to_conserved();
        [
            self.rho * self.u,
            self.rho * self.u * self.u + self.p,
            self.u * (u_vec[2] + self.p),
        ]
    }

    #[inline]
    fn sound_speed(self) -> f32 {
        (GAMMA * R_AIR * self.t).sqrt()
    }
}

pub struct GasPipe {
    pub cells: [Cell; NUM_CELLS],
    pub reflection_filter: f32,
}

impl Default for GasPipe {
    fn default() -> Self {
        Self::new()
    }
}

impl GasPipe {
    pub fn new() -> Self {
        Self {
            cells: [Cell::ambient(); NUM_CELLS],
            reflection_filter: 0.0,
        }
    }

    /// Total gas mass in the pipe per unit cross-sectional area (kg/m^2).
    pub fn total_mass_per_area(&self) -> f32 {
        self.cells.iter().map(|c| c.rho * DX).sum()
    }

    /// Injects a high-pressure, high-enthalpy puff simulating a cracked exhaust valve.
    pub fn inject_puff(&mut self, pressure_pa: f32, temp_k: f32, velocity_ms: f32) {
        let cell = &mut self.cells[0];
        cell.p = pressure_pa;
        cell.t = temp_k;
        cell.rho = pressure_pa / (R_AIR * temp_k);
        cell.u = velocity_ms;
    }

    /// Advance the 1D Eulerian finite-volume solver by `dt` seconds.
    /// Returns the radiated acoustic disturbance (Pa-scaled Riemann perturbation).
    pub fn step(&mut self, dt: f32, valve_lift: f32, p_port: f32, t_port: f32) -> f32 {
        self.step_with_outflow_flux(dt, valve_lift, p_port, t_port).0
    }

    fn step_with_outflow_flux(
        &mut self,
        dt: f32,
        valve_lift: f32,
        p_port: f32,
        t_port: f32,
    ) -> (f32, f32) {
        let mut fluxes = [[0.0_f32; 3]; NUM_CELLS + 1];

        // 1. Inflow boundary at face 0 (Benson valve curtain)
        fluxes[0] = self.compute_inflow_flux(valve_lift, p_port, t_port);

        // 2. Interior interface fluxes via Local Lax-Friedrichs (Rusanov)
        for i in 1..NUM_CELLS {
            fluxes[i] = rusanov_flux(self.cells[i - 1], self.cells[i]);
        }

        // 3. Outflow boundary at face NUM_CELLS (frequency-dependent acoustic reflection)
        let (outflow_flux, acoustic_radiation) = self.compute_outflow_flux();
        fluxes[NUM_CELLS] = outflow_flux;

        // 4. Finite-volume update + source terms + primitive reconstruction
        let inv_dx = 1.0 / DX;
        for i in 0..NUM_CELLS {
            let cell = self.cells[i];
            let mut u_cons = cell.to_conserved();

            // Conservative flux divergence
            for k in 0..3 {
                u_cons[k] -= dt * inv_dx * (fluxes[i + 1][k] - fluxes[i][k]);
            }

            // Source terms: Darcy-Weisbach wall friction & conjugate heat transfer
            let drag = -(DARCY_F / (2.0 * D_PIPE)) * cell.rho * cell.u * cell.u.abs() * dt;
            let q = H_CONV * (cell.t - T_WALL);
            let heat = -(4.0 * q / D_PIPE) * dt;

            u_cons[1] += drag;
            u_cons[2] += heat;

            // Reconstruct primitive variables with strict physical bounds
            let rho = u_cons[0].max(0.08);
            let u = (u_cons[1] / rho).clamp(-250.0, 500.0);
            let e_int = (u_cons[2] / rho - 0.5 * u * u).max(1.0);
            let p = ((GAMMA - 1.0) * rho * e_int).clamp(20000.0, 900000.0);
            let t = (p / (rho * R_AIR)).clamp(200.0, 2200.0);

            self.cells[i] = Cell { rho, u, p, t };
        }

        (acoustic_radiation, outflow_flux[0])
    }

    fn compute_inflow_flux(&self, valve_lift: f32, p_port: f32, t_port: f32) -> [f32; 3] {
        let cell0 = self.cells[0];
        if valve_lift > 0.0001 && p_port > cell0.p {
            let a_curtain = PI * D_VALVE * valve_lift;
            let area_ratio = (a_curtain / A_PIPE).min(1.0);

            // Isentropic pressure ratio clamped at choked sonic limit
            let r_crit = (2.0 / (GAMMA + 1.0)).powf(GAMMA / (GAMMA - 1.0));
            let pr = (cell0.p / p_port).clamp(r_crit, 1.0);

            let mach_sq = (2.0 / (GAMMA - 1.0)) * (pr.powf(-(GAMMA - 1.0) / GAMMA) - 1.0);
            let mach = mach_sq.max(0.0).sqrt();

            let t_in = t_port / (1.0 + 0.5 * (GAMMA - 1.0) * mach * mach);
            let p_in = p_port * pr;
            let rho_in = p_in / (R_AIR * t_in);
            let u_in = mach * (GAMMA * R_AIR * t_in).sqrt();

            let h_total = (GAMMA / (GAMMA - 1.0)) * R_AIR * t_in + 0.5 * u_in * u_in;

            [
                rho_in * u_in * area_ratio,
                rho_in * u_in * u_in * area_ratio + p_in * area_ratio + cell0.p * (1.0 - area_ratio),
                rho_in * u_in * h_total * area_ratio,
            ]
        } else {
            // Solid-wall condition: zero mass and energy flux, pressure force only
            [0.0, cell0.p, 0.0]
        }
    }

    fn compute_outflow_flux(&mut self) -> ([f32; 3], f32) {
        let tail = self.cells[NUM_CELLS - 1];
        let a_amb = (GAMMA * R_AIR * T_AMB).sqrt();
        let a_local = tail.sound_speed();

        // Outgoing Riemann invariant and acoustic perturbation
        let lambda_out = a_local + 0.5 * (GAMMA - 1.0) * tail.u;
        let acoustic_pulse = lambda_out - a_amb;

        // Low-pass reflection filter state update
        self.reflection_filter += 0.25 * (acoustic_pulse - self.reflection_filter);

        // Inward returning invariant
        let lambda_in = a_amb - 0.85 * self.reflection_filter;

        // Reconstruct face velocity and sound speed
        let u_exit = ((lambda_out - lambda_in) / (GAMMA - 1.0)).clamp(-250.0, 500.0);
        let a_exit = (0.5 * (lambda_out + lambda_in)).max(100.0);

        let t_exit = (a_exit * a_exit) / (GAMMA * R_AIR);
        let p_exit = P_AMB * (a_exit / a_amb).powf(2.0 * GAMMA / (GAMMA - 1.0));
        let rho_exit = (p_exit / (R_AIR * t_exit)).max(0.08);
        let e_exit = p_exit / ((GAMMA - 1.0) * rho_exit) + 0.5 * u_exit * u_exit;

        let flux = [
            rho_exit * u_exit,
            rho_exit * u_exit * u_exit + p_exit,
            u_exit * (rho_exit * e_exit + p_exit),
        ];

        let radiated = acoustic_pulse * RHO_AMB;
        (flux, radiated)
    }
}

#[inline]
fn rusanov_flux(left: Cell, right: Cell) -> [f32; 3] {
    let a_l = left.sound_speed();
    let a_r = right.sound_speed();
    let s_max = (left.u.abs() + a_l).max(right.u.abs() + a_r);

    let u_l = left.to_conserved();
    let u_r = right.to_conserved();
    let f_l = left.euler_flux();
    let f_r = right.euler_flux();

    [
        0.5 * (f_l[0] + f_r[0]) - 0.5 * s_max * (u_r[0] - u_l[0]),
        0.5 * (f_l[1] + f_r[1]) - 0.5 * s_max * (u_r[1] - u_l[1]),
        0.5 * (f_l[2] + f_r[2]) - 0.5 * s_max * (u_r[2] - u_l[2]),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_shock_tube_stability() {
        let mut pipe = GasPipe::new();
        for i in 0..NUM_CELLS {
            if i < 16 {
                pipe.cells[i] = Cell::from_pt(200_000.0, T_AMB, 0.0);
            } else {
                pipe.cells[i] = Cell::from_pt(P_AMB, T_AMB, 0.0);
            }
        }

        let initial_mass = pipe.total_mass_per_area();
        let dt = 10.4166e-6_f32;
        let mut net_outflow_mass = 0.0_f32;

        for step_idx in 0..200 {
            let (radiation, out_mass_flux) = pipe.step_with_outflow_flux(dt, 0.0, P_AMB, T_AMB);
            net_outflow_mass += out_mass_flux * dt;
            assert!(
                radiation.is_finite(),
                "Acoustic radiation became non-finite at step {}",
                step_idx
            );

            // At step 50 (before boundary reflections), pressure must be monotonically non-increasing
            if step_idx == 50 {
                for i in 1..NUM_CELLS {
                    assert!(
                        pipe.cells[i].p <= pipe.cells[i - 1].p + 1e-2,
                        "Non-monotonic shock profile at step 50 between cell {} ({:.1}) and {} ({:.1})",
                        i - 1,
                        pipe.cells[i - 1].p,
                        i,
                        pipe.cells[i].p
                    );
                }
            }
        }

        // 1. All cells remain finite
        for (i, cell) in pipe.cells.iter().enumerate() {
            assert!(cell.rho.is_finite(), "Cell {} rho not finite", i);
            assert!(cell.u.is_finite(), "Cell {} u not finite", i);
            assert!(cell.p.is_finite(), "Cell {} p not finite", i);
            assert!(cell.t.is_finite(), "Cell {} t not finite", i);
        }

        // 2. Total mass conserved within numerical boundary flux tolerances
        let final_mass = pipe.total_mass_per_area();
        let conservation_error = ((final_mass - initial_mass) + net_outflow_mass).abs();
        println!(
            "Initial mass/area: {:.6} kg/m^2, Final mass/area: {:.6} kg/m^2, Outflow: {:.6} kg/m^2, Conservation error: {:.2e}",
            initial_mass, final_mass, net_outflow_mass, conservation_error
        );
        assert!(
            conservation_error < 1e-4,
            "Mass conservation error exceeded tolerance: {}",
            conservation_error
        );

        // 3. Pressure profile after 200 steps has zero spurious oscillations (at most 1 extremum)
        let mut sign_changes = 0;
        let mut prev_sign = 0_i32;
        for i in 1..NUM_CELLS {
            let dp = pipe.cells[i].p - pipe.cells[i - 1].p;
            let sign = if dp > 1e-2 {
                1
            } else if dp < -1e-2 {
                -1
            } else {
                0
            };
            if sign != 0 {
                if prev_sign != 0 && sign != prev_sign {
                    sign_changes += 1;
                }
                prev_sign = sign;
            }
        }
        assert!(
            sign_changes <= 1,
            "Spurious pressure oscillations detected ({} gradient sign changes)",
            sign_changes
        );
    }
}
