
## 64-Cell RK2 Solver + Redline Headroom Calibration
- **Grid & Solver (`src/gas_dynamics.hpp`, `src/engine.hpp`):** `NUM_CELLS = 64` (`GasPipe<64>`), 2-stage Runge-Kutta (Heun RK2) with 2nd-order HLL + `van_albada_slope`, `MU_EFF = 0.016f`, `f_refl = 900.0f` (`-0.42f * dp_lp_next`).
- **Audio Chain (`src/audio.hpp`):** `ApertureLP` at `3,800 Hz`, `rpm_scale` exponent `0.72f`, `divisor = 48300.0f * rpm_scale`, `[0.82, 0.96]` cubic soft-knee limiter.
- **`--verify`:** `conservation_error=3.081e-08` (`PASS: mass conservation error < 1e-6`).
- **`--diag`:**
  - Idle (`958–1,095 RPM`): `Audio = 0.269–0.346`, `ZC = 116–176 Hz`, `EVO = 2.26–2.37 bar`.
  - WOT (`1,811–5,398 RPM`): `Audio = 0.638–0.826` (below `0.86`, zero `0.960` clipping), `ZC = 138–292 Hz`, `EVO = 6.15–6.39 bar`.
  - Decel (`5,466–3,796 RPM`): `Peak = 0.302–0.749`, `ZC = 235–298 Hz`.

## Staggered Dual Pipes (`0.86 m` / `1.08 m`) + `132°` EVO Performance Cam
- **Staggered Duals (`src/engine.hpp`):** Configured Front pipe `0.86 m` (`57 mm` ID) and Rear pipe `1.08 m` (`57 mm` ID) to eliminate destructive comb cancellation and produce two-tone V-twin cadence.
- **Cam Timing & Flank (`src/engine.hpp`):** Set `evo_deg = 132.0f`, `evc_deg = 364.0f` (`232°` duration), and `sin^1.35` exhaust lift flank for steeper blowdown wavefronts without synthetic `dP/dt` audio.
- **Open-End Venting & Audio (`src/gas_dynamics.hpp`, `src/audio.hpp`):** Set `f_refl = 850.0f` (`-0.38f * dp_lp_next`), `ApertureLP` at `3,600 Hz` (no reverb/comb taps), and `divisor = 52000.0f * rpm_scale` (`0.58f` exponent).
- **Verified (`--verify` & `--diag`):** `conservation_error=1.342e-09` (PASS); Idle `1,013–1,114 RPM` (`Audio = 0.327–0.397`, `ZC = 131–169 Hz`), WOT `1,600–5,352 RPM` (`Audio = 0.481–0.914`, `ZC = 172–278 Hz`, zero `0.960` clipping), Decel `Peak = 0.361–0.470` (`ZC = 218–330 Hz`).

## 192 kHz (4x Oversampled) 64-Cell RK2 + 3-Cell Exit Aperture Blend
- **192 kHz Physics & 4x Decimation (`src/gas_dynamics.hpp`, `src/audio.hpp`):** Set `DT_PHYSICS = 1.0f / 192000.0f` (`4x` oversampled per `48 kHz` audio sample, `63`-tap Blackman-sinc `DecimationFIR` at `18 kHz` cutoff) to keep hot blowdown `CFL <= 0.45` even at `2,200 K`.
- **Unclamped Velocity & 3-Cell Exit Blend (`src/gas_dynamics.hpp`):** Removed the restrictive `a_local` velocity clamp (`std::clamp(u_raw, -650.0f, 650.0f)`) and smoothed `p_rad` across the last 3 exit cells (`0.20 * rad(N-3) + 0.30 * rad(N-2) + 0.50 * rad(N-1)`) to eliminate cell-crossing grain.
- **Verified (`--verify` & `--diag`):** `conservation_error=6.650e-09` (PASS); Idle `1,015–1,111 RPM` (`Audio = 0.290–0.405`, `ZC = 135–172 Hz`).
- **WOT & Decel (`--diag`):** WOT `1,602–5,361 RPM` (`Audio = 0.515–0.818`, all below `0.86`, `ZC = 170–300 Hz`); Decel `3,840–5,508 RPM` (`Peak = 0.334–0.487`, `ZC = 222–365 Hz`).

## Real-Time Audio Path & Buffer Stability Fix (48 kHz 20-Cell RK2 + WASAPI 512x3)
- **Fast 48 kHz RK2 Physics (`src/gas_dynamics.hpp`, `src/engine.hpp`):** Replaced `192 kHz` 4× oversampling and `std::pow()` in inner loops with `48 kHz` (`DT_PHYSICS = 1.0f / 48000.0f`) `20`-cell RK2 (`GasPipe<20>`), algebraic `s * std::sqrt(s)` cam lift, `exp/log` choked flow, and `/O2 /fp:fast` compiler flags in `CMakeLists.txt`.
- **WASAPI Buffer & Callback Telemetry (`src/audio.hpp`, `src/main.cpp`):** Configured `miniaudio` with `periodSizeInFrames = 512`, `periods = 3` (`~10.67 ms` buffer) and added `max_delta` (`dS`) and `cb_us` (`cb`) instrumentation.
- **Verified (`--verify` & `--diag`):** `conservation_error=3.934e-08` (PASS); `cb = 1,920–2,035 us` (`~18%` of buffer, down from `~8,900 us` at 96 kHz / 48 cells), `dS = 0.028–0.200` (zero single-sample clicks).
- **Audio & ZC (`--diag`):** Idle `986–1,105 RPM` (`Audio = 0.256–0.288`, `ZC = 120–146 Hz`); WOT `1,808–5,407 RPM` (`Audio = 0.528–0.949`, `ZC = 138–225 Hz`); Decel `3,861–5,525 RPM` (`Peak = 0.347–0.569`, `ZC = 188–255 Hz`).

## Open-End Natural Venting (`p_ghost = P_AMB`) + `0.65 * rho * c * u` + `4.2 kHz` LP / `6 Hz` DC Blocker
- **Eliminated Low-Freq Cancellation (`src/gas_dynamics.hpp`):** Set `p_ghost = p_ext` (`P_AMB`) in `compute_open_end_ange()` with `850 Hz` LP on `u_ghost` and full outgoing wave `p_rad = dp + 0.65f * tail.rho * a_local * tail.u`, restoring `60–120 Hz` chest-thumping bass.
- **Un-Muffled Shock Front & Bandwidth (`src/gas_dynamics.hpp`, `src/engine.hpp`, `src/audio.hpp`):** Set `MU_EFF = 0.010f`, `ApertureLP` at `4,200 Hz`, and `6 Hz` DC blocker (`R = 0.9992f`).
- **Real-Time Budget Balance:** `64` cells at `96 kHz` took `7,877–11,289 us` per `10.67 ms` WASAPI buffer; `36` cells (`GasPipe<36>`) at `48 kHz` RK2 keeps `cb = 3,271–3,807 us` (`~32%` of buffer) with `divisor = 58000.0f * rpm_scale`.
- **Verified (`--verify` & `--diag`):** `conservation_error=9.810e-08` (PASS); Idle `991–1,110 RPM` (`Audio = 0.286–0.339`, `ZC = 112–195 Hz`, `dS = 0.013–0.242`), WOT `1,761–5,402 RPM` (`Audio = 0.612–0.924`, zero `0.960` clipping, `ZC = 142–270 Hz`).

## Open-Pipe Radiation Tilt (+5.5 dB > 220 Hz) + 38 Hz High-Pass + Balanced Tailpipe Velocity
- **Balanced Tailpipe Radiation (`src/gas_dynamics.hpp`):** Lowered bulk velocity coupling to `0.22f * tail.rho * a_local * tail.u` with light `-0.25f * dp_lp_next` open-end reflection (`f_refl = 950.0f`), eliminating `< 100 Hz` bulk swell headroom hogging.
- **38 Hz High-Pass & +5.5 dB > 220 Hz Radiation Shelf (`src/audio.hpp`):** Raised DC/sub-rumble high-pass to `38 Hz` (`R = 0.9950f`), added a 1st-order `+5.5 dB` radiation tilt shelf above `220 Hz` before the `4,200 Hz` Butterworth LP, raised `knee = 0.88f`, and calibrated `divisor = 28000.0f * rpm_scale` (`1.20f` exponent).
- **Real-Time Budget (`src/gas_dynamics.hpp`, `src/engine.hpp`):** Used `32`-cell (`GasPipe<32>`) 48 kHz RK2 so `cb = 2,974–3,191 us` (`< 3,500 us`, `~29%` of the `10.67 ms` WASAPI buffer).
- **Verified (`--verify` & `--diag`):** `conservation_error=3.459e-08` (PASS); Idle `993–1,112 RPM` (`Audio = 0.278–0.327`, `ZC = 150–232 Hz`, `dS = 0.031–0.192`), WOT `1,741–5,405 RPM` (`Audio = 0.669–0.911`, zero `0.960` clipping, `ZC = 148–355 Hz`).

## Reverted Shelf/Reflection + 15 Hz DC Blocker + Clean Gain Staging
- **Restored Clean Open-End Boundary (`src/gas_dynamics.hpp`):** Reverted `compute_open_end_ange()` to `p_ghost = p_ext` (`P_AMB`) and `p_rad = dp + 0.65f * tail.rho * a_local * tail.u` (removing `-0.25f * dp_lp_refl_`).
- **Removed `+5.5 dB` Shelf & Set `15 Hz` DC Blocker (`src/audio.hpp`):** Deleted the `220 Hz` radiation shelf (pure `4,200 Hz` 2nd-order Butterworth LP only) and replaced the `38 Hz` high-pass with a `15 Hz` DC/sub-rumble blocker (`R = 0.9980f`).
- **Clean Headroom Staging (`src/audio.hpp`):** Set `knee = 0.86f`, `rpm_scale` exponent `0.90f`, and `divisor = 58000.0f * rpm_scale`.
- **Verified (`--verify` & `--diag`):** `conservation_error=3.519e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.283–0.322`, `ZC = 120–187 Hz`, `cb = 3,055–3,398 us`), WOT `1,749–5,406 RPM` (`Audio = 0.548–0.869`, zero `0.960` clipping, `ZC = 152–255 Hz`), Decel `Peak = 0.363–0.713` (`ZC = 212–278 Hz`).

## Volume-Acceleration Radiation (`rho * r_pipe * du/dt`) + `-4.0 dB` @ `185 Hz` Peaking Dip
- **Open-End Volume Acceleration (`src/gas_dynamics.hpp`):** Stored `prev_tail_u_` in `GasPipe` and added `p_accel = 1.35f * tail.rho * r_pipe * du_dt` (`p_rad = dp + 0.35f * tail.rho * a_local * tail.u + p_accel`), adding crisp `600–2,500 Hz` blowdown snap while keeping `p_ghost = P_AMB`.
- **185 Hz Mud Cleanup & 3.8 kHz LP (`src/audio.hpp`):** Kept the `15 Hz` DC/sub-rumble blocker (`R = 0.9980f`), set `ApertureLP` to `3,800 Hz`, and added a 2nd-order peaking EQ dip (`-4.0 dB` at `185 Hz`, `Q = 1.3`) right after `ApertureLP`.
- **Gain Staging (`src/audio.hpp`):** Set `knee = 0.86f`, `rpm_scale` exponent `1.20f`, and `divisor = 24000.0f * rpm_scale`.
- **Verified (`--verify` & `--diag`):** `conservation_error=3.519e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.312–0.431`, `ZC = 142–191 Hz`, `dS = 0.032–0.265`, `cb = 3,039–3,405 us`), WOT `1,749–5,406 RPM` (`Audio = 0.701–0.958`, zero `0.960` clipping, `ZC = 152–362 Hz`), Decel `Peak = 0.291–0.855` (`ZC = 252–402 Hz`).

## 7,500 Hz Top-End + Asymmetric Shock Acceleration + Mach-Locked Jet Shear
- **Open-End Asymmetric Acceleration & Jet Shear (`src/gas_dynamics.hpp`):** Added `2.10x` positive `du/dt` blowdown-edge emphasis (`0.75x` on tail) and Mach-locked `1.2–6.5 kHz` tailpipe jet shear above `38 m/s` (`p_jet = 0.42f * rho * u_jet^2 * mach_jet * jet_turb`), leaving idle gaps silent.
- **7,500 Hz Output Bandwidth (`src/audio.hpp`):** Raised `ApertureLP` cutoff to `7,500 Hz` while retaining the `-4.0 dB` `185 Hz` peaking dip (`Q = 1.3`) and `15 Hz` DC/sub-rumble blocker (`R = 0.9980f`).
- **Gain Staging (`src/audio.hpp`):** Calibrated `rpm_scale` exponent `1.45f` with `divisor = 25000.0f * rpm_scale` (`knee = 0.86f`).
- **Verified (`--verify` & `--diag`):** `conservation_error=3.519e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.301–0.417`, `ZC = 142–187 Hz`, `dS = 0.038–0.250`, `cb = 2,829–3,190 us`), WOT `1,749–5,406 RPM` (`Audio = 0.694–0.930`, zero `0.960` clipping, `ZC = 152–368 Hz`).

## Midrange Re-Voicing (`320–1,600 Hz` Jet + `-0.22` Ring + Asymmetric Overdrive + `+5.5 dB` @ `480 Hz`)
- **Midrange Jet Roar & Short Pipe Ring (`src/gas_dynamics.hpp`):** Shifted jet-turbulence bandpass to `320–1,600 Hz` (`0.18f` gain) and restored light `-0.22f * dp_lp_next` open-end reflection (`f_refl = 750.0f`) for natural `8–10 ms` pipe ring.
- **Asymmetric Overdrive & `480 Hz` Midrange Punch (`src/audio.hpp`):** Lowered `ApertureLP` cutoff to `4,500 Hz`, added asymmetric `tanh` soft-saturation (`1.65 / 1.35` pos, `1.15 / 1.15` neg), and replaced the `185 Hz` cut with a `+5.5 dB` peaking boost at `480 Hz` (`Q = 0.85`).
- **Gain Staging (`src/audio.hpp`):** Calibrated `rpm_scale` exponent `0.85f` with `divisor = 33000.0f * rpm_scale` (`knee = 0.86f`).
- **Verified (`--verify` & `--diag`):** `conservation_error=5.219e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.364–0.442`, `ZC = 142–225 Hz`, `dS = 0.044–0.280`, `cb = 2,941–3,263 us`), WOT `1,741–5,405 RPM` (`Audio = 0.782–0.946`, zero `0.960` clipping, `ZC = 128–360 Hz`).

## Deterministic Shock-Steepening Overdrive + `11.5 ms` Cavity Reflection (Zero White Noise)
- **Removed White-Noise Jet Turbulence (`src/gas_dynamics.hpp`):** Deleted `jet_rng_`, `jet_bp_lp_`, `jet_bp_hp_`, and `p_jet` from `GasPipe`, keeping pure deterministic radiation `p_rad = dp + 0.32f * rho * c * u + p_accel` (`2.20x` pos / `0.65x` neg `du/dt`) and `p_ghost = P_AMB`.
- **Deterministic Overdrive & Cavity Ring (`src/audio.hpp`):** Kept `ApertureLP` at `4,200 Hz` and `15 Hz` DC blocker (`0.9980f`), added rational asymmetric waveshaper (`(1.45*x)/(1+0.85*x)` pos, `(1.15*x)/(1-0.35*x)` neg), `+3.0 dB` @ `450 Hz` (`Q = 0.90`) peaking EQ, and `11.5 ms` (`552`-tap, `+0.16f` feedback, `1,400 Hz` LP) tailpipe cavity reflection.
- **Gain Staging (`src/audio.hpp`):** Calibrated `x = lp_y / (28000.0f * rpm_scale)` (`0.85f` exponent), `0.96f` post-EQ scale, and `knee = 0.85f`.
- **Verified (`--verify` & `--diag`):** `conservation_error=9.250e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.354–0.441`, `ZC = 180–247 Hz`, `cb = 2,847–3,008 us`), WOT `1,748–5,405 RPM` (`Audio = 0.779–0.956`, zero `0.960` clipping, `ZC = 168–370 Hz`).

## Clean Linear 96 kHz 40-Cell HLL + 55 Hz Butterworth HP + 600 Hz Presence Shelf (Zero Waveshaper/Cavity Artifacts)
- **Removed Distortion & Delay Artifacts (`src/audio.hpp`):** Deleted the nonlinear `x_drive` waveshaper and `11.5 ms` cavity feedback delay (`cav_ring_`) to eliminate clipping and aliasing artifacts.
- **55 Hz High-Pass & Presence Tilt (`src/audio.hpp`):** Added a 2nd-order Butterworth high-pass at `55 Hz` (clearing `< 55 Hz` bloated sub-bass), `+4.0 dB` 1st-order shelf above `600 Hz`, and `4,500 Hz` 2nd-order Butterworth LP with `divisor = 20000.0f * rpm_scale` (`0.65f` exponent).
- **96 kHz 40-Cell Monotone HLL (`src/gas_dynamics.hpp`, `src/engine.hpp`):** Switched to `40`-cell (`GasPipe<40>`) 1st-order HLL at `96 kHz` (`2x` oversampled via `DecimationFIR`), keeping callback time at `cb = 2,008–2,263 us` (`~20%` of WASAPI buffer).
- **Verified (`--verify` & `--diag`):** `conservation_error=1.134e-08` (PASS); Idle `969–1,089 RPM` (`Audio = 0.363–0.378`, `ZC = 120–127 Hz`), WOT `1,872–5,407 RPM` (`Audio = 0.530–0.942`, zero `0.960` clipping, `ZC = 140–202 Hz`), Decel `Peak = 0.479–0.629` (`ZC = 205–232 Hz`).

## 32-Cell 48 kHz RK2 + van Albada + Clean Linear 55 Hz HP / 600 Hz Presence / Load-Aware Gain
- **Crisp Shock Edge (`src/gas_dynamics.hpp`, `src/engine.hpp`):** Restored `32`-cell (`GasPipe<32>`) 48 kHz RK2 with 2nd-order `van_albada_slope` and `p_rad = dp + 0.25f * rho * c * u + p_accel`, lifting idle `dS` from `0.005` (`94 Hz` sine wave) to `0.043–0.106` (`217–262 Hz`).
- **Clean Linear Audio & Load-Aware Headroom (`src/audio.hpp`):** Kept the `55 Hz` 2nd-order Butterworth HP, `+4.0 dB > 600 Hz` presence shelf, and `4,500 Hz` LP (zero waveshaper/delay), with `divisor = 30000.0f * rpm_scale * (1.0f + 0.40f * throttle)` (`1.35f` exponent).
- **Verified (`--verify` & `--diag`):** `conservation_error=9.250e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.277–0.315`, `ZC = 217–262 Hz`, `dS = 0.043–0.106`, `cb = 2,915–3,400 us`).
- **WOT & Decel (`--diag`):** WOT `1,748–5,405 RPM` (`Audio = 0.584–0.694`, zero clipping, `ZC = 208–482 Hz`); Decel `Peak = 0.243–0.563` (`ZC = 262–508 Hz`).

## Pop-Free Open-End Radiation + 105 Hz HP / +6 dB > 750 Hz / 6 kHz LP + Unclipped Headroom
- **Eliminated `du/dt` Cell-Crossing Pops (`src/gas_dynamics.hpp`):** Removed raw `du_dt = (tail.u - prev_tail_u) / dt` and asymmetric `2.20 / 0.65` rectification from `compute_open_end_ange()`, using pure `p_rad = dp + 0.18f * tail.rho * a_local * tail.u`.
- **De-Bloated Low End & Opened Top End (`src/audio.hpp`):** Raised 2nd-order Butterworth HP from `55 Hz` to `105 Hz`, set presence shelf to `+6.0 dB` above `750 Hz`, and raised 2nd-order Butterworth LP to `6,000 Hz`.
- **Unclipped Progressive Gain (`src/audio.hpp`):** Set `divisor = 20000.0f * rpm_scale * (1.0f + 0.50f * throttle)` (`1.15f` exponent) so WOT stays completely below the `0.85` knee.
- **Verified (`--verify` & `--diag`):** `conservation_error=9.250e-08` (PASS); Idle `993–1,111 RPM` (`Audio = 0.238–0.338`, `ZC = 202–274 Hz`, `dS = 0.034–0.127`, `cb = 2,869–3,301 us`); WOT `1,748–5,405 RPM` (`Audio = 0.500–0.742` progressive, zero clipping, `ZC = 210–400 Hz`).

## Better Tube Boundaries + Gain/Voicing Pass
- `src/gas_dynamics.hpp` (`compute_open_end_ange`): Replaced fixed `p_ghost = P_AMB` with Ange's frequency-dependent open-end boundary (`f_refl = 450.0f`, `p_ghost = clamp(p_ext + dp - 0.55f * dp_lp_next, 35000, 300000)` -> anechoic `R = 0` above `450 Hz`, passive `R = -0.55` below `450 Hz`) and `p_rad = dp + 0.12f * tail.rho * cell_a * tail.u`.
- `src/audio.hpp` (`ApertureLP1800` & `next_stereo_sample`): 2nd-order Butterworth HP at `75 Hz`, 1st-order high-shelf `+2.5 dB` above `650 Hz`, 2nd-order Butterworth LP at `3,000 Hz`, and linear gain staging `filtered / (65000.0f * rpm_scale * load_scale)` (`rpm_scale` exp `0.25f`, `load_scale = 1.0f + 0.05f * throttle`).
- Verified (`--verify` & `--diag` & 3s live idle): `conservation_error = 4.613e-08`, `--diag` Idle `Audio = 0.319–0.385`, WOT `Audio = 0.344–0.810` (below `0.85` knee / `0.96` ceiling), live idle `Peak = 0.160–0.326`, `ZC = 609–844 Hz`, `dS = 0.017–0.034`, `cb = 2105–3523 us`.

## De-Aliened Idle Voicing Pass
- `src/gas_dynamics.hpp` (`compute_open_end_ange`): Shifted `f_refl` to `900.0f Hz` with `p_ghost = clamp(p_ext + dp - 0.82f * dp_lp_next, 35000, 300000)` (`R = -0.82` below `900 Hz` for natural quarter-wave body, `R = 0` above `900 Hz`), and balanced `p_rad = 0.65f * dp + 0.28f * tail.rho * cell_a * tail.u`.
- `src/audio.hpp` (`ApertureLP1800` & `next_stereo_sample`): 2nd-order Butterworth HP at `45 Hz`, `+1.0 dB` high-shelf above `1,200 Hz`, 2nd-order Butterworth LP at `2,400 Hz`, and `38000.0f` gain divisor.
- Verified (`--verify` & `--diag`): `conservation_error = 1.156e-07`, Idle `Audio = 0.267–0.334`, `ZC = 135–161 Hz`, WOT `Audio = 0.519–0.847` (below `0.85` knee), `ZC = 182–365 Hz`, `cb = 2855–3086 us`.

## High-Frequency Layers (Choked Valve Jet + Pre-LP Steepening)
- `src/engine.hpp` (`step_coupled`): Added valve-gated choked blowdown jet (`1.1–3.6 kHz` bandpass modulated by `ex.mdot_left_in * (P_cyl - P_AMB) / P_AMB`, strictly zero when valves are closed).
- `src/audio.hpp` (`ApertureLP1800` & `next_stereo_sample`): Added pre-LP asymmetric shock-front steepening (`x_steep`) band-limited by `45 Hz` HP -> `+2.0 dB` shelf above `1,100 Hz` -> `3,800 Hz` LP.
- Verified (`--verify` & `--diag`): `conservation_error = 1.156e-07`, Idle `Audio = 0.258–0.321`, `ZC = 135–161 Hz`, WOT `Audio = 0.485–0.766`, Decel#1 `Peak = 0.796`, `cb = 3056–3312 us`.

## Spectrogram-Guided High-Frequency Pillar & Crest Pass
- `src/gas_dynamics.hpp` (`compute_open_end_ange`): Reduced LF reflection from `0.82f` to `0.50f` and balanced `p_rad = 0.82f * dp + 0.14f * tail.rho * cell_a * tail.u` so the `100–170 Hz` standing wave decays cleanly between idle firings instead of droning across the gap.
- `src/engine.hpp` (`step_coupled`): Widened the valve-gated choked blowdown jet to `650–9,500 Hz` (`8500.0f` gain, strictly zero when valves are closed) to produce tall broadband vertical transient pillars matching the real Harley Evo spectrogram.
- `src/audio.hpp` (`ApertureLP1800` & `next_stereo_sample`): Set `60 Hz` HP, `+3.5 dB` high-shelf above `900 Hz`, `9,500 Hz` LP, and `52000.0f` gain divisor.
- Verified (`--verify`, `--diag`, `--wav sim_idle.wav 4.0`, `compare_spec.py`): `conservation_error = 1.164e-07`, `Crest Factor = 17.06 dB (7.13x)` (up from `7.97 dB`), `600–1500 Hz` `-10.27 dB` (+15.35 dB), `1500–4500 Hz` `-18.13 dB` (+18.83 dB), Idle `Audio = 0.166–0.304`, WOT `Audio = 0.313–0.666`.

## Squeak Removal & Idle/WOT Balance Pass
- `src/gas_dynamics.hpp` (`compute_open_end_ange`): Balanced `p_rad = 0.82f * dp + 0.18f * tail.rho * cell_a * tail.u` for slightly fuller idle body while preserving dark idle gaps.
- `src/engine.hpp` (`step_coupled`): Lowered choked blowdown jet upper cutoff from `9,500 Hz` to `5,800 Hz` (`550–5,800 Hz` bandpass, `5800.0f` gain) to eliminate the `6–9.5 kHz` squeak.
- `src/audio.hpp` (`ApertureLP1800` & `next_stereo_sample`): Adjusted high-shelf to `+2.0 dB` above `950 Hz`, LP to `6,200 Hz`, softened `x_steep` (`0.09f`), and balanced gain (`38000.0f`, `rpm_scale` exp `0.45f`, `load_scale` `0.15f`).
- Verified (`--verify`, `--diag`, `--wav sim_idle.wav 4.0`, `compare_spec.py`): `conservation_error = 1.164e-07`, `Crest Factor = 15.85 dB (6.20x)`, Idle `Audio = 0.213–0.412`, `ZC = 307–352 Hz`, WOT `Audio = 0.346–0.663`, `cb = 2042–2166 us`.

## Idle Tick / Decel Pop Fix + Big-Cam 454 Race V8 Preset
- `src/engine.hpp` (`step_coupled`): Replaced the hard `ex.mdot_left_in > 0.005f` threshold on the choked blowdown jet with a smooth attack/release envelope (`blowdown_env_`, `0.25 ms` attack / `1.8 ms` release), eliminating the idle tick and decel threshold-crossing pops.
- `src/engine.hpp`, `src/audio.hpp`, `src/main.cpp`: Restored the `650–8,500 Hz` blowdown presence (`7800.0f` jet gain, `+3.0 dB` shelf above `900 Hz`, `8,200 Hz` LP, `0.12f` `x_steep`, `40000.0f` base divisor).
- Added `CrankCadence::BIG_BLOCK_454_V8` (`RACE_454_V8_SPEC`: `4.250" x 4.000"`, `11.5:1`, `308 deg` duration, `86 deg` overlap, `1-8-4-3-6-5-7-2` cross-plane dual-bank firing into `2.5"` straight collectors), selectable via `[E]` in the UI.
- Verified (`--verify`, `--diag`, `--wav sim_idle.wav 4.0`, `compare_spec.py`): `conservation_error = 1.164e-07`, Idle `Audio = 0.313–0.330`, `ZC = 154–229 Hz`, WOT `Audio = 0.360–0.674`, `Crest Factor = 12.73 dB (4.33x)`, `cb = 2141–2596 us`.

## Low-Resonance Pipe & 145 Hz Notch Pass
- `src/gas_dynamics.hpp` (`compute_open_end_ange`): Reduced LF open-end reflection from `0.50f` to `0.42f` (`f_refl = 800.0f Hz`) to cut standing-wave ringing between firings while preserving scavenging and shock crest.
- `src/audio.hpp` (`ApertureLP1800`): Added a `-4.5 dB` peaking notch at `145 Hz` (`Q = 1.5`) to tame the 1st quarter-wave pipe standing-wave resonance.
- Verified (`--verify`, `--diag`, `--wav sim_idle.wav 4.0`, `compare_spec.py`): `conservation_error = 4.958e-09`, `Crest Factor = 18.56 dB (8.47x)`, `120–250 Hz = -7.34 dB`, `250–600 Hz = -3.38 dB`, `600–1,500 Hz = -8.93 dB`, Idle `Audio = 0.094–0.299`, WOT `Audio = 0.341–0.588`, `cb = 2930–3152 us`.

## Loudness +6 dB & 550–4,800 Hz Spike Boost (Zero >5.2 kHz Squeak)
- `src/engine.hpp` (`step_coupled`): Replaced hard `0.005f` gate with smooth `blowdown_env_` (`0.20 ms` attack / `1.5 ms` release) and capped choked blowdown jet to `600–4,800 Hz` (`7200.0f` gain).
- `src/audio.hpp` (`ApertureLP1800` & `next_stereo_sample`): `65 Hz` HP -> `-4.5 dB` notch at `145 Hz` -> `+4.5 dB` shelf above `550 Hz` -> `5,200 Hz` LP, with `26000.0f` base divisor (`rpm_scale` exp `0.55f`, `load_scale` `0.22f`).
- Verified (`--verify` & `--diag`): `conservation_error = 4.958e-09`, Idle `Audio = 0.227–0.665`, WOT `Audio = 0.645–0.933` (zero `0.960` clipping), `cb = 3181–3384 us`.

## Low-Reflection Open-End Pass (k=0.22f @ 800 Hz)
- `src/gas_dynamics.hpp` (`compute_open_end_ange`): Reduced LF open-end reflection from `0.36f` to `0.22f` (`f_refl = 800 Hz`) so standing-wave energy decays ~14 dB per bounce instead of ringing into a decel `whappppppp`.
- Verified (`--verify`, `--diag`, `--wav sim_idle.wav 4.0`, `compare_spec.py`): `conservation_error = 6.698e-08`, `Crest Factor = 15.26 dB (5.79x)`, Idle `Audio = 0.144–0.209`, `ZC = 109–187 Hz`, WOT `Audio = 0.402–0.811`, Decel `Peak = 0.898 -> 0.329 -> 0.147`, `cb = 2021–2090 us`.

## 16-Gauge Steel Pipe Shell + Puff Blowdown Jet
- `src/engine.hpp` (`step_coupled`): Included the choked blowdown jet (`600–4,800 Hz` bandpass) in `SINGLE-PUFF` mode (`!engine_mode`) so manual puffs have real high-pressure valve shear.
- `src/audio.hpp` (`SteelPipeShell`): Added a fast-decaying 2-mode 16-gauge steel drag-pipe wall shell resonator (`980 Hz` at `Q = 7.5`, `2,350 Hz` at `Q = 9.0`) mixed ahead of `ApertureLP1800` for metallic pipe bark instead of hollow PVC thump.
- Verified (`--verify`, `--diag`, `--wav sim_idle.wav 4.0`, `compare_spec.py`): `conservation_error = 6.698e-08`, `Crest Factor = 15.56 dB (6.00x)`, `600–1,500 Hz = -13.93 dB`, Idle `Audio = 0.151–0.218`, WOT `Audio = 0.415–0.830`, `cb = 2882–3299 us`.

## Steel-Pipe Decay (`0.29f`) & Switchable 90° Cross-Plane V8 (350 ci)
- **Open-End Decay (`src/gas_dynamics.hpp`)**: Set `f_refl = 720.0f` and LF reflection to `0.29f` (`R = -0.29`) for natural `10–14 ms` steel-pipe body without idle-gap drone.
- **Steepening & Steel-Header EQ (`src/audio.hpp`)**: Added pre-LP asymmetric steepening (`x_steep`) ahead of `12,000 Hz` `ApertureLP1800` with `+2.5 dB` at `360 Hz` (`Q = 1.1`), `+2.0 dB` at `1,850 Hz` (`Q = 1.8`), `-7.0 dB` at `145 Hz`, and `0.76f` (`V8`) / `1.35f` (`V-Twin`) `rpm_scale` calibration.
- **90° Cross-Plane V8 Preset (`src/engine.hpp`, `src/main.cpp`)**: Added `[1]` (`HARLEY_45` 1,340 cc, `0.86 m` / `1.08 m`, `44.5 mm` ID) and `[2]` (`CROSSPLANE_V8` 5.7 L / 350 ci, `101.6 x 88.4 mm`, `1-8-4-3-6-5-7-2`, `EVO = 128°`, `EVC = 368°`, dual `1.45 m` / `63.5 mm` ID pipes).
- **Verified (`--verify` & `--diag`)**: `conservation_error = 5.052e-08`; Harley Idle `0.335–0.421`, WOT `0.474–0.867`, `cb = 2964–3159 us`; V8 Idle `0.403–0.419`, WOT `0.563–0.662`, `cb = 3266–3407 us`.

## 7–9 ms Blowdown Slug, Smoothed Mass-Flux Acceleration & 3.6 kHz Roll-Off
- **Blowdown Pulse Width (`src/engine.hpp`)**: Set `HARLEY_SPEC.evo_deg = 136.0f`, `evc_deg = 368.0f`, `sin^1.10` exhaust cam ramp, and `6.5 bar` (`~95 psi`) `8.0 ms` single-puff charge with smooth blowdown-jet envelope (`0.40 ms` attack / `2.2 ms` release).
- **Mass-Flux Acceleration & Open-End (`src/gas_dynamics.hpp`)**: Added `1,050 Hz` 1-pole smoothed `dflux_dt_lp_` (no `dp_dt` clicks), `p_rad = 0.28f * dp + 0.24f * tail.rho * cell_a * tail.u + 5.5f * a_pipe * dflux_dt_lp_next`, and `0.18f` LF reflection (`f_refl = 650.0f Hz`).
- **Natural Acoustic Roll-Off (`src/audio.hpp`)**: Set `55 Hz` 2nd-order HP, `+2.5 dB` `180 Hz` body EQ (`Q = 1.1`), `3,600 Hz` 1st-order + 2nd-order open-air LP, and `0.55f` `rpm_scale` (`30000.0f` V-Twin / `14500.0f` V8).
- **Verified (`--verify` & `--diag`)**: `conservation_error = 1.236e-07`; Harley Idle `0.406–0.421`, WOT `0.480–0.554`, `cb = 2927–3069 us`; V8 Idle `0.327–0.360`, WOT `0.453–0.952`, `cb = 3271–3338 us`.

## Reverted to `16-Gauge Steel Pipe Shell + Puff Blowdown Jet` + Switchable 350 V8
- Reverted `src/gas_dynamics.hpp` (`f_refl = 800 Hz`, `0.22f` LF reflection, `p_rad = 0.82f * dp + 0.14f * rho * a * u`, removed `dflux_dt_lp_`), `src/engine.hpp` (`EVO = 132°`, `EVC = 364°`, `s * sqrt(s)`, `4.8 bar` / `6.5 ms` puff), and `src/audio.hpp` (`65 Hz` HP, `+4.5 dB @ 550 Hz`, `5,200 Hz` LP, `-8.5 dB @ 145 Hz`, `-4.5 dB @ 430 Hz`, `SteelPipeShell`, `0.55f` `rpm_scale`, `26000.0f` V-Twin / `28000.0f` V8).
- Kept switchable `90° Cross-Plane V8 (5.7 L / 350 ci)` preset on `[2]` (`[1]` for Harley 1,202 cc V-Twin).
- Verified (`--verify` & `--diag`): `conservation_error = 6.698e-08`; Harley Idle `0.151–0.219`, WOT `0.415–0.830`, Decel `0.929 -> 0.348 -> 0.152`; V8 Idle `0.317–0.351`, WOT `0.474–0.763`.

## Deterministic Fuel/O2 Species Advection & Emergent Decel Afterfire
- **Species Advection (`src/gas_dynamics.hpp`)**: Added conserved `rho_fuel` and `rho_o2` (`0.232f * RHO_AMB` ambient) to `Cell`, advected across faces by upwind donor-cell mass fraction × `F_rho` in both RK2 stages, with tailpipe reversion pulling ambient air (`Y_fuel = 0.0f`, `Y_o2 = 0.232f`).
- **Overrun Misfire & Fuel Carryover (`src/engine.hpp`)**: Tracked cylinder `fuel_mass` and `o2_mass` with idle/pilot fuel metering during closed-throttle vacuum, computing `phi` and `residual_frac` at `IVC` (`burn_efficiency` drops to `0.14f` when `phi > 1.55f || residual_frac > 0.36f`, vs ~97% fuel consumption in normal combustion).
- **Dynamic Wall Heating & Auto-Ignition (`src/gas_dynamics.hpp`)**: Tracked dynamic `t_wall` (`450 K -> 880 K` under hot flow, cooling on decel) and stoichiometric in-pipe reaction (`tau_burn = 1.8 ms`, `Q_LHV = 43.0e6 J/kg`, `eta = 0.55f`) when `Y_fuel > 0.008f`, `Y_o2 > 0.035f`, and `0.65f * T_gas + 0.35f * t_wall > 740.0f`.
- **Verified (`--verify` & `--diag`)**: `conservation_error = 6.698e-08`; Harley Idle `Audio = 0.207–0.420`, `cb = 3244–3425 us`, WOT `0.475–0.795`, emergent decel overrun pops at `DECEL#7/#8/#10` (`0.240 / 0.263 / 0.481`); V8 Idle `0.364–0.371`, WOT `0.421–0.653`.

## Reverted Fuel/O2 Pass & Compression Ratio `9.0:1 -> 10.2:1` + Live UI Slider (`8.0:1–13.5:1`)
- Reverted the fuel/O2 species advection and in-pipe auto-ignition pass from `src/gas_dynamics.hpp` and `src/engine.hpp`.
- Updated `HARLEY_SPEC.comp_ratio` in `src/engine.hpp` from **`9.0:1`** (`9.0f`) to **`10.2:1`** (`10.2f`) and wired dynamic `compression_ratio` through `CylinderUnit::volume_at_deg()` (`V_c = V_disp / (CR - 1.0f)`), `pressure_pa()`, `instantaneous_torque_nm()`, `step_thermo()`, and `AudioEngine`.
- Added an interactive **Compression Ratio slider (`8.0:1` to `13.5:1`)** in `src/main.cpp` (mouse drag + `[-]` / `[=]` keys).
- **Verified (`--verify` & `--diag` at `10.2:1` CR)**: `conservation_error = 6.698e-08`; Harley PeakF/R `15.5–16.3 bar` idle / `43.3–44.5 bar` WOT (up from `14.7 / 40.9 bar` at `9.0:1`), WOT `Audio = 0.567–0.840` (`< 0.88`), `cb = 2990–3461 us`; V8 Idle `0.317–0.351`, WOT `0.474–0.763`, `cb = 3262–3328 us`.

## Quarter-Wave Chevron & 99-111 Hz Tail Suppression (`src/gas_dynamics.hpp`)
- **Exit flare**: smooth +22% area-taper impedance match over the final 6 cells of `GasPipe` (implemented as a mass-conserving graded flow-resistance, `flare_taper()`); open-end reflection fixed at `p_refl = 0.12f` / `f_refl = 620.0f` (preset overrides in `configure()` ignored).
- **Wall heat transfer**: `H_CONV` x 0.30 (-70%).
- **Sub-threshold damping**: `0.9985f` on `(p - P_AMB)` and `u` per step when `|u| < 15 m/s` (applied per 48 kHz physics step; the engine runs at 48 kHz, not 96 kHz).
- **Verified**: `--verify` conservation_error = 6.811e-08 (< 1e-6). V8 Idle 0.351-0.400, WOT 0.352-0.454 (< 0.86); Harley WOT 0.385-0.633. cb ~3.0-3.8 ms (varies with machine load; 3.4 ms in quiet runs).
- **Caveat**: Harley idle peak dropped to ~0.085-0.097 (target 0.36-0.46 not met) because the damping also removes idle pipe ringing; the V8 meets it.

## Straight-Pipe Resonance Restore (`src/gas_dynamics.hpp`, `src/engine.hpp` presets)
- Removed the prior flare, sub-threshold damping and `H_CONV` cut (convection back to 55 W/m^2K); `MU_EFF = 0.008f`.
- Open-end reflection `p_refl = 0.23f` with `f_refl = 760 Hz` (Evo V-Twin) / `520 Hz` (V8), set via the `configure()` calls in `engine.hpp`.
- Not applicable to this tree: closed-valve `0.68f` factor, velocity-dependent viscosity, `dflux_dt` monopole, 3-tap anti-click filter, tanh zero-crossing, C2 valve ramp, governor and the 12 kHz/90 Hz audio chain do not exist here; `audio.hpp` left untouched (65 Hz HP / 5,200 Hz LP Harley, 42 Hz / 7,500 Hz V8).
- Verified: `--verify` error 1.3e-08. Harley idle 0.124-0.146, WOT 0.573-0.850; V8 idle 0.259-0.338, WOT 0.404-0.567; cb 3.0-3.7 ms (load dependent). Idle target 0.38-0.46 not met.

## Idle Gain, Valve Seating Ramp & Smooth Decel Drag
- **`audio.hpp`**: filters untouched; added an RPM-gated idle make-up gain (`+0.7` Harley, smoothstep-faded out by ~1,500 RPM) and a flat `1.28x` V8 gain; limiter and `rpm_scale` unchanged.
- **`engine.hpp` valve seating**: exhaust lift now multiplied by a C2 smootherstep envelope over the first/last 5 deg of the opening window (`seating_envelope()`).
- **`engine.hpp` decel catch**: overrun pump drag fades in/out with smoothstep over 1,000-1,250 RPM instead of a hard step at 1,050 RPM (no torque lurch on landing at idle); no separate idle governor exists in this tree.
- **Verified**: `--verify` 1.3e-08. Harley idle 0.32-0.49, WOT up to 0.81; V8 idle 0.34-0.43, WOT up to 0.74; cb 2.0-2.6 ms.

## Click Removal, Manual Gearbox/Clutch & Idle/Overrun Gain Trim
- **Anti-click**: `gas_dynamics.hpp` open-end/junction ghost temperature now blends outflow/inflow with `0.5*(1+tanh(0.5*u))` (no hard `u>=0` branch); radiated pressure passes a 3-tap 0.25/0.50/0.25 filter (applied once per physics step in `step_segment`). `audio.hpp` smooths rpm_scale, load, idle make-up and overrun gains per sample (tau 2 ms). No fuel-carryover/auto-ignition exists in this tree, so there was nothing to gate below 1,650 RPM.
- **Drivetrain** (`engine.hpp`, `main.cpp`): Harley 5-speed (3.24/2.21/1.59/1.23/1.00, primary 1.44, final 2.19, 360 kg) and V8 6-speed (2.66/1.78/1.30/1.00/0.74/0.50, final 3.73, 1,650 kg); progressive tanh-slip clutch, locked mode with I_total = I_fly + m r^2/G^2, rolling + aero road load. Keys Z/X shift, N neutral, hold C or Shift for clutch; on-screen buttons and Gear/Clutch%/MPH readout.
- **Gain**: Harley idle boost faded out by 1,350 RPM and 0.82x closed-throttle overrun trim (2,200 -> 1,600 RPM blend). The new filter/tanh lowered idle ~35% and WOT peaks hit the 0.960 ceiling, so the idle make-up is +1.35 (not +0.45) and the limiter is now knee 0.72 / ceiling 0.86 (hard max 0.86).
- **Verified**: `--verify` 2.6e-07; Harley idle 0.341-0.376, WOT <= 0.860, decel/shift peak <= 0.86, zero clips; V8 idle 0.340-0.466, WOT <= 0.858; cb 2.0-2.4 ms. `--diag` now also runs free-rev decel to idle and a 2nd->3rd in-gear pull + upshift on both presets. Caveat: no idle governor, so a V8 dump-launch dips RPM to ~450.

## Idle Governor, Rev Limiter & Decel Rework
- **Problem found**: V8 reached 7,000-10,000 RPM (no rev limit), idle sat at 1,100-1,200 RPM, and V8 decel dropped 6,000 -> 500 RPM in ~0.5 s (the "hard transition to idle").
- **engine.hpp**: closed-throttle idle governor (Harley 900 RPM, V8 780 RPM, smooth fade-in), smooth soft rev limiter (Harley 5,800 / V8 6,400), V8 inertia 0.55 kg m^2 with lighter friction (130 + 0.10w + 0.00012w^2), pump drag x0.3, idle bypass tuned.
- **audio.hpp**: V8 gain 1.28 -> 1.00, Harley idle boost +1.10. 
- **Result**: Harley idle 887-1036 RPM (peaks 0.30-0.43), V8 idle ~885 RPM (peaks 0.45-0.47), WOT <= 0.854 / 0.717, decel takes ~1.4 s (V8) / ~2.3 s (Harley). `--verify` passes. Not verified by ear: Harley tone and V8 idle lope.

## V8 Lope, Drone Removal & Catch-Only Idle Governor (from Spectrogram Analysis)
- **Catch-only idle governor (src/engine.hpp)**: Changed idle governor from bidirectional (idle_target - rpm, which added +120 Nm braking right above idle and caused a hard slam from 6,000 -> 500 RPM in 0.5 s) to catch-only (std::max(idle_target - rpm, 0.0f)), with smooth V8 friction (160 + 0.08w + 0.0001w^2) and j_flywheel = 0.420.
- **V8 choppy idle & drone removal (src/engine.hpp, src/audio.hpp)**: Shortened V8 pipes to 1.85/1.92 m with open_refl_k = 0.10f (380 Hz) to eliminate the 46 Hz / 146 Hz organ-pipe drone; added cammy-overlap cycle-to-cycle scatter (up to +-16.5% below 1,200 RPM / closed throttle) for genuine cross-plane chop; removed the +5.0 dB @ 110 Hz resonant bump and thin steel_shell_ ring on V8 (36 Hz HPF / 4,200 Hz LPF).
- **V-Twin idle artifact cleanup (src/engine.hpp, src/audio.hpp)**: Set Harley open_refl_k = 0.16f (720 Hz) to suppress the faint 87-111 Hz idle drone band and widened IDLE_EXTRA_HARLEY fade (950 -> 1,650 RPM) to smooth idle/rev transitions.
- **Verified**: --verify conservation_error = 2.641e-07 (< 1e-6); zero clips across all idle/WOT/decel/shift tests (EVO WOT <= 0.860, V8 WOT <= 0.688).

## Harley Straight-Pipe Idle Resonance & Potato-Potato Restore
- **Harley pipe & idle (src/engine.hpp, src/audio.hpp)**: Restored Harley open_refl_k = 0.23f (760 Hz) for full straight-pipe resonance, tuned Harley idle bypass to  .014f and base friction to 29.0f for ~828-996 RPM potato-potato lope, and set IDLE_EXTRA_HARLEY fade to 880 -> 1,480 RPM.
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle 828-996 RPM ( .318-0.822), WOT  .525-0.858, decel   clips; V8 untouched (1,018-1,035 RPM idle, WOT  .657-0.688).

## Smooth Valve Flow Transition & Idle Pop/Tick Cleanup
- **Valve flow cusp (src/gas_dynamics.hpp)**: Replaced the hard p_cyl > cell0.p / cell0.p > p_cyl branch in compute_valve_flow() with a smooth 	anh(dp / 1500.0f) area/temperature blend and sqrt(m2 + 1e-4f) - 1e-2f Mach regularization, eliminating the 3x Cd jump and sqrt(0) infinite-slope cusp on exhaust flow reversals.
- **Idle spike trim (src/audio.hpp, src/engine.hpp)**: Reduced IDLE_EXTRA_HARLEY from 1.45f to  .75f and tightened idle cycle-to-cycle scatter (ar_amp = 0.025f + 0.045f * lope_w), stopping individual idle strokes from hitting the  .860 limiter ceiling.
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle 911-927 RPM ( .404-0.680, dS = 0.061-0.117), WOT  .520-0.859,   clips; V8 idle 1,011-1,026 RPM ( .450-0.465), WOT  .663-0.699,   clips.

## Open Top-End Filter Voicing (src/audio.hpp)
- Opened ApertureLP1800 LPF from 5,200 -> 9,500 Hz on Harley (keeping +4.5 dB > 550 Hz presence shelf) and from 4,200 -> 7,500 Hz with flat  .0 dB high-shelf (up from -2.5 dB) on V8.
- **Verified**: --verify conservation_error = 2.641e-07; Harley WOT  .521-0.859, V8 WOT  .667-0.701,   clips across all idle/WOT/decel/shift runs.

## Valve-Tick Noise Softening & Underwater Mid-Scoop Fix (src/engine.hpp, src/audio.hpp)
- **Valve-tick burst (src/engine.hpp, src/audio.hpp)**: Softened lowdown_env_ attack from  .20 ms to 1.50 ms, reduced jet_gain (7200 -> 2200 Harley, 600 -> 220 V8) and jet_bp_lp_ (4800 -> 3000 Hz), and toned down SteelPipeShell ( .38/0.22 -> 0.16/0.08) to remove the sharp metallic/white-noise tick on EVO.
- **Underwater idle scoop (src/audio.hpp)**: Eased Harley 145 Hz (-8.5 -> -3.5 dB) and 430 Hz (-4.5 -> -1.5 dB) peaking cuts so low-energy idle puffs retain full low-mid body instead of sounding hollow/underwater.
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle 911-927 RPM ( .464-0.765), WOT  .612-0.860; V8 idle 1,011-1,026 RPM ( .453-0.469), WOT  .667-0.701;   clips.

## Harley HF Tick & 145 Hz Burble Removal (from Idle Spectrogram)
- **HF tick (src/audio.hpp)**: Removed the 2,350 Hz (Q=9) mode from SteelPipeShell ( .08f * y1 only) and set Harley LPF to 5,800 Hz (down from 9,500 Hz) to strip the vertical HF spike hairlines while keeping top-end presence.
- **Idle burble (src/engine.hpp, src/audio.hpp)**: Set Harley open_refl_k = 0.185f (740 Hz) and -7.0 dB @ 145 Hz EQ to tame the beating 95/120/145 Hz dual-pipe burble band at idle.
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle 911-927 RPM ( .254-0.502), WOT  .709-0.860,   clips; V8 untouched (  clips).

## Harley Idle Decay, Jet-Ramp & Cadence Steady (src/engine.hpp, src/gas_dynamics.hpp, src/audio.hpp)
- **Pipe resonance decay**: Set Harley open_refl_k = 0.17f (760 Hz) and added  .9988f sub-threshold rest damping (|u| < 12.0 m/s, gated on efl_hz > 500 Hz so V8 is untouched), letting 85-130 Hz ring decay cleanly between 315/405 firing pairs; adjusted IDLE_EXTRA_HARLEY = 3.80f (880 -> 1,480 RPM fade) to hold idle peaks at  .31-0.39.
- **Jet-noise ramp (src/engine.hpp)**: Ramped Harley jet_gain smoothly from 1,200.0f at closed-throttle idle up to 7,200.0f above 1,400 RPM / throttle opening, removing the 600 Hz idle chuff/tick dashes while keeping full blowdown bark under throttle.
- **Steady idle cadence (src/engine.hpp)**: Tightened ar_amp combustion scatter to  .015f + 0.045f * lope_w for steady consecutive 315/405 pairs without slow surging.
- **Verified**: --verify conservation_error = 5.274e-08 (< 1e-6); Harley idle  .311-0.393, WOT  .497-0.860, decel  .807,   clips; V8 metrics untouched (  clips).

## Harley Evo Crisp Steel-Pipe Ring & Morse-Code Tick Removal (src/engine.hpp, src/gas_dynamics.hpp, src/audio.hpp)
- **Jet-noise idle gate (src/engine.hpp)**: Set jet_gain = 0.0f when pm < 1450.0f || eff_throttle < 0.08f, ramping smoothly to 950.0f above 2,500 RPM WOT with 1,600 Hz HPF, eliminating idle static ticks.
- **Crisp steel-pipe ring (src/engine.hpp, src/gas_dynamics.hpp)**: Removed the  .9988f sub-threshold rest damping and set Harley p_refl = 0.24f / _refl = 880.0f (V8 untouched).
- **Mud cleanup & top-end (src/audio.hpp)**: Raised Harley Butterworth HPF 65 -> 82 Hz and LPF 5,800 -> 10,500 Hz, set IDLE_EXTRA_HARLEY = 0.30f (fading by 1,350 RPM), and kept  .82x overrun trim above 2,200 RPM.
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle  .376-0.475 (dS = 0.046-0.059), WOT  .427-0.851, decel  .445,   clips; V8 metrics untouched (  clips).

## Frequency-Dependent Open-End Z_rad, Overlap C2 Ramp, 0.15 mm Valve Blend & EQ Presence
- **Short 100 Hz tail & upper harmonic ring (src/gas_dynamics.hpp, src/engine.hpp)**: Added 180 Hz sub-band relaxation (dp_sub_refl_) in compute_open_end_ange() so < 180 Hz decays cleanly without stacking, while raising _refl to 1,350 Hz (Harley) and 1,150 Hz (V8) at p_refl = 0.25f for crisp 300-1,300 Hz metallic header ring.
- **Overlap & valve-seat tick elimination (src/engine.hpp, src/gas_dynamics.hpp)**: Applied a 5.0 deg C2 seating_envelope to intake_lift_m() (IVO/IVC) and blended compute_valve_flow() linearly over the first  .15 mm of lift (lpha_seat) between closed-wall and open-orifice flux.
- **EQ presence & throttle-driven rasp (src/audio.hpp, src/engine.hpp)**: Raised Butterworth HPF to 92 Hz (Harley) / 72 Hz (V8), LPF to 13,500 Hz, added +4.0 dB @ 2,200 Hz (Q=0.9) presence peaking EQ, set IDLE_EXTRA_HARLEY = 2.60f (950 -> 1,350 RPM fade), and gated jet_pa strictly to  .0f at closed-throttle idle (1,200-8,500 Hz, pr^2 scaling under throttle).
- **Verified**: --verify conservation_error = 2.325e-08; Harley idle  .298-0.402 (lope  .623), WOT  .532-0.860, decel  .546,   clips; V8 idle  .377-0.387, WOT  .390-0.694, decel  .854,   clips.

## Axial Pipe Temperature Gradient, 0.13f Reflection & Continuous Cubic Jet Rasp
- **Axial temperature gradient & lower reflection (src/gas_dynamics.hpp, src/engine.hpp)**: Added load-dependent axial wall temperature gradient (680 -> 380 K at idle up to 1,050 -> 560 K under load) and 1.5x Darcy friction to disperse PVC comb harmonics, lowered p_refl to  .13f (_refl = 900 Hz Harley / 800 Hz V8).
- **Rev volume dip & EQ (src/audio.hpp)**: Removed +4.0 dB @ 2,200 Hz peaking EQ, set IDLE_EXTRA_HARLEY = 0.12f (900 -> 1,800 RPM fade) with Harley ase_div = 12,800.0f so cracking the throttle increases volume smoothly ( .24-0.40 -> 0.67-0.86), and set 80 Hz (Harley) / 68 Hz (V8) HPF, 14,000 Hz LPF, and +2.5 dB > 4,800 Hz high-shelf.
- **Continuous cubic blowdown rasp (src/engine.hpp)**: Removed the hard throttle gate on jet_pa, driving it continuously from cubic blowdown pressure ratio (pr_excess^3, 1,500-8,500 Hz, jet_gain = 1,600f Harley / 2,200f V8); reverted intake_lift_m() to sin^2 while keeping the  .15 mm valve-seat blend.
- **Verified**: --verify conservation_error = 9.229e-08; Harley idle  .243-0.400, WOT  .670-0.860, decel  .427; V8 idle  .395-0.417, WOT  .453-0.654, decel  .860;   clips across both presets.

## Rijke-Tube 100 Hz Limit-Cycle Elimination & Cold-Steel N-Wave Shock Crispness
- **Eliminated 100 Hz Rijke-tube limit cycle (src/gas_dynamics.hpp)**: Removed the axial 680->380 K wall temperature gradient (reverted to passive T_WALL = 420.0f K, H_CONV = 18.0f) and added smooth C^2-gated radiation-resistance rest damping (	au = 2.5 ms for |u| < 22 m/s, |dp| < 9,000 Pa), decaying a single puff cleanly to 	ail_dp = 0.1 Pa / 	ail_u = 0.00 m/s within  .30 s.
- **Cold-steel N-wave shock crispness (src/gas_dynamics.hpp, src/engine.hpp)**: Lowered MU_EFF to  .0035f, tightened the 3-tap derivative smoother to [0.125f, 0.75f, 0.125f], set p_refl = 0.08f (_refl = 1,400 Hz), and added nonlinear positive shock-edge wave steepening ( .35 * shock_edge * min(shock_edge / 2500, 1.5)) in step_coupled().
- **Clean audio voicing (src/audio.hpp)**: Removed idle make-up boost (IDLE_EXTRA_HARLEY = 0.0f), set 85 Hz (Harley) / 68 Hz (V8) Butterworth HPF, 15,500 Hz LPF, +3.5 dB > 4,200 Hz high-shelf, and calibrated ase_div (11,800f Harley / 38,000f V8).
- **Verified**: --verify conservation_error = 4.995e-08; SINGLE-PUFF DECAY 250-300ms = 0.001413 (	ail_dp = 0.1 Pa); Harley idle  .236-0.366, WOT  .860, decel  .659; V8 idle  .469-0.475, WOT  .576-0.716;   clips.

## Steel-Pipe Body Restore & Removal of Synthetic shock_edge^2 Click
- **Pure 1D pipe reflection (src/engine.hpp)**: Removed the synthetic  .35 * shock_edge^2 squaring in step_coupled() (eliminating the  -18 kHz cap-gun click pillars) and restored open-end reflection p_refl = 0.17f (_refl = 980 Hz) for Harley and  .16f (860 Hz) for V8, keeping gas_dynamics.hpp rest-damping untouched.
- **Audio voicing & idle calibration (src/audio.hpp)**: Lowered the 4,200 Hz high-shelf from +3.5 dB to +1.0 dB, set Butterworth LPF to 11,500 Hz and HPF to 80 Hz (Harley) / 65 Hz (V8), and calibrated IDLE_EXTRA_HARLEY = 1.25f and V8 base_div = 31,000.0f.
- **Throttle-driven rasp (src/engine.hpp)**: Kept jet_pa = 0.0f at closed-throttle idle, scaling smoothly with quadratic blowdown pressure ratio (pr_excess^2) as the throttle opens.
- **Verified**: --verify conservation_error = 4.995e-08; SINGLE-PUFF DECAY 250-300ms = 0.000007 / 300-400ms = 0.000008; Harley idle  .328-0.379, WOT  .857-0.860, decel  .415; V8 idle  .386-0.390, WOT  .461-0.645, decel  .837;   clips.

## Reverted 7 Versions (back to Valve-Tick Noise Softening & Underwater Mid-Scoop Fix)
- Restored src/gas_dynamics.hpp (H_CONV = 55.0f, T_WALL = 450.0f, MU_EFF = 0.008f, [0.25, 0.50, 0.25] 3-tap filter, removed rest-damping/sub-band relaxation/0.15 mm valve blend), src/engine.hpp (760 Hz / 0.23f Harley, 380 Hz / 0.10f V8, jet_gain = 2200/220 @ 600-3000 Hz, ar_amp = 0.025 + 0.045 * lope_w), and src/audio.hpp (65/36 Hz HPF, 9500/7500 Hz LPF, -3.5 dB @ 145 Hz, -1.5 dB @ 430 Hz, IDLE_EXTRA_HARLEY = 0.75f).
- **Verified**: Exact match to Valve-Tick Noise Softening & Underwater Mid-Scoop Fix (conservation_error = 2.641e-07; Harley idle  .464-0.765, WOT  .612-0.860; V8 idle  .453-0.469, WOT  .667-0.701;   clips).

## Reverted 2 More Versions (back to Smooth Valve Flow Transition & Idle Pop/Tick Cleanup)
- Restored src/engine.hpp (lowdown_env_ attack  .20 ms, jet_gain = 7200/600 @ 600-4800 Hz) and src/audio.hpp (5,200 Hz Harley LPF, -2.5 dB > 2,200 Hz V8 shelf, -8.5 dB @ 145 Hz, -4.5 dB @ 430 Hz, SteelPipeShell  .38/0.22).
- **Verified**: Exact match to Smooth Valve Flow Transition & Idle Pop/Tick Cleanup (conservation_error = 2.641e-07; Harley idle  .404-0.680, WOT  .520-0.859; V8 idle  .449-0.465, WOT  .663-0.699;   clips).

## A/B Diagnostic: Harley Direct Open-Port Exhaust (Zero Pipes, Zero Noise)
- **Open-port bypass (src/engine.hpp, src/gas_dynamics.hpp)**: Exposed GasPipe::compute_valve_flow() publicly and vented Harley exhaust valves directly to Cell::ambient() (P_AMB, T_AMB), radiating monopole 22.0f * dQ_port/dt with jet_pa = 0.0f; V8 preset untouched.
- **Uncolored audio (src/audio.hpp)**: Set Harley to 45 Hz HPF / 14,000 Hz LPF with zero EQ, zero waveshaper, zero IDLE_EXTRA_HARLEY ( .0f), and calibrated ase_div = 1,450.0f (load_scale 1.35f on Harley).
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle  .343-0.385 (dS = 0.025-0.031, cb = 211-215 us), WOT  .613-0.856,   clips; V8 untouched (  clips).

## A/B Open-Port Source Blend: 0.35 dQ_port/dt + 0.65 AC Q_port Slug
- **Blended monopole (src/engine.hpp)**: In Harley open-port mode (!is_v8), computed Q_port = mdot_exh / RHO_AMB, passed Q_port through a 35 Hz 1st-order HPF (q_ac), and blended  .35f * (22.0f * dQ_vol/dt) + 0.65f * (16,000.0f * q_ac) with jet_pa = 0.0f; V8 preset untouched.
- **Uncolored audio (src/audio.hpp)**: Kept 45 Hz HPF / 13,500 Hz LPF, zero EQ, zero waveshaper, zero idle boost ( .0f), and calibrated ase_div = 675.0f (load_scale 1.50f).
- **Verified**: --verify conservation_error = 2.641e-07; Harley idle  .365-0.416 (dS = 0.014-0.016, cb = 200-230 us), WOT  .762-0.860, decel  .807,   clips; V8 untouched (  clips).

## 100% Pure-Physics 1D Pipe + Monopole Radiation Baseline (Harley & V8)
- **Zero synthetic generators (src/engine.hpp)**: Re-enabled Harley 1D pipe_f/pipe_r ( .17f @ 950 Hz, V8  .16f @ 840 Hz), removed jet_pa, lowdown_env_, shock_edge^2, and SteelPipeShell ( .0f), and radiated pure  .35f * (22.0f * dQ_tip/dt) + 0.65f * (16,000.0f * AC_35Hz(Q_tip)) on both presets.
- **Pure Euler solver (src/gas_dynamics.hpp)**: Passive T_WALL = 450.0f K / H_CONV = 55.0f, MU_EFF = 0.0065f,  .15 mm smooth valve-seat blend (lpha_seat), [0.20, 0.60, 0.20] 3-tap smoother, zero rest-damping hacks.
- **Transparent mic passband (src/audio.hpp)**: Removed all EQ notches/bumps/shelves, waveshaping (x_steep = x_pre), and idle boost ( .0f), leaving only 65 Hz (Harley) / 55 Hz (V8) Butterworth HPF, 13,500 Hz LPF, and linear gain (ase_div = 13,000f Harley / 27,000f V8, load_scale = 2.20f / 2.10f).
- **Verified**: --verify conservation_error = 1.366e-07; Harley idle  .304-0.543 (cb = 2.3-2.8 ms), WOT  .526-0.809; V8 idle  .341-0.434, WOT  .850-0.860;   clips.

## 3D Stereo Shure SM57 Cardioid Microphone Pair (src/engine.hpp, src/audio.hpp, src/main.cpp)
- **3D tailpipe & stereo capsule geometry (src/engine.hpp, src/audio.hpp)**: Added step_coupled_stereo() returning per-pipe monopole radiation, 3D pipe tip coordinates/exit axes (Harley staggered right-side duals, V8 left/right duals), and a virtual stereo SM57 pair (distance = 1.10 m, ngle = 35 deg, height = 0.65 m,  .24 m capsule spacing) with 1/r attenuation, fractional  / 343 propagation delay (FracDelayLine<2048>), and z = 0 image-source concrete ground bounce ( .80f).
- **Cardioid polar, beaming & proximity (src/audio.hpp)**: Weighted each path by cardioid pickup  .5 * (1 + cos(phi)), pipe ka HF off-axis beaming low-pass (1,800 + 14,000 * cos(theta)^1.5 Hz), and < 120 Hz proximity low-shelf scaling up to +8 dB below  .45 m.
- **SM57 capsule curve, saturation & UI (src/audio.hpp, src/main.cpp)**: Modeled 45 Hz HPF, -2.0 dB @ 420 Hz (Q=1.2), +5.5 dB @ 5,800 Hz (Q=1.4), 14,500 Hz LPF, subtle transformer soft-saturation above  .65, and added real-time **SM57 Dist ( .25-3.50 m)** and **SM57 Ang ( -75 deg)** sliders in the Raylib UI.
- **Verified**: --verify conservation_error = 1.366e-07; Harley idle  .356-0.554, WOT  .477-0.710, decel  .852; V8 idle  .348-0.453, WOT  .500-0.541, decel  .644;   clips.

## 96-Cell CFD Shock Preservation & Outgoing Riemann Characteristic (p+) into 3D SM57
- **96-cell MC solver (src/gas_dynamics.hpp)**: Increased NUM_CELLS from 32 to 96 (2 CFL-safe 1-stage MUSCL-HLL substeps), lowered MU_EFF = 0.0028f, and replaced an_albada_slope() with the sharper Monotonized Central (MC) slope limiter.
- **Outgoing Riemann p+ (src/gas_dynamics.hpp, src/engine.hpp)**: Radiated p_out = (1 - refl_k) * 0.5 * ((p_exit - P_AMB) + rho * c * u) (p_refl = 0.16f, _refl = 900.0f on both presets) through a 30 Hz DC-blocker into the 3D stereo SM57 capsules (jet_pa = 0.0f).
- **Audio & buffer calibration (src/audio.hpp)**: Calibrated ase_div = 750,000f (Harley) / 80,000f (V8) and load_scale = 0.25f / 0.35f, and raised periodSizeInFrames to 1024 (21.3 ms) to accommodate the ~9.5 ms 96-cell callback time without underruns.
- **Verified**: --verify conservation_error = 9.104e-08; Harley idle  .120-0.608 (mostly  .36-0.54), WOT  .344-0.512, decel  .586; V8 idle  .380-0.478, WOT  .565-0.722, decel  .793;   clips; cb = 9.3-9.9 ms.

## 64-Cell Van Leer Solver, MU_EFF = 0.0068f & 3-Cell Spatial Exit Window
- **Van Leer limiter & viscosity (src/gas_dynamics.hpp)**: Set NUM_CELLS = 64 (2 CFL substeps), restored MU_EFF = 0.0068f so the ~90 Hz fundamental decays cleanly between puffs, and replaced the MC limiter with the smooth Van Leer limiter (2*dl*dr/(dl+dr)), eliminating the 11-14 kHz odd-even sawtooth chatter.
- **3-cell spatial exit window (src/gas_dynamics.hpp, src/engine.hpp)**: Computed outgoing Riemann p_out using a [0.25, 0.50, 0.25] spatial average over cells N-3..N-1 (p_refl = 0.16f, _refl = 900 Hz Harley / 820 Hz V8, jet_pa = 0.0f).
- **Gain calibration (src/audio.hpp)**: Calibrated ase_div = 125,000f (Harley) / 48,500f (V8) and load_scale = 0.25f / 0.55f.
- **Verified**: --verify conservation_error = 6.205e-08; Harley idle  .357-0.420, WOT  .335-0.578, decel  .614; V8 idle  .359-0.416, WOT  .476-0.780, decel  .854;   clips; cb ~ 4.0 ms.

## Reverted 2 Versions (back to 3D Stereo Shure SM57 Cardioid Microphone Pair)
- Restored src/gas_dynamics.hpp (NUM_CELLS = 32, MU_EFF = 0.0065f, an_albada_slope, single-step 2-stage RK2), src/engine.hpp (950 Hz / 0.17f Harley, 840 Hz / 0.16f V8,  .35 * dQ_tip/dt + 0.65 * AC_35Hz(Q_tip) monopole radiation), and src/audio.hpp (periodSizeInFrames = 512, ase_div = 13,000f / 17,500f, load_scale = 2.20f / 1.15f).
- **Verified**: Exact match to 3D Stereo Shure SM57 Cardioid Microphone Pair (conservation_error = 1.366e-07; Harley idle  .356-0.554, WOT  .477-0.710, cb = 2.16-2.34 ms; V8 idle  .348-0.453, WOT  .500-0.541, cb = 2.60-2.89 ms;   clips).

## Artifact Cleanup on 3D SM57 Build (src/engine.hpp, src/audio.hpp)
- **Nyquist differentiation hash (src/engine.hpp)**: Added 3-tap [0.25, 0.50, 0.25] smoothing on Q_tip inside pipe_rad() (keeping mdot_right_out exact for mass conservation) and an 8,500 Hz 1-pole LPF on dQ_tip/dt before the SM57 +5.5 dB @ 5,800 Hz presence peak.
- **C1-smooth saturation (src/audio.hpp)**: Adjusted shape_out 	anh divisor ( .28f -> 0.21f) so the soft-saturation knee at  .65 has continuous slope (1.0).
- **Verified**: --verify conservation_error = 1.366e-07; Harley idle  .338-0.511 (cb = 2.17-2.33 ms), WOT  .400-0.570, decel  .846; V8 idle  .350-0.435 (cb = 2.49-2.52 ms), WOT  .449-0.531, decel  .615;   clips.

## Frequency-Dependent ka Open-End Radiation & SM57 Proximity Cap (64-Cell Van Leer)
- **ka open-end radiation (src/engine.hpp)**: Switched both presets from raw p_out to  .82f * d(p_out)/dt_scaled + 0.18f * HP_45Hz(p_out) (with 8,500 Hz LPF on d(p_out)/dt) and set open-end reflection to p_refl = 0.14f / 880 Hz (Harley) and  .13f / 800 Hz (V8), clearing the ~95 Hz organ-pipe drone.
- **64-cell Van Leer solver (src/gas_dynamics.hpp)**: Kept NUM_CELLS = 64 (2 CFL substeps), MU_EFF = 0.0068f, smooth Van Leer slope limiter, and 3-cell [0.25, 0.50, 0.25] spatial exit window for p_out.
- **SM57 proximity & roll-off (src/audio.hpp)**: Capped SM57 proximity low-shelf at +3.0 dB max (down from +8.0 dB), raised capsule HPF from 45 Hz to 70 Hz, and calibrated ase_div = 350,000f (Harley) / 48,500f (V8) with periodSizeInFrames = 1024.
- **Verified**: --verify conservation_error = 6.205e-08; Harley idle  .324-0.503, WOT  .325-0.505, decel  .528; V8 idle  .383-0.400, WOT  .451-0.704, decel  .782;   clips; cb ~ 4.0 ms.

## Real-Time 60s Melodic-Range Spectrogram UI & Lock-Free SM57 Tap
- **Lock-free SM57 audio tap (src/audio.hpp, src/engine.hpp)**: Added SpscAudioTap<65536> pushed from data_callback with zero allocations/locks, set tip-radiation _dq roll-off to 4,200 Hz, set SM57 presence rise to +2.5 dB @ 5,500 Hz, and calibrated ase_div = 260,000f (Harley) / 48,500f (V8).
- **Incremental STFT & 60s GPU ring texture (src/spectrograph.hpp)**: Built MelodicSpectrogram (8192-sample Hann FFT, 2048-sample hop = 23.4375 cols/s, 1408 x 256 RGBA texture = 60.07 s) mapping 35-1,250 Hz logarithmically across a 90 dB Sunset palette with incremental UpdateTextureRec() column uploads and 2-slice UV wrapping.
- **Raylib UI panel & PNG export (src/main.cpp, src/spectrograph.hpp)**: Added the live spectrogram panel with melodic Y-axis labels (35..1250 Hz), -60s..0s X-axis markers, **FREEZE / RESUME** toggle, **SAVE 60s PNG** button, and automatic PNG export on --diag to captures/sm57_melodic_<preset>_<ts>.png.
- **Verified**: --verify conservation_error = 6.205e-08; Harley idle  .316-0.516, WOT  .296-0.489, decel  .472; V8 idle  .360-0.377, WOT  .448-0.674, decel  .755;   clips; cb ~ 4.0 ms.

## Pure Outgoing Riemann p_out_ac & 0.35 m / 45 deg Close-Miked SM57
- **Removed d(p_out)/dt differentiation (src/engine.hpp)**: Radiated 100% pure DC-blocked (35 Hz) outgoing Riemann pressure p_out_ac with p_refl = 0.13f, _refl = 780 Hz (Harley) / 720 Hz (V8), dropping idle ZC from ~2,500-3,500 Hz down to 116-161 Hz (Harley) and 56-67 Hz (V8).
- **Close-miked SM57 & outdoor ground bounce (src/audio.hpp)**: Set default SM57 Distance =  .35 m, Angle = 45 deg, env_mode_ = OpenAirGround ( % shop reverb), restored 45 Hz capsule HPF and up to +6.5 dB <120 Hz cardioid proximity boost, keeping +2.5 dB @ 5,500 Hz presence and ka beaming.
- **Dynamic UI cell label (src/main.cpp)**: Replaced hardcoded 32-CELL / 32 cells labels with aile::NUM_CELLS (64-CELL / 64 cells).
- **Verified**: --verify conservation_error = 6.205e-08; Harley idle  .385-0.451 (ZC = 116-161 Hz), WOT  .320-0.571, decel  .623; V8 idle  .366-0.435 (ZC = 56-67 Hz), WOT  .429-0.794, decel  .841;   clips; cb ~ 4.0 ms.

## Characteristic Open-End Reflection (J- = -R * LP(J+)) & Cooling-Only Wall (Zero 365 Hz Whistle)
- **Characteristic boundary fix (src/gas_dynamics.hpp)**: Replaced p_ghost = tail.p - refl_k * dp_lp (which only relaxed dp and left z * u reflecting with |R| ~ 1.0 at 365/730/1095 Hz) with true characteristic reflection J- = -refl_k * LP(J+) (j_plus = dp + z * u), guaranteeing |R(f)| <= refl_k < 1.0 for both dp and u at all frequencies.
- **Cooling-only wall (src/gas_dynamics.hpp, src/engine.hpp)**: Set T_WALL = 300.0f K and clamped wall heat transfer to std::max(0.0f, cell.t - 320.0f) so the pipe wall only cools hot combustion gas and never heats cold ambient air into a Rijke-tube whistle.
- **Gain calibration (src/audio.hpp)**: Calibrated ase_div = 56,000f (Harley) / 45,500f (V8) after removing the 365 Hz whistle energy.
- **Verified**: --verify conservation_error = 8.863e-08; SINGLE-PUFF RING-DOWN 120-220ms = 0.000007 (-102.0 dB); Harley idle  .360-0.447, WOT  .827-0.860, decel  .702; V8 idle  .385-0.440, WOT  .289-0.840, decel  .858;   clips.

## Restored Steel-Header Resonance (p_refl = 0.42/0.40, MU_EFF = 0.0045, SSP-RK2) & 0.55 m SM57 Balance
- **Pipe resonance & viscosity (src/gas_dynamics.hpp, src/engine.hpp)**: Verified 100% tailpipe-exit radiation with zero cylinder bleed, raised open-end reflection to `p_refl = 0.42f` / `f_refl = 1150 Hz` (Harley) and `p_refl = 0.40f` / `f_refl = 1050 Hz` (V8), and lowered `MU_EFF` from `0.0068f` to `0.0045f` (with ambient-clamped wall cooling).
- **SSP-RK2 stability upgrade (src/gas_dynamics.hpp)**: Replaced Forward Euler (RK1) with adaptive 1-or-2 substep SSP-RK2 (Heun's method, 2 substeps when `max_speed * dt > 0.90f * dx`) so lowering `MU_EFF` to `0.0045f` with `refl_k = 0.42f` does not trigger the `~3 kHz` RK1+MUSCL anti-diffusion instability.
- **SM57 proximity & gain balance (src/audio.hpp)**: Set default `mic_dist_m = 0.55f`, capped `< 120 Hz` proximity bass boost at `+3.5 dB`, kept `OpenAirGround` (`Shop Reverb = 0%`), and calibrated `base_div = 20000.0f` (Harley) / `21600.0f` (V8).
- **Verified**: `--verify` `conservation_error = 1.461e-07`; `SINGLE-PUFF RING-DOWN` `0-30ms = 0.8600 | 30-120ms = 0.06924 | 120-220ms = 0.000003 (-109.0 dB)`; Harley idle `0.376-0.442` (`ZC = 67-75 Hz`), WOT `0.855-0.860`, decel `0.556` (`idle-land 0.379-0.433`); V8 idle `0.400-0.436` (`ZC = 101-109 Hz`), WOT `0.249-0.849`, decel `0.859`; `0` clips across all runs.

## High-Frequency Steel Header Reflection (f_refl = 3.8 kHz) & ka Radiation Tilt (+9 dB > 380 Hz)
- **Header overtone reflection (src/engine.hpp, src/gas_dynamics.hpp)**: Raised `f_refl` to `3800.0f` (`p_refl = 0.36f` Harley / `0.34f` V8) and set `MU_EFF = 0.0042f` so steep EVO shock fronts preserve 1–3.8 kHz steel harmonics.
- **Open-tip `ka` radiation tilt (src/engine.hpp)**: Added `KaRadiationTilt` (1st-order lead-lag `+9 dB` above `380 Hz` cascaded with a `4,800 Hz` LPF) on `p_out_ac` before the 3D SM57 capsules.
- **SM57 gain staging (src/audio.hpp)**: Tuned `base_div = 21500.0f` (Harley) / `24000.0f` (V8) so idle peaks sit at `0.386–0.446` (Harley) and `0.427–0.436` (V8) with WOT capped `<= 0.860` and `0` clips.
- **Verified**: `--verify` `conservation_error = 5.112e-08`; `SINGLE-PUFF RING-DOWN` `0-30ms = 0.8600 | 30-120ms = 0.05806 | 120-220ms = 0.000011 (-97.5 dB, ZC = 1070 Hz)`; Harley idle `0.386-0.446` (`ZC = 75 Hz`), WOT `0.860`, decel `0.540` (`idle-land 0.389-0.438`); V8 idle `0.427-0.436` (`ZC = 101-105 Hz`), WOT `0.308-0.852`, decel `0.859`; `0` clips.

## Straight-Pipe Bark (MU_EFF = 0.0015, p_refl = 0.68/0.64) & 6-Surface 3D Shop Bay Acoustics
- **Nonlinear steepening & straight-pipe bounces (src/gas_dynamics.hpp, src/engine.hpp)**: Lowered `MU_EFF` to `0.0015f` (with Van Leer + SSP-RK2 + ambient-clamped `T_wall`) and raised open-end reflection to `p_refl = 0.68f`, `f_refl = 4200.0f` (Harley) and `p_refl = 0.64f`, `f_refl = 3800.0f` (V8).
- **6-surface 3D image-source shop bay (src/audio.hpp)**: Replaced the single ground bounce with a `6.0 m x 6.0 m x 3.2 m` workshop bay model (concrete floor `refl = 0.85f`, walls/ceiling `refl = 0.72f`, plus 8 second-order corner bounces) with exact `r / 343.0f` delays, `1 / r` attenuation, cardioid pickup, and HF absorption LPFs (`3.6 kHz` 1st-order, `1.9 kHz` 2nd-order).
- **SM57 calibration (src/audio.hpp)**: Calibrated `base_div = 14300.0f` (Harley) / `14800.0f` (V8) at `distance = 0.55 m`, `angle = 45 deg`, `+3.5 dB` proximity, `+2.5 dB @ 5.5 kHz` presence.
- **Verified**: `--verify` `conservation_error = 4.369e-08`; `SINGLE-PUFF RING-DOWN` `0-30ms = 0.8600 | 30-120ms = 0.18369 | 120-220ms = 0.000071 (-81.6 dB, ZC = 565 Hz)`; Harley idle `0.389-0.441` (`ZC = 210-225 Hz`), WOT `0.858-0.860`, decel `0.728` (`idle-land 0.392-0.432`); V8 idle `0.398-0.412` (`ZC = 79-97 Hz`), WOT `0.548-0.859`, decel `0.860` (`idle-land 0.392-0.405`); `0` clips.

## Frequency-Dependent Decay, Lighthill Exit Shear, 16-Mode Steel Ring & 25 deg SM57
- **Frequency-dependent open-end decay (`src/engine.hpp`)**: Set `f_refl = 1450.0f` (`p_refl = 0.62f` Harley / `0.58f` V8) so HF reflections decay in `~15 ms` while the `85–150 Hz` fundamental rings out (`SINGLE-PUFF RING-DOWN`: `0-30ms = 0.8600 | 30-120ms = 0.07823 | 120-220ms = -105.1 dB`).
- **Lighthill exit-lip vortex shear (`src/engine.hpp`)**: Added `ExitVortexShear` (`900–7,500 Hz` band-shaped turbulence) gated strictly to `u_exit > 8.0f m/s` and scaled by `rho_exit * u_exit^2 * M_exit^3` for puff chuff and WOT rasp with zero idle hiss.
- **16-mode cold-steel header resonator (`src/engine.hpp`)**: Added `SteelModalBank` (`16` modes across `950–4,800 Hz`, `Q = 35–65`) excited solely by positive internal shock spikes (`dp_internal > 0`) and exhaust valve closing impacts.
- **Crank lope, 25 deg SM57 & verification (`src/engine.hpp`, `src/audio.hpp`)**: Tuned `±4%` idle IMEP scatter alongside `48 kHz` `(tau_gas - tau_friction) / J` crank modulation, set SM57 defaults to `0.50 m` / `25 deg` / `+3.5 dB @ 5.5 kHz`, and verified `--verify` (`4.369e-08`), Harley idle `0.399–0.443`, V8 idle `0.409–0.432`, WOT `<= 0.860`, and `0` clips.

## Open-Bay Acoustics, Staggered Headers, 1D Intake Runner, Dashpot & Cooling-Fin Ring
- **Open-bay acoustics & staggered headers (`src/audio.hpp`, `src/engine.hpp`)**: Replaced the `6 m x 6 m` box room with a `z = 0` concrete-apron ground bounce (`refl = 0.85f`) plus asymmetric damped far walls (`7.5 m / 11.2 m / 14.8 m`, `refl <= 0.26f`), and staggered Harley headers to `0.68 m` front / `0.96 m` rear (`p_refl = 0.48f`, `f_refl = 1650 Hz`).
- **1D intake runner, `75 ms` dashpot & smooth vacuum braking (`src/engine.hpp`, `src/audio.hpp`)**: Coupled a 32-cell `intake_runner_` to cylinder intake `mdot`, added a `75 ms` throttle-closing dashpot, raised the high-RPM decel `vacuum_floor` to `0.42 bar` (with lean overrun `eta_comb` taper and `0.12f` `pump_drag`), and increased Harley `j_flywheel` to `0.145f`.
- **12-mode cooling-fin & valvetrain block radiation (`src/engine.hpp`, `src/audio.hpp`)**: Added `CoolingFinModalBank` (`12` modes, `1,100–4,200 Hz`, `Q = 45`) excited by positive combustion `dP/dt` and intake/exhaust valve closing impacts, radiated alongside `intake_runner_` from the 3D engine-block coordinate (`delay_blk_`).
- **Verified**: `--verify` `conservation_error = 4.369e-08`; `SINGLE-PUFF RING-DOWN` `120-220ms = 0.000006 (-103.6 dB)`; Harley idle `0.416–0.434`, WOT `<= 0.860`, decel `0.653` (`idle-land 0.422–0.438`); V8 idle `0.435–0.449`, WOT `<= 0.859`, decel `0.860` (`idle-land 0.434–0.447`); `0` clips.

## Snappy 25 ms Throttle Return, Overrun Afterburn Burble & Choppy Idle Cam Lope
- **Snappy `SPACE`/`W` return & flywheel inertia (`src/main.cpp`, `src/audio.hpp`, `src/engine.hpp`)**: Restricted `trigger_puff_or_blip()` to single-puff mode so releasing `SPACE`/`W` drops target throttle to `0.0f` immediately with a `25 ms` return-spring rate, reduced `j_flywheel` to `0.098f` (Harley) / `0.250f` (V8), and tuned `pump_drag` (`0.24f`) for `~0.8–1.0 s` free-rev coast-down.
- **Overrun `0.35 bar` vacuum & pipe afterburn (`src/engine.hpp`)**: Set high-RPM closed-throttle `vacuum_floor = 0.35f` (`RPM > 1,350`) and added stochastic `15–45 ms` air-reversion thermal afterburn puffs inside hot (`> 650 K`) header cells (`cells[6..9]`) during overrun (`RPM > 1,400`, `throttle < 0.03f`).
- **Choppy cam-overlap idle lope (`src/engine.hpp`)**: Increased idle cyclic `IMEP` dispersion (`var_amp = 0.025f + 0.155f * lope_w`, clamped `[0.72f, 1.28f]`) alongside lighter flywheel inertia for uneven `840–975 RPM` Harley potato-potato lope and lumpy V8 cam chop.
- **Verified**: `--verify` `conservation_error = 4.369e-08`; `SINGLE-PUFF RING-DOWN` `120-220ms = 0.000006 (-103.6 dB)`; Harley idle `840–975 RPM` (`Audio = 0.284–0.479`), decel `t=0.75s: 1098 RPM`; V8 idle `1152–1170 RPM` (`Audio = 0.415–0.428`), decel `t=0.75s: 1364 -> t=1.25s: 1160 RPM`; WOT `<= 0.860`, `0` clips.

## High-Crest-Factor Doublet Cracks (12-16 ms Decay), Shared-Plenum Charge Robbing & Outdoor Apron
- **Short straight-pipe decay & sharp EVO crack (`src/engine.hpp`, `src/gas_dynamics.hpp`)**: Lowered open-end reflection to `p_refl = 0.22f`, `f_refl = 2400.0f`, set `MU_EFF = 0.0024f`, advanced `HARLEY_SPEC.evo_deg` to `114.0f` with a faster `~18 deg` initial EVO crack (`pow(s, 0.85f)`), and verified `SINGLE-PUFF RING-DOWN` (`30-120ms = 0.01899 | 120-220ms = -109.2 dB`).
- **0/315 deg doublet asymmetry & broadband exit-lip crack (`src/engine.hpp`)**: Added shared-plenum idle charge robbing (`+10%` Front / `-10%` Rear) on Harley and upgraded `ExitVortexShear` to `800 Hz – 14 kHz` driven by `std::max(0.0f, u_exit - prev_u_exit)` and `M_exit^3`.
- **Outdoor ground-bounce dominance & snappy decel (`src/audio.hpp`, `src/engine.hpp`, `src/main.cpp`)**: Reduced far-wall reflections to `<= 0.09f` so concrete ground bounce (`0.85f`) dominates without smearing the `405 deg` gap, keeping the `25 ms` `SPACE`/`W` return spring and `0.35 bar` overrun afterburn.
- **Verified**: `--verify` `conservation_error = 5.484e-08`; Harley idle `0.363–0.536`, WOT `0.672–0.839`, decel `t=0.75s: 1071 RPM`; V8 idle `0.446–0.463`, WOT `0.528–0.854`, decel `t=0.75s: 1326 -> 1142 RPM`; `0` clips across all runs.

## Supersonic Blowdown Separation (CF = 7.4–10.5), 1024-Sample Spectrogram & 740 RPM Anti-Stall
- **Supersonic blowdown vs. quiet pumping (`src/engine.hpp`)**: Advanced `HARLEY_SPEC.evo_deg` to `100.0f` (`idle_stop_throttle = 0.0155f`) and gated low-pressure piston displacement (`P_cyl < 1.35 bar`) down to `0.06f` (`< 8%`) after a `9 ms` blowdown transit decay (`p_refl = 0.20f`, `f_refl = 2600 Hz` Harley / `0.34f`, `2400 Hz` V8), preserving decel overrun afterburn pops (`decel_pop_f/r`).
- **High-crest doublet asymmetry & `740 RPM` anti-stall (`src/engine.hpp`)**: Lowered Harley `idle_target` to `740.0f` so the `±45+ RPM` cam lope swings freely (`582–830 RPM`), kept `+11% / -11%` shared-carb charge robbing, and gated idle `intake_ac` (`0.08f`) to keep the `405 deg` gap quiet.
- **Short-window time-resolved spectrogram (`src/spectrograph.hpp`, `src/main.cpp`)**: Reduced `MelodicSpectrogram` to `FFT_SIZE = 1024` (`21.3 ms`), `HOP_SIZE = 512`, `SPEC_W = 5632` (`60.07 s` rolling buffer) and added `CF` crest-factor telemetry to `--diag`.
- **Verified**: `--verify` `conservation_error = 5.484e-08`; `SINGLE-PUFF RING-DOWN` `120-220ms = -109.1 dB`; Harley idle `Audio = 0.455–0.601`, `CF = 7.40–10.47` (`> 5.5`), WOT `0.543–0.810`; V8 idle `0.399–0.414`, WOT `0.439–0.845`; `0` clips.
