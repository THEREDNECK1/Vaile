use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Stroke, Vec2};

use crate::audio::SimSnapshot;
use crate::sim::gas_dynamics::{NUM_CELLS, P_AMB};

/// Maps static pressure (Pa) to a perceptually clear thermal/acoustic color ramp.
fn pressure_to_color(p: f32) -> Color32 {
    let t = ((p - P_AMB) / (400_000.0 - P_AMB)).clamp(-0.35, 1.0);

    let (r, g, b) = if t < 0.0 {
        let k = (-t / 0.35).clamp(0.0, 1.0);
        (0.15 + 0.35 * k, 0.20 * (1.0 - k), 0.70 + 0.25 * k)
    } else if t < 0.25 {
        let k = t / 0.25;
        (0.08, 0.25 + 0.55 * k, 0.75 + 0.20 * k)
    } else if t < 0.55 {
        let k = (t - 0.25) / 0.30;
        (0.08 + 0.85 * k, 0.80 + 0.15 * k, 0.95 * (1.0 - k))
    } else {
        let k = (t - 0.55) / 0.45;
        (0.95 + 0.05 * k, 0.95 * (1.0 - 0.75 * k), 0.08)
    };

    Color32::from_rgb(
        (r.clamp(0.0, 1.0) * 255.0) as u8,
        (g.clamp(0.0, 1.0) * 255.0) as u8,
        (b.clamp(0.0, 1.0) * 255.0) as u8,
    )
}

pub fn draw_sim(ctx: &egui::Context, snapshot: &SimSnapshot) {
    let frame = egui::Frame::none().fill(Color32::from_rgb(14, 16, 22));

    egui::CentralPanel::default().frame(frame).show(ctx, |ui| {
        let rect = ui.max_rect();
        let painter = ui.painter_at(rect);

        let w = rect.width();
        let h = rect.height();
        let margin_x = 40.0;
        let pipe_w = (w - 2.0 * margin_x).max(100.0);
        let cell_w = pipe_w / NUM_CELLS as f32;
        let left_x = rect.left() + margin_x;
        let top_y = rect.top();

        // Header & controls
        painter.text(
            Pos2::new(left_x, top_y + 24.0),
            Align2::LEFT_CENTER,
            "VAILE-SIM // 1D Eulerian Gas Dynamics",
            FontId::proportional(24.0),
            Color32::WHITE,
        );
        painter.text(
            Pos2::new(left_x, top_y + 52.0),
            Align2::LEFT_CENTER,
            "Press [SPACEBAR] to inject a 2ms combustion puff into Cell 0 (Valve) -> Open Tail (Cell 31)",
            FontId::proportional(15.0),
            Color32::LIGHT_GRAY,
        );

        // Pipe tube layout
        let pipe_y = top_y + h * 0.55;
        let pipe_h = (h * 0.22).clamp(80.0, 160.0);

        // Draw 32 pipe cells with pressure color-mapping
        for (i, cell) in snapshot.cells.iter().enumerate() {
            let x = left_x + i as f32 * cell_w;
            let cell_rect = Rect::from_min_size(Pos2::new(x, pipe_y), Vec2::new(cell_w + 0.5, pipe_h));
            painter.rect_filled(cell_rect, 0.0, pressure_to_color(cell.p));
            painter.rect_stroke(
                Rect::from_min_size(Pos2::new(x, pipe_y), Vec2::new(cell_w, pipe_h)),
                0.0,
                Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(20, 26, 36, 150)),
            );
        }

        // Pipe walls
        painter.line_segment(
            [Pos2::new(left_x, pipe_y), Pos2::new(left_x + pipe_w, pipe_y)],
            Stroke::new(3.0_f32, Color32::GRAY),
        );
        painter.line_segment(
            [
                Pos2::new(left_x, pipe_y + pipe_h),
                Pos2::new(left_x + pipe_w, pipe_y + pipe_h),
            ],
            Stroke::new(3.0_f32, Color32::GRAY),
        );

        // Left wall (closed except during puff)
        let left_wall_color = if snapshot.puff_active {
            Color32::from_rgb(255, 165, 0)
        } else {
            Color32::LIGHT_GRAY
        };
        painter.line_segment(
            [Pos2::new(left_x, pipe_y), Pos2::new(left_x, pipe_y + pipe_h)],
            Stroke::new(4.0_f32, left_wall_color),
        );

        // Pressure trace graph above the pipe
        let graph_top = top_y + 82.0;
        let graph_bottom = pipe_y - 25.0;
        let graph_h = (graph_bottom - graph_top).max(60.0);
        painter.rect_stroke(
            Rect::from_min_size(Pos2::new(left_x, graph_top), Vec2::new(pipe_w, graph_h)),
            0.0,
            Stroke::new(1.0_f32, Color32::DARK_GRAY),
        );

        let p_min = 60_000.0_f32;
        let p_max = 460_000.0_f32;
        let amb_y = graph_bottom - ((P_AMB - p_min) / (p_max - p_min)) * graph_h;
        painter.line_segment(
            [Pos2::new(left_x, amb_y), Pos2::new(left_x + pipe_w, amb_y)],
            Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(100, 150, 200, 115)),
        );

        let gold = Color32::from_rgb(255, 215, 0);
        for i in 1..NUM_CELLS {
            let x0 = left_x + (i as f32 - 0.5) * cell_w;
            let x1 = left_x + (i as f32 + 0.5) * cell_w;
            let n0 = ((snapshot.cells[i - 1].p - p_min) / (p_max - p_min)).clamp(0.0, 1.0);
            let n1 = ((snapshot.cells[i].p - p_min) / (p_max - p_min)).clamp(0.0, 1.0);
            let y0 = graph_bottom - n0 * graph_h;
            let y1 = graph_bottom - n1 * graph_h;
            painter.line_segment([Pos2::new(x0, y0), Pos2::new(x1, y1)], Stroke::new(2.5_f32, gold));
        }

        // Telemetry footer
        let peak_p = snapshot.cells.iter().map(|c| c.p).fold(0.0_f32, f32::max);
        let tail = snapshot.cells[NUM_CELLS - 1];
        let info_y = pipe_y + pipe_h + 32.0;
        painter.text(
            Pos2::new(left_x, info_y),
            Align2::LEFT_CENTER,
            format!(
                "Peak P: {:7.1} kPa   |   Tail u: {:6.1} m/s   |   Tail T: {:6.1} K   |   Audio Out: {:+.3}",
                peak_p / 1000.0,
                tail.u,
                tail.t,
                snapshot.last_audio
            ),
            FontId::monospace(16.0),
            Color32::WHITE,
        );
    });
}
