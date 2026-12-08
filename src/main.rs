mod audio;
mod renderer;
mod sim;

use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};

use cpal::Stream;
use eframe::egui;
use triple_buffer::{Output, TripleBuffer};

use audio::SimSnapshot;

struct VaileApp {
    rx: Output<SimSnapshot>,
    puff_trigger: Arc<AtomicBool>,
    _audio_stream: Option<Stream>,
}

impl eframe::App for VaileApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if ctx.input(|i| i.key_pressed(egui::Key::Space)) {
            self.puff_trigger.store(true, Ordering::Relaxed);
        }

        let snapshot = *self.rx.read();
        renderer::draw_sim(ctx, &snapshot);

        // Keep rendering smoothly at display refresh rate
        ctx.request_repaint();
    }
}

fn main() -> eframe::Result<()> {
    let (tx, rx) = TripleBuffer::new(&SimSnapshot::default()).split();
    let puff_trigger = Arc::new(AtomicBool::new(false));

    // Keep the cpal stream alive for the lifetime of the application
    let audio_stream = match audio::start_audio(tx, Arc::clone(&puff_trigger)) {
        Ok(stream) => Some(stream),
        Err(err) => {
            eprintln!("Warning: could not start audio output: {err}");
            None
        }
    };

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        viewport: egui::ViewportBuilder::default().with_inner_size([1100.0, 540.0]),
        ..Default::default()
    };

    eframe::run_native(
        "vaile-sim — 1D Gas Dynamics Acoustic Visualizer",
        options,
        Box::new(move |_cc| {
            Ok(Box::new(VaileApp {
                rx,
                puff_trigger,
                _audio_stream: audio_stream,
            }))
        }),
    )
}
