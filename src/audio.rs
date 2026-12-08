use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, Sample, SampleFormat, Stream};
use triple_buffer::Input;

use crate::sim::gas_dynamics::{Cell, GasPipe, NUM_CELLS, P_AMB, T_AMB};

const TARGET_SUBSTEP_DT: f32 = 10.4166e-6;
const PUFF_DURATION_S: f32 = 0.002; // 2 ms combustion puff

#[derive(Clone, Copy, Debug)]
pub struct SimSnapshot {
    pub cells: [Cell; NUM_CELLS],
    pub last_audio: f32,
    pub puff_active: bool,
}

impl Default for SimSnapshot {
    fn default() -> Self {
        Self {
            cells: [Cell::ambient(); NUM_CELLS],
            last_audio: 0.0,
            puff_active: false,
        }
    }
}

struct AudioSimState {
    pipe: GasPipe,
    puff_trigger: Arc<AtomicBool>,
    puff_remaining_s: f32,
    dc_prev_in: f32,
    dc_prev_out: f32,
    snapshot_tx: Input<SimSnapshot>,
    sample_rate: f32,
}

impl AudioSimState {
    fn next_sample(&mut self) -> f32 {
        if self.puff_trigger.swap(false, Ordering::Relaxed) {
            self.puff_remaining_s = PUFF_DURATION_S;
        }

        let sample_dt = 1.0 / self.sample_rate;
        let substeps = (sample_dt / TARGET_SUBSTEP_DT).ceil().max(1.0) as usize;
        let sub_dt = sample_dt / substeps as f32;

        let mut radiated_acc = 0.0_f32;
        for _ in 0..substeps {
            if self.puff_remaining_s > 0.0 {
                self.pipe.inject_puff(450_000.0, 1200.0, 150.0);
                self.puff_remaining_s = (self.puff_remaining_s - sub_dt).max(0.0);
            }
            radiated_acc += self.pipe.step(sub_dt, 0.0, P_AMB, T_AMB);
        }

        let radiated = radiated_acc / substeps as f32;
        let scaled = radiated * 0.004;

        // DC-blocking high-pass filter
        let hp = scaled - self.dc_prev_in + 0.995 * self.dc_prev_out;
        self.dc_prev_in = scaled;
        self.dc_prev_out = hp;

        hp.tanh().clamp(-0.95, 0.95)
    }

    fn publish_snapshot(&mut self, last_audio: f32) {
        self.snapshot_tx.write(SimSnapshot {
            cells: self.pipe.cells,
            last_audio,
            puff_active: self.puff_remaining_s > 0.0,
        });
    }
}

pub fn start_audio(
    snapshot_tx: Input<SimSnapshot>,
    puff_trigger: Arc<AtomicBool>,
) -> Result<Stream, String> {
    let host = cpal::default_host();
    let device = host
        .default_output_device()
        .ok_or_else(|| "No default audio output device found".to_string())?;

    let config = device
        .default_output_config()
        .map_err(|e| format!("Failed to get default output config: {e}"))?;

    let sample_rate = config.sample_rate().0 as f32;
    let channels = config.channels() as usize;
    let sample_format = config.sample_format();

    let mut state = AudioSimState {
        pipe: GasPipe::new(),
        puff_trigger,
        puff_remaining_s: 0.0,
        dc_prev_in: 0.0,
        dc_prev_out: 0.0,
        snapshot_tx,
        sample_rate,
    };

    let err_fn = |err| eprintln!("Audio stream error: {err}");

    let stream = match sample_format {
        SampleFormat::F32 => device.build_output_stream(
            &config.into(),
            move |data: &mut [f32], _| write_frames(data, channels, &mut state),
            err_fn,
            None,
        ),
        SampleFormat::I16 => device.build_output_stream(
            &config.into(),
            move |data: &mut [i16], _| write_frames(data, channels, &mut state),
            err_fn,
            None,
        ),
        SampleFormat::U16 => device.build_output_stream(
            &config.into(),
            move |data: &mut [u16], _| write_frames(data, channels, &mut state),
            err_fn,
            None,
        ),
        other => return Err(format!("Unsupported sample format: {other:?}")),
    }
    .map_err(|e| format!("Failed to build output stream: {e}"))?;

    stream
        .play()
        .map_err(|e| format!("Failed to start audio stream: {e}"))?;

    Ok(stream)
}

fn write_frames<T: Sample + FromSample<f32>>(
    output: &mut [T],
    channels: usize,
    state: &mut AudioSimState,
) {
    let mut last = 0.0_f32;
    for frame in output.chunks_mut(channels) {
        last = state.next_sample();
        let sample: T = T::from_sample(last);
        for out in frame.iter_mut() {
            *out = sample;
        }
    }
    state.publish_snapshot(last);
}
