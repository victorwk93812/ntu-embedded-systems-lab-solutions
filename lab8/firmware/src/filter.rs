//! Task 2, middle priority: low-pass every sample, and every 128 samples
//! compute the amplitude spectrum of the last 256, before and after the filter.

use defmt::info;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant};
use lab8_dsp::{BINS, CUTOFF_HZ, FS_HZ, HOP, LowPass3, N, Spectrum};

use crate::sensor::RAW;

/// One sample before and after the filter, in mg.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct Sample {
    pub seq: u32,
    pub t_ms: u32,
    pub raw: [i16; 3],
    pub flt: [i16; 3],
}

/// The six spectra of one window, in 0.1 mg: raw x, y, z, then filtered x, y, z.
pub struct Frame {
    pub seq: u32,
    pub amp: [[u16; BINS]; 6],
}

/// Filter → network. Different executors on each side: critical-section mutex.
pub static SAMPLES: Channel<CriticalSectionRawMutex, Sample, 64> = Channel::new();
/// Only the newest spectrum matters; when the network lags, newer ones are dropped.
pub static SPECTRA: Channel<CriticalSectionRawMutex, Frame, 1> = Channel::new();

/// Report the FFT time every this many frames (about 10 s).
const REPORT_EVERY: u32 = 8;

#[embassy_executor::task]
pub async fn filter_task() {
    let mut low_pass = LowPass3::new(FS_HZ, CUTOFF_HZ);
    let spectrum = Spectrum::new();
    // Last N values of the six signals, as a ring; `head` is the next slot to write.
    let mut history = [[0.0f32; N]; 6];
    let mut head = 0;
    let mut filled = 0;
    let mut since_frame = 0;
    let mut frame_seq: u32 = 0;
    let mut worst_fft = Duration::from_ticks(0);
    info!(
        "filter: Butterworth low-pass {} Hz at {} Hz; {}-point spectrum every {} samples",
        CUTOFF_HZ, FS_HZ, N, HOP
    );

    loop {
        let s = RAW.receive().await;
        let raw = s.mg.map(f32::from);
        let flt = low_pass.run(raw);

        for axis in 0..3 {
            history[axis][head] = raw[axis];
            history[3 + axis][head] = flt[axis];
        }
        head = (head + 1) % N;
        filled = (filled + 1).min(N);

        // Full when no client drains it; dropping is intended (the filter keeps running).
        let _ = SAMPLES.try_send(Sample {
            seq: s.seq,
            t_ms: s.t_ms,
            raw: s.mg,
            flt: flt.map(|v| libm::roundf(v) as i16),
        });

        since_frame += 1;
        if filled < N || since_frame < HOP {
            continue;
        }
        since_frame = 0;

        let started = Instant::now();
        let mut frame = Frame {
            seq: frame_seq,
            amp: [[0; BINS]; 6],
        };
        for (signal, out) in history.iter().zip(&mut frame.amp) {
            // Oldest sample first: the ring starts at `head`.
            let mut window = [0.0f32; N];
            for (i, w) in window.iter_mut().enumerate() {
                *w = signal[(head + i) % N];
            }
            for (o, a) in out.iter_mut().zip(spectrum.amplitude(&window)) {
                *o = libm::roundf(a * 10.0) as u16; // 0.1 mg; float casts saturate
            }
        }
        worst_fft = worst_fft.max(started.elapsed());
        let _ = SPECTRA.try_send(frame);

        frame_seq = frame_seq.wrapping_add(1);
        if frame_seq.is_multiple_of(REPORT_EVERY) {
            info!(
                "filter: {} spectra, worst 6-FFT frame {} us",
                frame_seq,
                worst_fft.as_micros()
            );
            worst_fft = Duration::from_ticks(0);
        }
    }
}
