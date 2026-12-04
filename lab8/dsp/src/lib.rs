//! Lab 8 signal processing, shared by the firmware and the host's mock board.
//!
//! - [`LowPass3`]: a 2nd-order Butterworth low-pass per axis (the `biquad` crate).
//! - [`Spectrum`]: Hann-windowed amplitude spectrum of 256 samples (`microfft`).
//!
//! `no_std` and allocation-free, so the same code runs on the STM32 and in
//! `cargo test` on the PC.

#![no_std]

use biquad::{Biquad, Coefficients, DirectForm2Transposed, Q_BUTTERWORTH_F32, ToHertz, Type};

/// Sampling rate of the accelerometer stream, Hz.
pub const FS_HZ: f32 = 100.0;
/// Low-pass cutoff, Hz.
pub const CUTOFF_HZ: f32 = 5.0;
/// FFT length (samples per window).
pub const N: usize = 256;
/// Bins in a one-sided spectrum: DC up to, not including, Nyquist.
pub const BINS: usize = N / 2;
/// New samples between two spectra (50% window overlap).
pub const HOP: usize = N / 2;

/// Width of one spectrum bin, Hz.
pub const fn bin_hz() -> f32 {
    FS_HZ / N as f32
}

/// One Butterworth low-pass biquad per axis, with independent state.
pub struct LowPass3 {
    axes: [DirectForm2Transposed<f32>; 3],
}

impl LowPass3 {
    /// # Panics
    /// If `cutoff_hz` is not below the Nyquist frequency `fs_hz / 2`.
    pub fn new(fs_hz: f32, cutoff_hz: f32) -> Self {
        let coeffs = Coefficients::<f32>::from_params(
            Type::LowPass,
            fs_hz.hz(),
            cutoff_hz.hz(),
            Q_BUTTERWORTH_F32,
        )
        .expect("cutoff must be below fs / 2");
        Self {
            axes: [DirectForm2Transposed::<f32>::new(coeffs); 3],
        }
    }

    /// Filter one 3-axis sample.
    pub fn run(&mut self, x: [f32; 3]) -> [f32; 3] {
        let mut y = [0.0; 3];
        for ((out, filter), input) in y.iter_mut().zip(&mut self.axes).zip(x) {
            *out = filter.run(input);
        }
        y
    }
}

/// Amplitude spectrum of one window, with the Hann window precomputed.
pub struct Spectrum {
    window: [f32; N],
    /// Sum of the window, which scales bins back to signal amplitude.
    window_sum: f32,
}

impl Default for Spectrum {
    fn default() -> Self {
        Self::new()
    }
}

impl Spectrum {
    pub fn new() -> Self {
        let mut window = [0.0; N];
        for (i, w) in window.iter_mut().enumerate() {
            // Periodic Hann: suits a window that slides over a continuous signal.
            *w = 0.5 - 0.5 * libm::cosf(2.0 * core::f32::consts::PI * i as f32 / N as f32);
        }
        let window_sum = window.iter().sum();
        Self { window, window_sum }
    }

    /// One-sided amplitude spectrum of `x`, in the units of `x`.
    ///
    /// The window's mean is removed first, so gravity's 1 g on z does not
    /// swamp the plot; bin 0 is therefore about zero. A sine of amplitude A
    /// centred on bin k reads A in bin k.
    pub fn amplitude(&self, x: &[f32; N]) -> [f32; BINS] {
        let mean = x.iter().sum::<f32>() / N as f32;
        let mut buf = [0.0; N];
        for ((b, &v), &w) in buf.iter_mut().zip(x).zip(&self.window) {
            *b = (v - mean) * w;
        }
        let bins = microfft::real::rfft_256(&mut buf);
        // microfft packs the (real) Nyquist coefficient into bin 0's imaginary part.
        bins[0].im = 0.0;

        let mut amp = [0.0; BINS];
        for (k, (a, c)) in amp.iter_mut().zip(bins.iter()).enumerate() {
            let magnitude = libm::sqrtf(c.re * c.re + c.im * c.im);
            // Positive and negative frequencies both carry half of a sine's energy,
            // except DC, which appears once.
            let one_sided = if k == 0 { 1.0 } else { 2.0 };
            *a = one_sided * magnitude / self.window_sum;
        }
        amp
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(amplitude: f32, hz: f32, offset: f32) -> [f32; N] {
        let mut x = [0.0; N];
        for (i, v) in x.iter_mut().enumerate() {
            let t = i as f32 / FS_HZ;
            *v = offset + amplitude * libm::sinf(2.0 * core::f32::consts::PI * hz * t);
        }
        x
    }

    #[test]
    fn sine_on_a_bin_reads_its_amplitude() {
        // 12.5 Hz = bin 32 exactly (100 Hz / 256 × 32), on top of a 1 g offset.
        let amp = Spectrum::new().amplitude(&sine(100.0, 12.5, 1000.0));
        let peak = (0..BINS)
            .max_by(|&a, &b| amp[a].total_cmp(&amp[b]))
            .unwrap();
        assert_eq!(peak, 32);
        assert!((amp[32] - 100.0).abs() < 0.5, "peak {}", amp[32]);
        assert!(amp[0] < 0.01, "mean not removed: DC {}", amp[0]);
    }

    #[test]
    fn constant_input_has_no_spectrum() {
        let amp = Spectrum::new().amplitude(&[987.0; N]);
        assert!(amp.iter().all(|&a| a < 1e-3));
    }

    /// Steady-state gain of the filter at `hz`, from a long sine run.
    fn gain(hz: f32) -> f32 {
        let mut lp = LowPass3::new(FS_HZ, CUTOFF_HZ);
        let mut peak: f32 = 0.0;
        for i in 0..2000 {
            let x = libm::sinf(2.0 * core::f32::consts::PI * hz * i as f32 / FS_HZ);
            let y = lp.run([x, 0.0, 0.0])[0];
            if i >= 1000 {
                peak = peak.max(y.abs()); // after the transient
            }
        }
        peak
    }

    #[test]
    fn low_pass_keeps_slow_motion() {
        assert!((gain(1.0) - 1.0).abs() < 0.02, "1 Hz gain {}", gain(1.0));
        // Butterworth: -3 dB at the cutoff.
        let g = gain(CUTOFF_HZ);
        assert!(
            (g - core::f32::consts::FRAC_1_SQRT_2).abs() < 0.03,
            "5 Hz gain {g}"
        );
    }

    #[test]
    fn low_pass_removes_fast_vibration() {
        let g = gain(20.0);
        assert!(g < 0.1, "20 Hz gain {g} (want < -20 dB)");
    }

    #[test]
    fn axes_are_independent() {
        let mut lp = LowPass3::new(FS_HZ, CUTOFF_HZ);
        for _ in 0..500 {
            lp.run([1000.0, 0.0, -1000.0]);
        }
        let y = lp.run([1000.0, 0.0, -1000.0]);
        assert!((y[0] - 1000.0).abs() < 1.0 && y[1].abs() < 1e-3 && (y[2] + 1000.0).abs() < 1.0);
    }
}
