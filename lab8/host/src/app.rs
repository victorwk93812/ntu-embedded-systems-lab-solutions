//! egui front end: for each axis, the time signal and its spectrum, both
//! before and after the board's low-pass filter.

use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32};
use egui_plot::{Legend, Line, Plot, PlotPoints, VLine};

use crate::net::{self, Event, Status};
use crate::protocol::{AXES, Sample, Spectrum};

/// History kept and plotted.
const WINDOW_MS: u64 = 10_000;
/// The board's filter cutoff, marked on the spectra (`lab8_dsp::CUTOFF_HZ`).
const CUTOFF_HZ: f64 = lab8_dsp::CUTOFF_HZ as f64;
const AXIS_COLORS: [Color32; 3] = [
    Color32::from_rgb(230, 85, 85),
    Color32::from_rgb(85, 190, 95),
    Color32::from_rgb(85, 140, 240),
];
const RAW_COLOR: Color32 = Color32::from_gray(150);
const CUTOFF_COLOR: Color32 = Color32::from_rgb(230, 170, 40);
const GREEN: Color32 = Color32::from_rgb(70, 190, 90);
const AMBER: Color32 = Color32::from_rgb(230, 170, 40);
const RED: Color32 = Color32::from_rgb(220, 60, 60);

pub struct App {
    addr: String,
    rx: Receiver<Event>,
    status: Status,
    samples: VecDeque<Sample>,
    /// Latest spectrum per axis: [raw, filtered].
    spectra: [[Option<Spectrum>; 2]; 3],
    /// Host arrival times over the last second, for the rate readout.
    arrivals: VecDeque<Instant>,
    received: u64,
    dropped: u64,
    spectra_received: u64,
    bad_lines: u64,
    last_seq: Option<u32>,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, addr: String) -> Self {
        let (tx, rx) = mpsc::channel();
        let ctx = cc.egui_ctx.clone();
        net::spawn(addr.clone(), move |event| {
            let gui_alive = tx.send(event).is_ok();
            ctx.request_repaint(); // wake the GUI thread for the new data
            gui_alive
        });
        Self {
            addr,
            rx,
            status: Status::Connecting,
            samples: VecDeque::new(),
            spectra: Default::default(),
            arrivals: VecDeque::new(),
            received: 0,
            dropped: 0,
            spectra_received: 0,
            bad_lines: 0,
            last_seq: None,
        }
    }

    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            match event {
                Event::Status(status) => {
                    if matches!(status, Status::Connected(_)) {
                        // The board clears its queues on accept, so a seq jump
                        // across a reconnect is expected, not a loss.
                        self.last_seq = None;
                    }
                    self.status = status;
                }
                Event::Sample(sample) => self.push(sample),
                Event::Spectrum(spectrum) => {
                    self.spectra_received += 1;
                    if let Some(axis) = spectrum.axis_index() {
                        let slot = usize::from(spectrum.is_filtered());
                        self.spectra[axis][slot] = Some(spectrum);
                    }
                }
                Event::BadLine(line) => {
                    self.bad_lines += 1;
                    eprintln!("unparsable line from board: {line}");
                }
            }
        }
    }

    fn push(&mut self, s: Sample) {
        self.received += 1;
        self.arrivals.push_back(Instant::now());

        // Board rebooted (time went backwards): start a fresh window.
        if self.samples.back().is_some_and(|last| s.t < last.t) {
            self.samples.clear();
            self.spectra = Default::default();
            self.last_seq = None;
        }
        if let Some(prev) = self.last_seq {
            self.dropped += u64::from(s.seq.wrapping_sub(prev).saturating_sub(1));
        }
        self.last_seq = Some(s.seq);

        self.samples.push_back(s);
        while self.samples.front().is_some_and(|f| f.t + WINDOW_MS < s.t) {
            self.samples.pop_front();
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        let now = Instant::now();
        while self
            .arrivals
            .front()
            .is_some_and(|t| now.duration_since(*t) > Duration::from_secs(1))
        {
            self.arrivals.pop_front();
        }
        ui.horizontal(|ui| {
            let (color, text) = match &self.status {
                Status::Connecting => (AMBER, format!("connecting to {} …", self.addr)),
                Status::Connected(peer) => (GREEN, format!("connected to {peer}")),
                Status::Disconnected(why) => (RED, format!("{why} — retrying {}", self.addr)),
            };
            // Painted rather than a "●" glyph, which egui's bundled fonts lack.
            let (dot, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
            ui.painter().circle_filled(dot.center(), 5.0, color);
            ui.label(text);
            ui.separator();
            ui.label(format!("{} samples/s", self.arrivals.len()));
            ui.separator();
            ui.label(format!("received {}", self.received));
            ui.label(format!("dropped on board {}", self.dropped));
            ui.separator();
            ui.label(format!("spectra {}", self.spectra_received / 6));
            ui.label(format!("low-pass {CUTOFF_HZ} Hz"));
            if self.bad_lines > 0 {
                ui.colored_label(RED, format!("bad lines {}", self.bad_lines));
            }
        });
    }

    fn time_plot(&self, ui: &mut egui::Ui, axis: usize, height: f32) {
        let series = |pick: fn(&Sample) -> [f64; 3]| -> Vec<[f64; 2]> {
            self.samples
                .iter()
                .map(|s| [s.time_s(), pick(s)[axis]])
                .collect()
        };
        Plot::new(("time", axis))
            .height(height)
            .legend(Legend::default())
            .x_axis_label("board time [s]")
            .y_axis_label(format!("a{} [g]", AXES[axis]))
            .allow_drag(false)
            .allow_zoom(false)
            .allow_scroll(false)
            .show(ui, |plot| {
                plot.line(
                    Line::new("raw", PlotPoints::from(series(Sample::raw_g)))
                        .color(RAW_COLOR)
                        .width(1.0),
                );
                plot.line(
                    Line::new("filtered", PlotPoints::from(series(Sample::flt_g)))
                        .color(AXIS_COLORS[axis])
                        .width(2.0),
                );
            });
    }

    fn spectrum_plot(&self, ui: &mut egui::Ui, axis: usize, height: f32) {
        let [raw, flt] = &self.spectra[axis];
        Plot::new(("fft", axis))
            .height(height)
            .legend(Legend::default())
            .x_axis_label("frequency [Hz]")
            .y_axis_label(format!("|A{}| [mg]", AXES[axis]))
            .include_x(0.0)
            .include_x(50.0)
            .include_y(0.0)
            .include_y(2.0) // a still board is all noise; keep the axis from zooming into it
            .allow_drag(false)
            .allow_zoom(false)
            .allow_scroll(false)
            .show(ui, |plot| {
                if let Some(s) = raw {
                    plot.line(
                        Line::new("raw", PlotPoints::from_iter(s.points()))
                            .color(RAW_COLOR)
                            .width(1.0),
                    );
                }
                if let Some(s) = flt {
                    plot.line(
                        Line::new("filtered", PlotPoints::from_iter(s.points()))
                            .color(AXIS_COLORS[axis])
                            .width(2.0),
                    );
                }
                plot.vline(
                    VLine::new("cutoff", CUTOFF_HZ)
                        .color(CUTOFF_COLOR)
                        .width(1.0),
                );
            });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();

        egui::Panel::top("status").show(ui, |ui| self.status_bar(ui));
        egui::CentralPanel::default().show(ui, |ui| {
            let height = (ui.available_height() / 3.0 - 32.0).max(110.0);
            ui.columns(2, |cols| {
                cols[0].strong("Acceleration: raw (grey) and low-pass filtered");
                cols[1].strong("Spectrum of the last 256 samples (2.56 s), from the board's FFT");
                for axis in 0..3 {
                    self.time_plot(&mut cols[0], axis, height);
                    self.spectrum_plot(&mut cols[1], axis, height);
                }
            });
        });
    }
}
