//! egui front end: live plots, latest values, significant-motion banner and log.

use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText};
use egui_plot::{Legend, Line, Plot, PlotPoints};

use crate::net::{self, Event, Status};
use crate::protocol::Sample;

/// Seconds of history kept and plotted.
const WINDOW_MS: u64 = 10_000;
const BANNER_FOR: Duration = Duration::from_secs(5);
const AXIS_NAMES: [&str; 3] = ["x", "y", "z"];
const AXIS_COLORS: [Color32; 3] = [
    Color32::from_rgb(230, 85, 85),
    Color32::from_rgb(85, 190, 95),
    Color32::from_rgb(85, 140, 240),
];
const GREEN: Color32 = Color32::from_rgb(70, 190, 90);
const AMBER: Color32 = Color32::from_rgb(230, 170, 40);
const RED: Color32 = Color32::from_rgb(220, 60, 60);

struct MotionEvent {
    count: u32,
    board_t_s: f64,
    host_t_s: f64,
}

pub struct App {
    addr: String,
    rx: Receiver<Event>,
    status: Status,
    samples: VecDeque<Sample>,
    /// Host arrival times over the last second, for the rate readout.
    arrivals: VecDeque<Instant>,
    received: u64,
    dropped: u64,
    bad_lines: u64,
    last_seq: Option<u32>,
    motion_seen: Option<u32>,
    banner_until: Option<Instant>,
    motion_log: Vec<MotionEvent>,
    started: Instant,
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
            arrivals: VecDeque::new(),
            received: 0,
            dropped: 0,
            bad_lines: 0,
            last_seq: None,
            motion_seen: None,
            banner_until: None,
            motion_log: Vec::new(),
            started: Instant::now(),
        }
    }

    fn drain_events(&mut self) {
        while let Ok(event) = self.rx.try_recv() {
            match event {
                Event::Status(status) => {
                    if matches!(status, Status::Connected(_)) {
                        // The board clears its queue on accept, so a seq jump
                        // across a reconnect is expected, not a loss.
                        self.last_seq = None;
                    }
                    self.status = status;
                }
                Event::Sample(sample) => self.push(sample),
                Event::BadLine(line) => {
                    self.bad_lines += 1;
                    eprintln!("unparsable line from board: {line}");
                }
            }
        }
    }

    fn push(&mut self, s: Sample) {
        let now = Instant::now();
        self.received += 1;
        self.arrivals.push_back(now);

        // Board rebooted (time went backwards): start a fresh window.
        if self.samples.back().is_some_and(|last| s.t < last.t) {
            self.samples.clear();
            self.last_seq = None;
            self.motion_seen = None;
        }
        if let Some(prev) = self.last_seq {
            self.dropped += u64::from(s.seq.wrapping_sub(prev).saturating_sub(1));
        }
        self.last_seq = Some(s.seq);

        match self.motion_seen {
            Some(prev) if s.sm > prev => {
                for count in prev + 1..=s.sm {
                    self.motion_log.push(MotionEvent {
                        count,
                        board_t_s: s.time_s(),
                        host_t_s: now.duration_since(self.started).as_secs_f64(),
                    });
                }
                self.banner_until = Some(now + BANNER_FOR);
            }
            _ => {} // first sample sets the baseline; events before we connected are history
        }
        self.motion_seen = Some(s.sm);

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
            if self.bad_lines > 0 {
                ui.colored_label(RED, format!("bad lines {}", self.bad_lines));
            }
        });
    }

    fn readout(&self, ui: &mut egui::Ui) {
        ui.heading("Latest sample");
        match self.samples.back() {
            Some(s) => {
                egui::Grid::new("values")
                    .num_columns(4)
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label("");
                        for name in AXIS_NAMES {
                            ui.strong(name);
                        }
                        ui.end_row();
                        ui.label("accel [g]");
                        for v in s.accel_g() {
                            ui.monospace(format!("{v:+.3}"));
                        }
                        ui.end_row();
                        ui.label("gyro [dps]");
                        for v in s.gyro_dps() {
                            ui.monospace(format!("{v:+.1}"));
                        }
                        ui.end_row();
                    });
                let (roll, pitch) = s.roll_pitch_deg();
                ui.label(format!("roll {roll:+.1}°   pitch {pitch:+.1}°"));
                ui.label(format!("temperature {:.2} °C", s.temp_c()));
                ui.label(format!("board uptime {:.1} s   seq {}", s.time_s(), s.seq));
            }
            None => {
                ui.label("no data yet");
            }
        }

        ui.separator();
        ui.heading("Significant motion");
        ui.label(format!("events since connect: {}", self.motion_log.len()));
        egui::ScrollArea::vertical().show(ui, |ui| {
            for e in self.motion_log.iter().rev() {
                ui.label(format!(
                    "#{}   board t = {:.1} s   (host +{:.1} s)",
                    e.count, e.board_t_s, e.host_t_s
                ));
            }
        });
    }

    fn plots(&self, ui: &mut egui::Ui) {
        let height = (ui.available_height() / 2.0 - 30.0).max(120.0);
        self.plot(
            ui,
            "accel",
            "Acceleration [g]",
            height,
            Sample::accel_g,
            1.2,
        );
        self.plot(
            ui,
            "gyro",
            "Angular rate [dps]",
            height,
            Sample::gyro_dps,
            50.0,
        );
    }

    /// One 3-axis time plot. `min_span` keeps the y axis from zooming into noise.
    fn plot(
        &self,
        ui: &mut egui::Ui,
        id: &str,
        title: &str,
        height: f32,
        value: fn(&Sample) -> [f64; 3],
        min_span: f64,
    ) {
        ui.strong(title);
        Plot::new(id)
            .height(height)
            .legend(Legend::default())
            .x_axis_label("board time [s]")
            .include_y(min_span)
            .include_y(-min_span)
            .allow_drag(false)
            .allow_zoom(false)
            .allow_scroll(false)
            .show(ui, |plot| {
                for axis in 0..3 {
                    let points: Vec<[f64; 2]> = self
                        .samples
                        .iter()
                        .map(|s| [s.time_s(), value(s)[axis]])
                        .collect();
                    plot.line(
                        Line::new(AXIS_NAMES[axis], PlotPoints::from(points))
                            .color(AXIS_COLORS[axis])
                            .width(1.5),
                    );
                }
            });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();

        egui::Panel::top("status").show(ui, |ui| self.status_bar(ui));

        if self.banner_until.is_some_and(|t| Instant::now() < t) {
            let latest = self.motion_log.last().map_or(0, |e| e.count);
            egui::Panel::top("motion")
                .frame(egui::Frame::new().fill(RED).inner_margin(10.0))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(format!("SIGNIFICANT MOTION DETECTED   #{latest}"))
                            .size(26.0)
                            .strong()
                            .color(Color32::WHITE),
                    );
                });
            // Nothing else may repaint while the board is still; make sure the banner expires.
            ui.ctx().request_repaint_after(Duration::from_millis(200));
        }

        egui::Panel::right("readout")
            .default_size(300.0)
            .show(ui, |ui| self.readout(ui));
        egui::CentralPanel::default().show(ui, |ui| self.plots(ui));
    }
}
