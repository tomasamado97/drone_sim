//! The right-hand window, and its tuning, faults and sensors pages. On the tuning page, move a slider and the step test is flown
//! again at once; the drone on the field uses the same numbers.

use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

use crate::builder::CurrentBuild;
use crate::chart::{BLUE, Chart, GREEN, GREY, ORANGE, plot};
use crate::energy::{self, Figures};
use crate::fly::{self, Tab, Trace};
use crate::mission::{self, Simulated};
use crate::physics::drone::Build;
use crate::physics::faults::{Faults, Sensors};
use crate::physics::flight::{Airframe, STEP};
use crate::physics::pid::{Gains, LEAD, Response, SAMPLE, TEST_STEP, presets, step_response};

/// The last step test, and what it was flown with.
type Last = Option<(Build, Gains, Option<Response>)>;

pub fn window(
    mut contexts: EguiContexts,
    mut settings: ResMut<fly::Settings>,
    build: Res<CurrentBuild>,
    mut flight: ResMut<fly::Flight>,
    mut simulated: Local<Simulated>,
    mut last: Local<Last>,
    mut figures: Local<Option<(Build, Option<Figures>)>>,
) -> Result {
    let mut edited = settings.clone();
    let mut gains = settings.gains;
    let ctx = contexts.ctx_mut()?;
    let height = ctx.viewport_rect().height() - 60.0;
    egui::Window::new("Instruments")
        .anchor(egui::Align2::RIGHT_TOP, [-8.0, 8.0])
        .resizable(false)
        .vscroll(true)
        .default_width(290.0)
        .default_height(height)
        .max_height(height)
        .show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.set_max_width(290.0);
                for (tab, name) in [
                    (Tab::Tuning, "Tuning"),
                    (Tab::Battery, "Battery"),
                    (Tab::Efficiency, "Efficiency"),
                    (Tab::Faults, "Faults"),
                    (Tab::Sensors, "Sensors"),
                    (Tab::Mission, "Mission"),
                    (Tab::Signals, "Signals"),
                ] {
                    ui.selectable_value(&mut edited.tab, tab, name);
                }
            });
            ui.separator();
            if edited.tab == Tab::Faults {
                broken_parts(ui, &mut edited.faults);
                return;
            }
            if edited.tab == Tab::Sensors {
                sensors_tab(ui, &mut edited.sensors, flight.trace());
                return;
            }
            if edited.tab == Tab::Mission {
                mission::mission_tab(ui, &mut edited, &mut flight, &build.0, &mut simulated);
                return;
            }
            if edited.tab == Tab::Signals {
                mission::signals_tab(ui, &mut edited.signals);
                return;
            }
            if edited.tab != Tab::Tuning {
                if figures.as_ref().is_none_or(|(b, _)| *b != build.0) {
                    *figures = Some((build.0.clone(), Figures::new(&build.0)));
                }
                match &*figures {
                    Some((_, Some(figures))) if edited.tab == Tab::Battery => {
                        energy::battery_tab(ui, &mut edited, &flight, &build.0, figures);
                    }
                    Some((_, Some(figures))) => energy::efficiency_tab(ui, figures),
                    _ => {
                        ui.label("Finish the drone in Build first.");
                    }
                }
                return;
            }
            ui.horizontal(|ui| {
                for (name, preset) in presets() {
                    ui.selectable_value(&mut gains, preset, name);
                }
            });
            sliders(ui, &mut gains);
            ui.separator();

            if last.as_ref().is_none_or(|(b, g, _)| *b != build.0 || *g != gains) {
                let response = Airframe::new(&build.0).map(|air| step_response(&air, gains));
                *last = Some((build.0.clone(), gains, response));
            }
            match &*last {
                Some((_, _, Some(response))) => results(ui, response),
                _ => {
                    ui.label("Finish the drone in Build to test it.");
                }
            }
        });
    edited.gains = gains;
    settings.set_if_neq(edited);
    Ok(())
}

fn sliders(ui: &mut egui::Ui, gains: &mut Gains) {
    egui::Grid::new("gains").num_columns(2).show(ui, |ui| {
        let mut slider = |label: &str, value: &mut f32, range, help: &str| {
            ui.label(label).on_hover_text(help);
            ui.add(egui::Slider::new(value, range).max_decimals(2));
            ui.end_row();
        };
        slider("Angle P", &mut gains.angle_p, 1.0..=25.0, "How hard it turns towards the tilt you ask for.");
        slider("Rate P", &mut gains.rate_p, 5.0..=200.0, "How hard it pushes to get the turn rate right.");
        slider("Rate I", &mut gains.rate_i, 0.0..=150.0, "Builds up against a steady error, like an off-centre weight.");
        slider("Rate D", &mut gains.rate_d, 0.0..=1.5, "Brakes quick changes. A damper.");
        let mut ms = gains.delay * 1000.0;
        slider("Sensor delay, ms", &mut ms, 0.0..=30.0, "Not a gain: how late the filtered gyro reading is.");
        if (ms - gains.delay * 1000.0).abs() > 1e-3 {
            gains.delay = ms / 1000.0;
        }
    });
}

fn results(ui: &mut egui::Ui, r: &Response) {
    ui.label(format!("Step test: stick suddenly to {TEST_STEP:.0}° forward"));
    // Time runs from just before the step, which is at 0 s.
    let time = |i: usize| (i as f32 - LEAD as f32) * SAMPLE;
    let span = (time(0), time(r.angle.len() - 1));
    let timed = |values: &[f32], scale: f32| values.iter().enumerate().map(|(i, v)| (time(i), v * scale)).collect::<Vec<_>>();
    let chart = |y, marks| Chart { x: span, y, marks, at: Some((0.0, String::new())), end: format!("{:.1} s", span.1) };

    let wanted = [(span.0, 0.0), (0.0, 0.0), (0.0, TEST_STEP), (span.1, TEST_STEP)];
    let peak = r.angle.iter().copied().fold(TEST_STEP, f32::max).min(90.0);
    let dip = r.angle.iter().copied().fold(0.0, f32::min).max(-90.0);
    let marks = [(0.0, "0°".to_string()), (TEST_STEP, format!("{TEST_STEP:.0}°"))];
    plot(ui, chart((dip - 5.0, peak + 8.0), &marks), &[(&wanted, GREY), (&timed(&r.angle, 1.0), GREEN)]);
    ui.small("Tilt: wanted (grey), real (green)");

    let top = r.front.iter().chain(&r.back).copied().fold(0.4, f32::max).min(1.0) * 100.0;
    let marks = [(top, format!("{top:.0}%"))];
    plot(ui, chart((0.0, top * 1.3), &marks), &[(&timed(&r.front, 100.0), ORANGE), (&timed(&r.back, 100.0), BLUE)]);
    ui.small("Motor throttle: front (orange), back (blue)");

    ui.separator();
    let settle = r.settle.map_or("never".to_string(), |t| format!("{t:.2} s"));
    ui.label(format!("Overshoot {:.0} %    Settles in {settle}", r.overshoot));
    ui.strong(r.verdict());
}

fn sensors_tab(ui: &mut egui::Ui, sensors: &mut Sensors, trace: Option<&Trace>) {
    sensor_sliders(ui, sensors);

    let Some(trace) = trace.filter(|t| t.tilt.len() > 1) else {
        return;
    };
    ui.separator();
    let lines = |values: &std::collections::VecDeque<[f32; 2]>, apart: f32| {
        let line = |which: usize| values.iter().enumerate().map(|(i, v)| (i as f32 * apart, v[which])).collect::<Vec<_>>();
        (line(0), line(1))
    };

    let (truth, read) = lines(&trace.rates, STEP);
    let peak = trace.rates.iter().flatten().fold(20.0_f32, |a, v| a.max(v.abs()));
    let span = Trace::RATE_SAMPLES as f32 * STEP;
    ui.label("Pitch rate, last quarter second");
    let marks = [(peak, format!("{peak:.0}°/s")), (0.0, "0".to_string())];
    let chart = Chart { x: (0.0, span), y: (-peak * 1.15, peak * 1.35), marks: &marks, at: None, end: format!("{span:.2} s") };
    plot(ui, chart, &[(&read, ORANGE), (&truth, GREEN)]);
    ui.small("Real (green), gyro reading (orange)");

    let apart = Trace::TILT_EVERY as f32 * STEP;
    let (truth, believed) = lines(&trace.tilt, apart);
    let peak = trace.tilt.iter().flatten().fold(10.0_f32, |a, v| a.max(*v));
    let span = Trace::TILT_SAMPLES as f32 * apart;
    ui.label("Tilt, last 20 seconds");
    let marks = [(peak, format!("{peak:.0}°"))];
    let chart = Chart { x: (0.0, span), y: (0.0, peak * 1.35), marks: &marks, at: None, end: format!("{span:.0} s") };
    plot(ui, chart, &[(&believed, ORANGE), (&truth, GREEN)]);
    ui.small("Real (green), what the controller thinks (orange)");
}

fn broken_parts(ui: &mut egui::Ui, faults: &mut Faults) {
    let percent = |ui: &mut egui::Ui, value: &mut f32, most: f64| {
        ui.add(
            egui::Slider::new(value, 0.0..=most as f32)
                .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                .custom_parser(|s| s.trim_end_matches('%').parse::<f64>().ok().map(|v| v / 100.0)),
        );
    };
    ui.scope(|ui| {
        ui.spacing_mut().slider_width = 60.0;
        egui::Grid::new("broken").num_columns(3).show(ui, |ui| {
            ui.small("Motor");
            ui.small("Power").on_hover_text("0 % is a dead motor.");
            ui.small("Prop broken off").on_hover_text("Less thrust, and it shakes.");
            ui.end_row();
            for (i, name) in ["Front left", "Front right", "Back left", "Back right"].into_iter().enumerate() {
                ui.label(name);
                percent(ui, &mut faults.motor[i], 1.0);
                percent(ui, &mut faults.prop[i], 0.5);
                ui.end_row();
            }
        });
    });
    egui::Grid::new("weight").num_columns(2).show(ui, |ui| {
        let mut slider = |label: &str, value: &mut f32, range, suffix: &str| {
            ui.label(label);
            ui.add(egui::Slider::new(value, range).suffix(suffix).max_decimals(0));
            ui.end_row();
        };
        let (mut grams, mut at) = (faults.weight * 1000.0, faults.weight_at * 100.0);
        let before = (grams, at);
        slider("Extra weight", &mut grams, 0.0..=300.0, " g");
        slider("to the right", &mut at.x, -10.0..=10.0, " cm");
        slider("to the back", &mut at.y, -10.0..=10.0, " cm");
        // Converting there and back can change the last digit, so only write real edits.
        if (grams, at) != before {
            (faults.weight, faults.weight_at) = (grams / 1000.0, at / 100.0);
        }
    });
    if ui.button("Repair everything").clicked() {
        *faults = Faults::default();
    }
}

fn sensor_sliders(ui: &mut egui::Ui, sensors: &mut Sensors) {
    ui.horizontal(|ui| {
        for (name, preset) in Sensors::presets() {
            ui.selectable_value(sensors, preset, name);
        }
    });
    ui.add_enabled_ui(!sensors.perfect, |ui| {
        egui::Grid::new("sensors").num_columns(2).show(ui, |ui| {
            let mut slider = |label: &str, value: &mut f32, most: f32, help: &str| {
                ui.label(label).on_hover_text(help);
                ui.add(egui::Slider::new(value, 0.0..=most).max_decimals(1));
                ui.end_row();
            };
            slider("Gyro noise, °/s", &mut sensors.gyro_noise, 20.0, "Random jitter in the turn-rate reading.");
            slider("Gyro drift, °/s", &mut sensors.gyro_drift, 10.0, "A steady false reading. It adds up.");
            slider("Accel noise, m/s²", &mut sensors.accel_noise, 5.0, "Random jitter in the accelerometer.");
            slider("Accel trust", &mut sensors.trust, 2.0, "How fast it corrects the tilt estimate. 0: gyro alone.");
        });
    });
}
