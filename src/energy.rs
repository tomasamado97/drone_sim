//! The Battery and Efficiency tabs. The sums are in `physics::power`.

use bevy_egui::egui;

use crate::chart::{BLUE, Chart, GREEN, ORANGE, plot};
use crate::fly;
use crate::physics::drone::{Build, analyse, find};
use crate::physics::flight::Airframe;
use crate::physics::parts::{BATTERIES, MOTORS};
use crate::physics::power::{Trim, hover_minutes, low_cell_volts};

/// Everything that only changes when the build does.
pub struct Figures {
    /// (grams of thrust, grams per watt)
    curve: Vec<(f32, f32)>,
    hover: (f32, f32),
    /// Level flight at 1, 2, 3 … m/s, as far as it can go.
    trims: Vec<Trim>,
    batteries: Vec<Choice>,
}

/// What this drone would do with another battery.
struct Choice {
    name: &'static str,
    grams: f32,
    minutes: Option<f32>,
    thrust_to_weight: f32,
    too_many_cells: bool,
}

impl Figures {
    pub fn new(build: &Build) -> Option<Self> {
        let air = Airframe::new(build)?;
        let motor = find(MOTORS, &build.motor)?;
        let batteries = BATTERIES
            .iter()
            .filter_map(|battery| {
                let other = Build { battery: Some(battery.name.into()), ..build.clone() };
                let report = analyse(&other);
                let performance = report.performance?;
                Some(Choice {
                    name: battery.name,
                    grams: report.mass * 1000.0,
                    minutes: performance.hover.map(|h| hover_minutes(battery, h.battery_current)),
                    thrust_to_weight: performance.thrust_to_weight,
                    too_many_cells: battery.cells > motor.max_cells,
                })
            })
            .collect();
        Some(Figures {
            curve: air.efficiency_curve(),
            hover: air.hover_efficiency(),
            trims: (1..=60).map_while(|v| air.level_flight(v as f32)).collect(),
            batteries,
        })
    }
}

fn clock(seconds: f32) -> String {
    format!("{}:{:02}", seconds as u32 / 60, seconds as u32 % 60)
}

pub fn battery_tab(ui: &mut egui::Ui, settings: &mut fly::Settings, flight: &fly::Flight, build: &Build, figures: &Figures) {
    let Some(gauge) = flight.gauge() else {
        return;
    };
    ui.horizontal(|ui| {
        ui.label("Battery time").on_hover_text("Empties the battery faster, so you need not wait. Flying is unchanged.");
        ui.add(egui::Slider::new(&mut settings.drain, 1.0..=20.0).suffix("×").fixed_decimals(0));
    });
    let text = format!("{:.0} % charge", gauge.charge.max(0.0) * 100.0);
    ui.add(egui::ProgressBar::new(gauge.charge.clamp(0.0, 1.0)).text(text));

    let end = gauge.history.last().map_or(10.0, |p| p[0]).max(10.0);
    let points = |i: usize| gauge.history.iter().map(|p| (p[0], p[i])).collect::<Vec<_>>();
    let low = low_cell_volts(gauge.li_ion);
    let full = |end: f32| format!("{} ", clock(end));
    ui.label("Voltage per cell, under load");
    plot(
        ui,
        Chart {
            x: (0.0, end),
            y: (low - 0.4, 4.3),
            marks: &[(low, format!("land at {low:.1} V")), (4.2, "4.2 V full".into())],
            at: None,
            end: full(end),
        },
        &[(&points(1), GREEN)],
    );
    let top = gauge.history.iter().map(|p| p[2]).fold(10.0, f32::max);
    ui.label("Current from the battery");
    plot(
        ui,
        Chart {
            x: (0.0, end),
            y: (0.0, top * 1.2),
            marks: &[(top, format!("{top:.0} A"))],
            at: None,
            end: full(end),
        },
        &[(&points(2), ORANGE)],
    );

    ui.separator();
    ui.label("This drone with each battery, hovering:");
    egui::Grid::new("batteries").num_columns(4).striped(true).show(ui, |ui| {
        for heading in ["Battery", "All up", "Time", "Thrust : weight"] {
            ui.small(heading);
        }
        ui.end_row();
        for choice in &figures.batteries {
            let chosen = build.battery.as_deref() == Some(choice.name);
            let name = egui::RichText::new(choice.name);
            ui.label(if chosen { name.strong().color(GREEN) } else { name });
            ui.label(format!("{:.0} g", choice.grams));
            ui.label(choice.minutes.map_or("cannot lift".into(), |m| format!("{m:.1} min")));
            if choice.too_many_cells {
                ui.label("too many cells").on_hover_text("The motors are not rated for this voltage.");
            } else {
                ui.label(format!("{:.1}", choice.thrust_to_weight));
            }
            ui.end_row();
        }
    });
    ui.small("Sums, landing with 20 % left. Real drones usually manage less.");
}

pub fn efficiency_tab(ui: &mut egui::Ui, figures: &Figures) {
    let (hover_grams, hover_efficiency) = figures.hover;
    ui.label("Grams lifted per watt, against total thrust");
    let most = figures.curve.iter().map(|p| p.1).fold(0.0, f32::max);
    let thrust = figures.curve.last().map_or(1.0, |p| p.0);
    plot(
        ui,
        Chart {
            x: (0.0, thrust),
            y: (0.0, most * 1.1),
            marks: &[(hover_efficiency, format!("{hover_efficiency:.1} g/W"))],
            at: Some((hover_grams, "hover".into())),
            end: format!("{:.1} kg ", thrust / 1000.0),
        },
        &[(&figures.curve, BLUE)],
    );
    ui.small("Pushing harder costs more for every extra gram.");

    ui.separator();
    ui.label("Range against forward speed, calm air");
    let ranges: Vec<(f32, f32)> = figures.trims.iter().enumerate().map(|(i, t)| ((i + 1) as f32, t.range_km)).collect();
    let Some(&(best_speed, best)) = ranges.iter().max_by(|a, b| a.1.total_cmp(&b.1)) else {
        ui.label("It cannot fly forward.");
        return;
    };
    let fastest = ranges.len() as f32;
    plot(
        ui,
        Chart {
            x: (0.0, fastest),
            y: (0.0, best * 1.15),
            marks: &[(best, format!("{best:.1} km"))],
            at: Some((best_speed, "best".into())),
            end: format!("{fastest:.0} m/s "),
        },
        &[(&[&[(0.0, 0.0)], ranges.as_slice()].concat(), GREEN)],
    );
    let at_best = figures.trims[best_speed as usize - 1];
    egui::Grid::new("trim").num_columns(2).show(ui, |ui| {
        ui.label("Best range");
        ui.label(format!("{best:.1} km at {best_speed:.0} m/s"));
        ui.end_row();
        ui.label("There");
        ui.label(format!("{:.0}° tilt, {:.1} A, {:.0} W", at_best.tilt, at_best.current, at_best.watts));
        ui.end_row();
        ui.label("Lasts");
        ui.label(format!("{:.1} min", at_best.minutes));
        ui.end_row();
    });
    ui.small("Too slow: time runs out. Too fast: drag eats the charge. Real rotors also save power at medium speed; this model leaves that out.");
}
