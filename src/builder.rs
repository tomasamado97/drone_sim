//! Build mode: the part-picker panel and markers on the model.

use bevy::prelude::*;
use bevy_egui::egui;

use crate::physics::drone::*;
use crate::physics::parts::*;
use crate::physics::power::hover_minutes;

const SAVE_FILE: &str = "drone.ron";
/// Height of the drone above the ground while building.
pub const DISPLAY_HEIGHT: f32 = 0.15;

#[derive(Resource, Default, PartialEq)]
pub struct CurrentBuild(pub Build);

#[derive(Resource)]
pub struct CurrentReport(pub Report);

/// Gizmos that draw on top of the model, so markers inside it stay visible.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct Overlay;

pub fn analyse_build(build: Res<CurrentBuild>, mut report: ResMut<CurrentReport>) {
    report.0 = analyse(&build.0);
}

/// Empty motor mounts, the thrust centre and the centre of mass.
pub fn draw_markers(mut gizmos: Gizmos<Overlay>, build: Res<CurrentBuild>, report: Res<CurrentReport>) {
    let Some(frame) = find(FRAMES, &build.0.frame) else {
        return;
    };
    let origin = Vec3::Y * DISPLAY_HEIGHT;
    if find(MOTORS, &build.0.motor).is_none() {
        for tip in motor_positions(frame) {
            gizmos.sphere(Isometry3d::from_translation(origin + tip), 0.012, Color::srgb(0.3, 0.8, 1.0));
        }
    }
    // White cross: where the four thrusts balance. Green ball: centre of mass.
    gizmos.cross(Isometry3d::from_translation(origin), 0.015, Color::WHITE);
    let centre = origin + report.0.centre_of_mass;
    gizmos.sphere(Isometry3d::from_translation(centre), 0.006, Color::srgb(0.2, 1.0, 0.3));
}

fn pick<T: Part>(
    ui: &mut egui::Ui,
    label: &str,
    list: &'static [T],
    chosen: &mut Option<String>,
    describe: fn(&T) -> String,
) {
    ui.label(label);
    egui::ComboBox::from_id_salt(label)
        .width(190.0)
        .selected_text(chosen.as_deref().unwrap_or("none"))
        .show_ui(ui, |ui| {
            ui.selectable_value(chosen, None, "none");
            for part in list {
                ui.selectable_value(chosen, Some(part.name().to_string()), part.name())
                    .on_hover_text(describe(part));
            }
        });
    ui.end_row();
}

fn slide(ui: &mut egui::Ui, label: &str, z: &mut f32) {
    let mut mm = *z * 1000.0;
    let limit = SLIDE_LIMIT * 1000.0;
    ui.label(label).on_hover_text("Negative is towards the front.");
    if ui.add(egui::Slider::new(&mut mm, -limit..=limit).suffix(" mm").fixed_decimals(0)).changed() {
        *z = mm / 1000.0;
    }
    ui.end_row();
}

fn row(ui: &mut egui::Ui, label: &str, value: String, help: &str) {
    ui.label(label).on_hover_text(help);
    ui.label(value);
    ui.end_row();
}

pub fn panel(ui: &mut egui::Ui, build: &mut Build, report: &Report, status: &mut String) {
    ui.horizontal(|ui| {
        if ui.button("Example build").clicked() {
            *build = Build::example();
        }
        if ui.button("Clear").clicked() {
            *build = Build::default();
        }
        if ui.button("Save").clicked() {
            *status = match std::fs::write(SAVE_FILE, build.to_ron()) {
                Ok(()) => format!("Saved to {SAVE_FILE}"),
                Err(error) => format!("Save failed: {error}"),
            };
        }
        if ui.button("Load").clicked() {
            let loaded = std::fs::read_to_string(SAVE_FILE)
                .map_err(|e| e.to_string())
                .and_then(|text| Build::from_ron(&text).map_err(|e| e.to_string()));
            *status = match loaded {
                Ok(loaded) => {
                    *build = loaded;
                    format!("Loaded {SAVE_FILE}")
                }
                Err(error) => format!("Load failed: {error}"),
            };
        }
    });
    if !status.is_empty() {
        ui.small(status.as_str());
    }
    ui.separator();

    egui::Grid::new("parts").num_columns(2).show(ui, |ui| {
        pick(ui, "Frame", FRAMES, &mut build.frame, |f| {
            format!("{:.0} g, {:.0} mm motor to motor", f.mass * 1000.0, f.wheelbase * 1000.0)
        });
    });
    // Everything else needs a frame to mount on.
    ui.add_enabled_ui(build.frame.is_some(), |ui| {
        egui::Grid::new("mounted").num_columns(2).show(ui, |ui| {
            pick(ui, "Motors ×4", MOTORS, &mut build.motor, |m| {
                format!(
                    "{:.0} g, {:.0} rpm per volt, max {:.0} A, up to {}S",
                    m.mass * 1000.0, m.kv, m.max_current, m.max_cells
                )
            });
            pick(ui, "Props ×4", PROPS, &mut build.prop, |p| {
                format!(
                    "{:.0} mm wide, {:.0} mm pitch, {} blades",
                    p.diameter * 1000.0, p.pitch * 1000.0, p.blades
                )
            });
            pick(ui, "ESCs ×4", ESCS, &mut build.esc, |e| {
                format!("Speed controllers, {:.0} A each, up to {}S", e.max_current, e.max_cells)
            });
            pick(ui, "Battery", BATTERIES, &mut build.battery, |b| {
                format!(
                    "{:.0} g, {:.1} V nominal, max {:.0} A",
                    b.mass * 1000.0,
                    b.cells as f32 * NOMINAL_CELL_VOLTS,
                    b.c_rating * b.capacity_ah
                )
            });
            pick(ui, "Flight controller", FLIGHT_CONTROLLERS, &mut build.flight_controller, |f| {
                format!("{:.0} g", f.mass * 1000.0)
            });
            pick(ui, "Payload", PAYLOADS, &mut build.payload, |p| format!("{:.0} g", p.mass * 1000.0));
            slide(ui, "Battery position", &mut build.battery_z);
            ui.label("Battery underneath");
            ui.checkbox(&mut build.battery_underneath, "");
            ui.end_row();
            slide(ui, "Payload position", &mut build.payload_z);
        });
    });
    ui.separator();

    egui::Grid::new("stats").num_columns(2).striped(true).show(ui, |ui| {
        row(ui, "Mass", format!("{:.0} g", report.mass * 1000.0), "All fitted parts.");
        // Adding 0.0 turns -0 into 0.
        let c = (report.centre_of_mass * 1000.0).round() + Vec3::ZERO;
        row(
            ui,
            "Centre of mass",
            format!("{:.0} mm back, {:.0} mm up", c.z, c.y),
            "Green ball. Ideally it sits on the white cross, seen from above.",
        );
        let i = report.inertia;
        // kg·m² to g·cm²
        for (label, value, help) in [
            ("Roll inertia", i.z_axis.z, "Resistance to tipping left or right."),
            ("Pitch inertia", i.x_axis.x, "Resistance to tipping nose up or down."),
            ("Yaw inertia", i.y_axis.y, "Resistance to turning on the spot."),
        ] {
            row(ui, label, format!("{:.0} g·cm²", value * 1e7), help);
        }
        if let Some(p) = &report.performance {
            row(
                ui,
                "Max thrust",
                format!("{:.1} kgf", p.max_thrust / GRAVITY),
                "The weight all four motors could hold at full throttle. Battery sag included.",
            );
            row(
                ui,
                "Thrust-to-weight",
                format!("{:.1} : 1", p.thrust_to_weight),
                "Below 1 cannot fly. About 2 is calm, above 5 is racing.",
            );
            row(
                ui,
                "Full throttle",
                format!("{:.0} rpm, {:.0} A total", p.full.rpm, p.full.battery_current),
                "Motor speed and battery current.",
            );
            if let (Some(hover), Some(throttle)) = (p.hover, p.hover_throttle) {
                row(ui, "Hover throttle", format!("{:.0} %", throttle * 100.0), "Share of battery voltage needed to float.");
                row(
                    ui,
                    "Hover",
                    format!("{:.0} rpm, {:.1} A total", hover.rpm, hover.battery_current),
                    "Motor speed and battery current while floating.",
                );
                if let Some(battery) = find(BATTERIES, &build.battery) {
                    row(
                        ui,
                        "Hover time",
                        format!("{:.1} min", hover_minutes(battery, hover.battery_current)),
                        "Landing with 20 % left. Real drones usually manage less than this.",
                    );
                }
                row(
                    ui,
                    "Downwash at prop",
                    format!("{:.1} m/s", p.downwash),
                    "Air speed through each prop in hover. It doubles further below.",
                );
            }
        }
    });

    if !report.missing.is_empty() {
        ui.separator();
        ui.label(format!("Still needed: {}", report.missing.join(", ")));
    }
    for warning in &report.warnings {
        ui.colored_label(egui::Color32::from_rgb(255, 180, 60), format!("⚠ {warning}"));
    }
}
