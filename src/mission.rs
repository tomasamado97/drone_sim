//! The Mission page (a map to plan a route on) and the Signals page (jamming, spoofing).

use bevy::prelude::Vec2;
use bevy_egui::egui::{self, Color32, Pos2, Stroke};

use crate::chart::{BLUE, GREEN, GREY, ORANGE};
use crate::fly::{Flight, Settings};
use crate::physics::drone::Build;
use crate::physics::flight::POSTS;
use crate::physics::nav::{self, Conditions, Failsafe, Mission, Preview, Signals, Waypoint};

pub const RED: Color32 = Color32::from_rgb(255, 90, 70);
const PINK: Color32 = Color32::from_rgb(235, 90, 220);
/// Points can be placed this far from home, m.
const FIELD: f32 = 110.0;

/// The last simulation, and what it was made with.
pub type Simulated = Option<(Build, Conditions, Preview)>;

pub fn mission_tab(ui: &mut egui::Ui, settings: &mut Settings, flight: &mut Flight, build: &Build, simulated: &mut Simulated) {
    map(ui, settings, flight, simulated.as_ref().map(|s| &s.2));
    ui.horizontal(|ui| {
        ui.label("Click places");
        ui.selectable_value(&mut settings.placing_jammer, false, "route point");
        ui.selectable_value(&mut settings.placing_jammer, true, "jammer circle");
    });
    ui.small("Drag a point to move it, right-click to remove it. North is up.");
    ui.horizontal(|ui| {
        ui.label("Map width");
        ui.add(egui::Slider::new(&mut settings.map_width, 60.0..=2.0 * FIELD).suffix(" m").max_decimals(0));
    });

    let ready = !settings.mission.points.is_empty();
    ui.horizontal(|ui| {
        if ui.add_enabled(ready, egui::Button::new("Simulate")).on_hover_text("Fly it ahead of time, with the present wind, faults and jammers.").clicked() {
            let now = settings.conditions();
            *simulated = nav::preview(build, &now).map(|preview| (build.clone(), now, preview));
        }
        if ui.add_enabled(ready, egui::Button::new("Fly it")).on_hover_text("Puts a fresh drone on the pad and starts.").clicked() {
            *flight = Flight::new(build);
            flight.start_mission();
        }
        if ui.button("Stop").on_hover_text("You take over. Moving a stick does the same.").clicked() {
            flight.stop_mission();
        }
    });
    if let Some((built, with, result)) = simulated {
        if *built != *build || *with != settings.conditions() {
            ui.colored_label(ORANGE, "Something changed since this simulation.");
        }
        let colour = if result.outcome == "Route flown" { GREEN } else { RED };
        ui.colored_label(colour, &result.outcome);
        ui.label(format!(
            "{} of {} points, {}:{:02}, {:.0} % battery left\nEnds {:.0} m from home",
            result.reached,
            with.mission.points.len(),
            result.seconds as u32 / 60,
            result.seconds as u32 % 60,
            result.charge.max(0.0) * 100.0,
            result.from_home,
        ));
    }
    ui.separator();

    let mission = &mut settings.mission;
    let mut remove = None;
    egui::Grid::new("points").num_columns(3).show(ui, |ui| {
        for (i, point) in mission.points.iter_mut().enumerate() {
            ui.label(format!("Point {}, {:.0} m out", i + 1, point.at.length()));
            ui.add(egui::DragValue::new(&mut point.height).range(1.0..=40.0).speed(0.1).suffix(" m high").max_decimals(1));
            if ui.small_button("remove").clicked() {
                remove = Some(i);
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        mission.points.remove(i);
    }
    ui.horizontal(|ui| {
        ui.label("Speed");
        ui.add(egui::Slider::new(&mut mission.speed, 2.0..=15.0).suffix(" m/s").max_decimals(1));
    });
    ui.checkbox(&mut mission.return_home, "Fly home after the last point");
    ui.horizontal(|ui| {
        if ui.button("Example route").clicked() {
            *mission = Mission::example();
        }
        if ui.button("Clear").clicked() {
            mission.points.clear();
        }
    });
    let plural = if mission.points.len() == 1 { "" } else { "s" };
    ui.label(format!("Route: {} point{plural}, {:.0} m", mission.points.len(), mission.length()));
}

fn map(ui: &mut egui::Ui, settings: &mut Settings, flight: &Flight, preview: Option<&Preview>) {
    let side = 290.0;
    let (response, painter) = ui.allocate_painter(egui::Vec2::splat(side), egui::Sense::click_and_drag());
    let area = response.rect;
    let painter = painter.with_clip_rect(area);
    let scale = side / settings.map_width;
    let screen = |at: Vec2| area.center() + egui::vec2(at.x, at.y) * scale;
    let world = |at: Pos2| {
        let away = (at - area.center()) / scale;
        Vec2::new(away.x, away.y).clamp(Vec2::splat(-FIELD), Vec2::splat(FIELD))
    };

    // Clicks and drags.
    let points = &mut settings.mission.points;
    let near = |points: &[Waypoint], at: Pos2| points.iter().position(|p| screen(p.at).distance(at) < 10.0);
    let dragged = response.id.with("dragged");
    if settings.placing_jammer {
        if (response.clicked() || response.dragged()) && let Some(at) = response.interact_pointer_pos() {
            let radius = settings.signals.area.map_or(15.0, |(_, radius)| radius);
            settings.signals.area = Some((world(at), radius));
        }
    } else {
        if response.drag_started() {
            let from = ui.input(|i| i.pointer.press_origin());
            let found = from.and_then(|at| near(points, at));
            ui.data_mut(|d| d.insert_temp(dragged, found));
        }
        if response.dragged()
            && let Some(at) = response.interact_pointer_pos()
            && let Some(Some(i)) = ui.data(|d| d.get_temp::<Option<usize>>(dragged))
            && let Some(point) = points.get_mut(i)
        {
            point.at = world(at);
        }
        if let Some(at) = response.interact_pointer_pos() {
            if response.secondary_clicked() {
                if let Some(i) = near(points, at) {
                    points.remove(i);
                }
            } else if response.clicked() && near(points, at).is_none() {
                let height = points.last().map_or(5.0, |p| p.height);
                points.push(Waypoint { at: world(at), height });
            }
        }
    }

    // Ground, with a line every 20 m.
    painter.rect_filled(area, 4.0, Color32::from_gray(15));
    let faint = Stroke::new(1.0, Color32::from_gray(40));
    for i in -5..=5 {
        let at = screen(Vec2::splat(i as f32 * 20.0));
        painter.vline(at.x, area.y_range(), faint);
        painter.hline(area.x_range(), at.y, faint);
    }
    if let Some((centre, radius)) = settings.signals.area {
        painter.circle(screen(centre), radius * scale, RED.gamma_multiply(0.15), Stroke::new(1.0, RED));
    }
    for (x, z) in POSTS {
        painter.circle_filled(screen(Vec2::new(x, z)), 2.0, ORANGE);
    }
    painter.rect_filled(egui::Rect::from_center_size(screen(Vec2::ZERO), egui::Vec2::splat(8.0)), 1.0, BLUE);

    let line = |points: Vec<Pos2>, width, colour| painter.add(egui::Shape::line(points, Stroke::new(width, colour)));
    let mission = &settings.mission;
    let mut route: Vec<Pos2> = std::iter::once(Vec2::ZERO).chain(mission.points.iter().map(|p| p.at)).map(screen).collect();
    if mission.return_home && !mission.points.is_empty() {
        route.push(screen(Vec2::ZERO));
    }
    line(route, 1.0, GREY);
    if let Some(preview) = preview {
        line(preview.track.iter().map(|&p| screen(p)).collect(), 1.5, BLUE);
    }
    if let Some(on_map) = flight.on_map() {
        line(on_map.trail.iter().map(|&p| screen(p)).collect(), 1.5, GREEN);
        let at = screen(on_map.position);
        painter.circle_filled(at, 4.0, GREEN);
        painter.line_segment([at, at + egui::vec2(on_map.nose.x, on_map.nose.y) * 11.0], Stroke::new(2.0, GREEN));
        if on_map.believed.distance(on_map.position) > 1.5 {
            painter.circle_stroke(screen(on_map.believed), 5.0, Stroke::new(1.5, PINK));
        }
    }
    for (i, point) in mission.points.iter().enumerate() {
        let at = screen(point.at);
        painter.circle(at, 8.0, Color32::from_gray(15), Stroke::new(1.5, Color32::WHITE));
        painter.text(at, egui::Align2::CENTER_CENTER, i + 1, egui::FontId::proportional(10.0), Color32::WHITE);
    }
    ui.small("Grid 20 m. Blue: simulated. Green: flown. Pink ring: where the drone thinks it is.");
}

pub fn signals_tab(ui: &mut egui::Ui, signals: &mut Signals) {
    ui.strong("Radio link to the pilot");
    ui.checkbox(&mut signals.jam_radio, "Jam it").on_hover_text("Your sticks are no longer heard.");
    ui.horizontal(|ui| {
        ui.label("Then");
        ui.selectable_value(&mut signals.failsafe, Failsafe::CarryOn, "carry on");
        ui.selectable_value(&mut signals.failsafe, Failsafe::ReturnHome, "return home");
        ui.selectable_value(&mut signals.failsafe, Failsafe::Land, "land");
    });
    ui.separator();
    ui.strong("GPS");
    ui.checkbox(&mut signals.jam_gps, "Jam it").on_hover_text("No position at all. The autopilot is blind.");
    ui.checkbox(&mut signals.spoof, "Spoof it").on_hover_text("A false position that looks real.");
    ui.add_enabled_ui(signals.spoof, |ui| {
        egui::Grid::new("spoof").num_columns(2).show(ui, |ui| {
            let mut slider = |label: &str, slider: egui::Slider| {
                ui.label(label);
                ui.add(slider.max_decimals(1));
                ui.end_row();
            };
            slider("Push by", egui::Slider::new(&mut signals.spoof_distance, 0.0..=60.0).suffix(" m"));
            slider("Towards", egui::Slider::new(&mut signals.spoof_bearing, 0.0..=360.0).suffix("°"));
            slider("Pull speed", egui::Slider::new(&mut signals.spoof_speed, 0.5..=200.0).logarithmic(true).suffix(" m/s"));
        });
    });
    ui.checkbox(&mut signals.check_gps, "Defence: reject position jumps")
        .on_hover_text("Catches a fast false signal. Try a slow one.");
    ui.separator();
    ui.strong("Where the attacks reach");
    ui.horizontal(|ui| {
        if ui.selectable_label(signals.area.is_none(), "everywhere").clicked() {
            signals.area = None;
        }
        if ui.selectable_label(signals.area.is_some(), "inside a circle").clicked() && signals.area.is_none() {
            signals.area = Some((Vec2::new(20.0, -30.0), 15.0));
        }
    });
    if let Some((_, radius)) = &mut signals.area {
        ui.horizontal(|ui| {
            ui.label("Radius");
            ui.add(egui::Slider::new(radius, 5.0..=60.0).suffix(" m").max_decimals(0));
        });
        ui.small("Move it on the Mission map (click places: jammer circle).");
    }
    if ui.button("Stop all attacks").clicked() {
        (signals.jam_radio, signals.jam_gps, signals.spoof) = (false, false, false);
    }
}
