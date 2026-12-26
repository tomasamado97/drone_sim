//! Fly mode: keyboard and gamepad input, the physics loop, and what you see.
//! The physics itself is in `physics::flight` and `physics::pid`.

use std::collections::VecDeque;

use bevy::prelude::*;
use bevy_egui::{EguiPrimaryContextPass, egui};

use crate::{Mode, tune};
use crate::builder::{CurrentBuild, Overlay};
use crate::model::{DroneModel, Propeller};
use crate::physics::drone::{Build, CLOCKWISE, find, motor_positions};
use crate::physics::parts::FRAMES;
use crate::physics::faults::{Faults, Sensors};
use crate::physics::nav::{Conditions, Mission, Signals, Source, Task};
use crate::physics::flight::{self, Airframe, POST_HEIGHT, POST_RADIUS, POSTS, STEP};
use crate::physics::pid::{Controller, Gains, Sticks};
use crate::physics::power::{RESERVE, low_cell_volts};
use crate::physics::swarm::{self, Drone, Formation};

/// Which page of the right-hand window is open.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Tab {
    Tuning,
    Battery,
    Efficiency,
    Faults,
    Sensors,
    Mission,
    Signals,
}

/// Where the pilot stands in the ground view.
pub const PILOT: Vec3 = Vec3::new(0.0, 1.6, 3.0);

#[derive(Resource, Clone, PartialEq)]
pub struct Settings {
    /// m/s
    pub wind: f32,
    /// Degrees. 0 blows into the nose at take-off.
    pub heading: f32,
    /// Typical gust, m/s.
    pub gusts: f32,
    pub stabilise: bool,
    pub hold_altitude: bool,
    pub pilot_view: bool,
    pub gains: Gains,
    /// How much less sensitive gamepad sticks are around the middle, 0 to 1.
    pub softness: f32,
    pub tab: Tab,
    /// How many times faster than real the battery empties.
    pub drain: f32,
    pub faults: Faults,
    pub sensors: Sensors,
    pub signals: Signals,
    pub mission: Mission,
    pub formation: Formation,
    /// What a click on the map places.
    pub placing_jammer: bool,
    /// How much ground the map shows, m.
    pub map_width: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            wind: 0.0,
            heading: 0.0,
            gusts: 0.0,
            stabilise: true,
            hold_altitude: true,
            pilot_view: false,
            gains: Gains::default(),
            softness: 0.4,
            tab: Tab::Tuning,
            drain: 1.0,
            faults: Faults::default(),
            sensors: Sensors::default(),
            signals: Signals::default(),
            mission: Mission::default(),
            formation: Formation::default(),
            placing_jammer: false,
            map_width: 120.0,
        }
    }
}

impl Settings {
    /// What the physics needs to know.
    pub fn conditions(&self) -> Conditions {
        Conditions {
            gains: self.gains,
            sensors: self.sensors,
            faults: self.faults,
            signals: self.signals,
            mission: self.mission.clone(),
            formation: self.formation,
            wind: Quat::from_rotation_y(self.heading.to_radians()) * Vec3::Z * self.wind,
            gusts: self.gusts,
            stabilise: self.stabilise,
            hold_altitude: self.hold_altitude,
        }
    }
}

/// The drone being flown. Empty if the build is missing parts.
#[derive(Resource, Default)]
pub struct Flight(Option<Craft>);

struct Craft {
    air: Airframe,
    /// One, or a swarm. The first is the one the camera and instruments follow.
    drones: Vec<Drone>,
    formation: Formation,
    /// Where it has been, seen from above.
    trail: Vec<Vec2>,
    /// Keyboard keys eased into stick positions.
    keys: Sticks,
    throttle: [f32; 4],
    /// Time not yet simulated.
    owed: f32,
    log: Log,
    trace: Trace,
    /// Extra weight built into `air`, and where.
    load: (f32, Vec2),
}

/// What the controller's sensors say, next to the truth.
#[derive(Default)]
pub struct Trace {
    /// Pitch rate at every step over the last quarter second: (truth, reading), °/s.
    pub rates: VecDeque<[f32; 2]>,
    /// Tilt over the last 20 seconds: (truth, what the controller thinks), degrees.
    pub tilt: VecDeque<[f32; 2]>,
    steps: u32,
}

impl Trace {
    pub const RATE_SAMPLES: usize = 500;
    pub const TILT_SAMPLES: usize = 400;
    /// Steps between tilt samples.
    pub const TILT_EVERY: u32 = 100;

    fn record(&mut self, state: &flight::State, control: &Controller) {
        let keep = |list: &mut VecDeque<[f32; 2]>, value, most| {
            list.push_back(value);
            if list.len() > most {
                list.pop_front();
            }
        };
        let rates = [state.rates.x, control.estimator.gyro.x].map(f32::to_degrees);
        keep(&mut self.rates, rates, Self::RATE_SAMPLES);
        if self.steps.is_multiple_of(Self::TILT_EVERY) {
            let tilt = [state.orientation, control.estimator.orientation]
                .map(|q| (q * Vec3::Y).angle_between(Vec3::Y).to_degrees());
            keep(&mut self.tilt, tilt, Self::TILT_SAMPLES);
        }
        self.steps += 1;
    }
}

/// The battery over this flight, for the charts.
struct Log {
    /// (battery seconds, volts per cell, amps)
    points: Vec<[f32; 3]>,
    clock: f32,
    next: f32,
    every: f32,
    /// Current smoothed over a couple of seconds, for "time left".
    current: f32,
}

impl Default for Log {
    fn default() -> Self {
        Log { points: Vec::new(), clock: 0.0, next: 0.0, every: 0.5, current: 0.0 }
    }
}

impl Log {
    fn record(&mut self, state: &flight::State, cells: u32, drain: f32) {
        self.current += (state.current - self.current) * STEP / 2.0;
        self.clock += STEP * drain;
        if self.clock < self.next {
            return;
        }
        self.next += self.every;
        self.points.push([self.clock, state.volts / cells as f32, state.current]);
        // Keep the whole flight, with fewer points the longer it gets.
        if self.points.len() > 600 {
            let mut i = 0;
            self.points.retain(|_| {
                i += 1;
                i % 2 == 1
            });
            self.every *= 2.0;
        }
    }
}

/// The battery as shown on screen.
pub struct Gauge<'a> {
    /// 1 is full.
    pub charge: f32,
    pub volts: f32,
    pub cell_volts: f32,
    pub current: f32,
    pub li_ion: bool,
    /// Battery seconds until only the reserve is left, at the present current.
    pub seconds_left: Option<f32>,
    pub low: bool,
    pub history: &'a [[f32; 3]],
}

impl Flight {
    /// Fresh drones on their pads.
    pub fn new(build: &Build, formation: Formation) -> Self {
        Flight(Airframe::new(build).map(|air| Craft {
            drones: swarm::line_up(&air, &formation),
            formation,
            air,
            trail: Vec::new(),
            keys: Sticks::default(),
            throttle: [0.0; 4],
            owed: 0.0,
            log: Log::default(),
            trace: Trace::default(),
            load: (0.0, Vec2::ZERO),
        }))
    }

    pub fn trace(&self) -> Option<&Trace> {
        Some(&self.0.as_ref()?.trace)
    }

    pub fn gauge(&self) -> Option<Gauge<'_>> {
        let Craft { air, drones, log, .. } = self.0.as_ref()?;
        let state = &drones[0].state;
        let (charge, cell_volts) = (air.charge(state.used_ah), state.volts / air.cells() as f32);
        let usable = (air.used_at(RESERVE) - state.used_ah).max(0.0);
        Some(Gauge {
            charge,
            volts: state.volts,
            cell_volts,
            current: state.current,
            li_ion: air.li_ion(),
            // On the ground, idling, the figure would be meaningless.
            seconds_left: (!state.on_ground && log.current > 1.0).then_some(usable / log.current * 3600.0),
            low: charge < RESERVE || cell_volts < low_cell_volts(air.li_ion()),
            history: &log.points,
        })
    }

    pub fn start_mission(&mut self) {
        if let Some(craft) = &mut self.0 {
            craft.drones.iter_mut().for_each(|d| d.autopilot.start());
        }
    }

    pub fn stop_mission(&mut self) {
        if let Some(craft) = &mut self.0 {
            craft.drones.iter_mut().for_each(|d| d.autopilot.stop());
        }
    }

    /// Every drone, the first first. Only it has a trail.
    pub fn on_map(&self) -> Vec<OnMap<'_>> {
        let Some(craft) = &self.0 else {
            return Vec::new();
        };
        let flat = |v: Vec3| Vec2::new(v.x, v.z);
        craft
            .drones
            .iter()
            .enumerate()
            .map(|(i, drone)| {
                let position = flat(drone.state.position);
                let gps = &drone.autopilot.gps;
                OnMap {
                    position,
                    believed: if gps.fix { gps.position } else { position },
                    nose: flat(drone.state.orientation * Vec3::NEG_Z).normalize_or_zero(),
                    trail: if i == 0 { &craft.trail } else { &[] },
                    crashed: drone.state.crashed,
                }
            })
            .collect()
    }

    /// Where the drone is, and which way its nose points (radians).
    pub fn view(&self) -> Option<(Vec3, f32)> {
        let state = &self.0.as_ref()?.drones[0].state;
        let forward = state.orientation * Vec3::NEG_Z;
        Some((state.position, (-forward.x).atan2(-forward.z)))
    }
}

/// The drone as the map shows it.
pub struct OnMap<'a> {
    pub position: Vec2,
    /// Where its GPS says it is.
    pub believed: Vec2,
    pub nose: Vec2,
    pub trail: &'a [Vec2],
    pub crashed: bool,
}

/// Posts and the landing pad.
#[derive(Component)]
struct Field;

pub struct FlyPlugin;

impl Plugin for FlyPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Settings>()
            .init_resource::<Flight>()
            .add_systems(Startup, setup)
            .add_systems(OnEnter(Mode::Fly), reset)
            .add_systems(Update, (show_field, fly.run_if(in_state(Mode::Fly))))
            .add_systems(EguiPrimaryContextPass, tune::window.run_if(in_state(Mode::Fly)));
    }
}

fn setup(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut materials: ResMut<Assets<StandardMaterial>>) {
    let mut paint = |r, g, b| {
        materials.add(StandardMaterial { base_color: Color::srgb(r, g, b), perceptual_roughness: 0.8, ..default() })
    };
    let (orange, white, pad) = (paint(0.9, 0.35, 0.05), paint(0.85, 0.85, 0.85), paint(0.1, 0.25, 0.5));

    let post = meshes.add(Cylinder::new(POST_RADIUS, POST_HEIGHT / 6.0));
    for (x, z) in POSTS {
        // Stripes, so height is easy to judge.
        for i in 0..6 {
            commands.spawn((
                Field,
                Mesh3d(post.clone()),
                MeshMaterial3d(if i % 2 == 0 { orange.clone() } else { white.clone() }),
                Transform::from_xyz(x, (i as f32 + 0.5) * POST_HEIGHT / 6.0, z),
                Visibility::Hidden,
            ));
        }
    }
    commands.spawn((
        Field,
        Mesh3d(meshes.add(Cylinder::new(0.35, 0.002))),
        MeshMaterial3d(pad),
        Transform::default(),
        Visibility::Hidden,
    ));
}

fn show_field(mode: Res<State<Mode>>, mut field: Query<&mut Visibility, With<Field>>) {
    let wanted = if *mode.get() == Mode::Fly { Visibility::Visible } else { Visibility::Hidden };
    for mut visibility in &mut field {
        visibility.set_if_neq(wanted);
    }
}

fn reset(build: Res<CurrentBuild>, settings: Res<Settings>, mut flight: ResMut<Flight>) {
    *flight = Flight::new(&build.0, settings.formation);
}

/// Reads the controls, runs the physics up to now, and poses the model.
#[allow(clippy::too_many_arguments)]
pub fn fly(
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    time: Res<Time>,
    build: Res<CurrentBuild>,
    mut settings: ResMut<Settings>,
    mut flight: ResMut<Flight>,
    mut drone: Query<&mut Transform, (With<DroneModel>, Without<Propeller>)>,
    mut props: Query<(&Propeller, &mut Transform), Without<DroneModel>>,
    mut gizmos: Gizmos<Overlay>,
) {
    // PS5 names: Start is Options, North is Triangle, East is Circle.
    let pressed = |button| pads.iter().any(|p| p.just_pressed(button));
    if pressed(GamepadButton::North) {
        settings.pilot_view = !settings.pilot_view;
    }
    if pressed(GamepadButton::East) {
        settings.hold_altitude = !settings.hold_altitude;
    }
    // West is Square on a PS5 pad.
    if keys.just_pressed(KeyCode::KeyF) || pressed(GamepadButton::West) {
        if settings.faults == Faults::default() {
            settings.faults.motor[1] = 0.0; // front right
        } else {
            settings.faults = Faults::default();
        }
    }
    // A changed swarm starts again on the pads.
    let changed = flight.0.as_ref().is_some_and(|c| c.formation != settings.formation);
    if changed || keys.just_pressed(KeyCode::KeyR) || pressed(GamepadButton::Start) {
        *flight = Flight::new(&build.0, settings.formation);
    }
    let Some(craft) = &mut flight.0 else {
        return;
    };
    let dt = time.delta_secs().min(0.05); // after a hiccup, slow down rather than jump

    // Keys are on or off, so ease towards them. Gamepad sticks are used as they are.
    let axis = |plus, minus| keys.pressed(plus) as i8 as f32 - keys.pressed(minus) as i8 as f32;
    let ease = |now: &mut f32, wanted: f32| *now += (wanted - *now).clamp(-5.0 * dt, 5.0 * dt);
    ease(&mut craft.keys.pitch, axis(KeyCode::ArrowUp, KeyCode::ArrowDown));
    ease(&mut craft.keys.roll, axis(KeyCode::ArrowRight, KeyCode::ArrowLeft));
    ease(&mut craft.keys.yaw, axis(KeyCode::KeyD, KeyCode::KeyA));
    ease(&mut craft.keys.climb, axis(KeyCode::KeyW, KeyCode::KeyS));
    let mut sticks = craft.keys;
    for pad in &pads {
        add_pad(&mut sticks, pad.left_stick(), pad.right_stick(), settings.softness);
    }
    let now = settings.conditions();
    let load = (settings.faults.weight, settings.faults.weight_at);
    if craft.load != load && let Some(air) = Airframe::loaded(&build.0, &settings.faults) {
        (craft.air, craft.load) = (air, load);
    }

    craft.owed += dt;
    while craft.owed >= STEP {
        craft.throttle = swarm::tick(&craft.air, &mut craft.drones, sticks, &now);
        // `tick` took this step's charge; take the rest of the speed-up.
        for Drone { state, .. } in &mut craft.drones {
            state.used_ah += state.current * STEP * (settings.drain - 1.0) / 3600.0;
        }
        let lead = &craft.drones[0];
        craft.log.record(&lead.state, craft.air.cells(), settings.drain);
        craft.trace.record(&lead.state, &lead.control);
        craft.owed -= STEP;
    }
    let position = craft.drones[0].state.position;
    let here = Vec2::new(position.x, position.z);
    if craft.trail.last().is_none_or(|p| p.distance(here) > 1.0) && craft.trail.len() < 3000 {
        craft.trail.push(here);
    }

    let state = &craft.drones[0].state;
    for mut transform in &mut drone {
        transform.rotation = state.orientation;
        transform.translation = state.position - state.orientation * craft.air.centre_of_mass;
    }
    // Slowed down: at the real speed a prop jumps most of a turn between frames.
    for (prop, mut transform) in &mut props {
        let direction = if CLOCKWISE[prop.0] { -1.0 } else { 1.0 };
        transform.rotate_y(direction * state.motor_speed[prop.0] * dt * 0.03);
    }

    draw_plan(&mut gizmos, &settings, craft);

    // Show what is wrong: a red ring for a weak motor, yellow for a broken prop, a box for weight.
    let Some(frame) = find(FRAMES, &build.0.frame) else {
        return;
    };
    // The rest of the swarm, drawn as outlines: red once crashed.
    for other in &craft.drones[1..] {
        let state = &other.state;
        let model = state.position - state.orientation * craft.air.centre_of_mass;
        let colour = if state.crashed { Color::srgb(1.0, 0.2, 0.15) } else { Color::srgb(0.4, 0.95, 0.6) };
        let flat = state.orientation * Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
        for hub in motor_positions(frame) {
            let hub = model + state.orientation * (hub + Vec3::Y * 0.025);
            gizmos.line(model, hub, colour);
            gizmos.circle(Isometry3d::new(hub, flat), frame.wheelbase * 0.25, colour);
        }
    }

    let model = state.position - state.orientation * craft.air.centre_of_mass;
    let world = |local: Vec3| model + state.orientation * local;
    let flat = state.orientation * Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    for (i, hub) in motor_positions(frame).into_iter().enumerate() {
        let mut ring = |radius, colour| {
            gizmos.circle(Isometry3d::new(world(hub + Vec3::Y * 0.025), flat), radius, colour);
        };
        if state.faults.motor[i] < 1.0 {
            ring(0.03, Color::srgb(1.0, 0.2, 0.15));
        }
        if state.faults.prop[i] > 0.0 {
            ring(0.036, Color::srgb(1.0, 0.8, 0.1));
        }
    }
    let (weight, at) = craft.load;
    if weight > 0.0 {
        let size = 0.015 + 0.03 * (weight / 0.3).cbrt();
        let transform = Transform::from_translation(world(Vec3::new(at.x, 0.04, at.y)))
            .with_rotation(state.orientation)
            .with_scale(Vec3::splat(size));
        gizmos.cube(transform, Color::srgb(1.0, 0.8, 0.1));
    }
}

/// The route, the jammer's reach and where the drone thinks it is, out on the field.
fn draw_plan(gizmos: &mut Gizmos<Overlay>, settings: &Settings, craft: &Craft) {
    let flat = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    let mut previous = Vec3::Y * 0.02;
    for point in &settings.mission.points {
        let top = Vec3::new(point.at.x, point.height, point.at.y);
        gizmos.line(top.with_y(0.0), top, Color::srgba(1.0, 1.0, 1.0, 0.35));
        gizmos.sphere(Isometry3d::from_translation(top), 0.25, Color::WHITE);
        gizmos.line(previous, top, Color::srgb(0.35, 0.7, 1.0));
        previous = top;
    }
    let signals = &settings.signals;
    if let Some((centre, radius)) = signals.area {
        let at = Vec3::new(centre.x, 0.05, centre.y);
        gizmos.circle(Isometry3d::new(at, flat), radius, Color::srgb(1.0, 0.3, 0.25));
    }
    for drone in &craft.drones {
        let gps = &drone.autopilot.gps;
        let believed = Vec3::new(gps.position.x, drone.state.position.y, gps.position.y);
        if gps.fix && believed.distance(drone.state.position) > 1.5 {
            gizmos.sphere(Isometry3d::from_translation(believed), 0.2, Color::srgb(0.95, 0.35, 0.85));
        }
    }
    if craft.drones.len() > 1 {
        for drone in &craft.drones {
            let pad = Vec3::new(drone.autopilot.home.x, 0.01, drone.autopilot.home.y);
            gizmos.circle(Isometry3d::new(pad, flat), 0.35, Color::srgb(0.35, 0.7, 1.0));
        }
    }
}

/// Adds gamepad sticks in the usual RC layout: left is up/turn, right is tilt.
fn add_pad(sticks: &mut Sticks, left: Vec2, right: Vec2, softness: f32) {
    // "Expo", as on RC transmitters: gentle near the middle, full travel unchanged.
    let soften = |v: f32| v * (1.0 - softness + softness * v * v);
    let add = |to: &mut f32, v: f32| *to = (*to + soften(v)).clamp(-1.0, 1.0);
    add(&mut sticks.yaw, left.x);
    add(&mut sticks.climb, left.y);
    add(&mut sticks.roll, right.x);
    add(&mut sticks.pitch, right.y);
}

/// A square showing where a stick is.
fn stick_box(ui: &mut egui::Ui, at: Vec2) {
    let (area, _) = ui.allocate_exact_size(egui::Vec2::splat(56.0), egui::Sense::hover());
    let painter = ui.painter_at(area);
    let line = egui::Stroke::new(1.0, egui::Color32::from_gray(60));
    painter.rect_filled(area, 4.0, egui::Color32::from_gray(15));
    painter.hline(area.x_range(), area.center().y, line);
    painter.vline(area.center().x, area.y_range(), line);
    let dot = area.center() + egui::vec2(at.x, -at.y) * 24.0;
    painter.circle_filled(dot, 4.0, egui::Color32::from_rgb(90, 200, 255));
}

fn gamepad_section(ui: &mut egui::Ui, settings: &mut Settings, pad: Option<(&str, &Gamepad)>) {
    let Some((name, pad)) = pad else {
        ui.label("No gamepad found.");
        ui.small("PS5: USB cable, or Bluetooth (hold Create + PS until the light blinks).");
        return;
    };
    ui.label(name);
    ui.horizontal(|ui| {
        stick_box(ui, pad.left_stick());
        stick_box(ui, pad.right_stick());
    });
    ui.small("Left: up/down, turn. Right: tilt.\nOptions: reset. Triangle: camera. Circle: altitude hold.\nSquare: fail a motor, or repair.");
    ui.horizontal(|ui| {
        ui.label("Stick softness").on_hover_text("Less sensitive around the middle.");
        ui.add(egui::Slider::new(&mut settings.softness, 0.0..=0.8).show_value(false));
    });
}

/// Returns true when the reset button is pressed.
pub fn panel(
    ui: &mut egui::Ui,
    settings: &mut Settings,
    flight: &Flight,
    missing: &[&str],
    pad: Option<(&str, &Gamepad)>,
) -> bool {
    let Some(craft) = &flight.0 else {
        ui.label("This drone cannot fly yet. In Build, fit:");
        for part in missing {
            ui.label(format!("• {part}"));
        }
        return false;
    };
    let lead = &craft.drones[0];
    let state = &lead.state;
    let Some(gauge) = flight.gauge() else {
        return false;
    };

    if state.crashed {
        ui.colored_label(egui::Color32::from_rgb(255, 90, 70), "CRASHED. Press R to reset.");
    }
    if gauge.charge <= 0.0 {
        ui.colored_label(egui::Color32::from_rgb(255, 90, 70), "BATTERY EMPTY. Press R for a fresh one.");
    } else if gauge.low {
        ui.colored_label(egui::Color32::from_rgb(255, 180, 60), "LOW BATTERY: land now.");
    }
    let orange = egui::Color32::from_rgb(255, 180, 60);
    if settings.faults != Faults::default() {
        ui.colored_label(orange, "Something is broken. F repairs it.");
    }
    if !settings.sensors.perfect {
        ui.colored_label(orange, "Flying on imperfect sensors.");
    }
    if craft.drones.len() > 1 {
        let crashed = craft.drones.iter().filter(|d| d.state.crashed).count();
        ui.label(format!("Swarm of {}, {crashed} crashed. Readouts are drone 1's.", craft.drones.len()));
    }
    let autopilot = &lead.autopilot;
    let here = Vec2::new(state.position.x, state.position.z);
    if settings.signals.deaf(here) {
        ui.colored_label(orange, "Radio jammed: your sticks are not heard.");
    }
    if autopilot.gps.distrusted {
        ui.colored_label(orange, "GPS looks false: ignoring it.");
    }
    let stand_in = match autopilot.gps.source {
        _ if !autopilot.gps.fix => settings.signals.jam_gps.then_some("No GPS."),
        Source::Camera => Some("Navigating by camera: position drifts."),
        Source::Teammate => Some("Position from a teammate."),
        Source::Gps => None,
    };
    if let Some(text) = stand_in {
        ui.colored_label(orange, text);
    }
    if autopilot.task != Task::Manual {
        ui.strong(autopilot.status());
    }
    egui::Grid::new("readouts").num_columns(2).show(ui, |ui| {
        let mut row = |label: &str, value: String| {
            ui.label(label);
            ui.label(value);
            ui.end_row();
        };
        let ground_speed = Vec2::new(state.velocity.x, state.velocity.z).length();
        let tilt = (state.orientation * Vec3::Y).angle_between(Vec3::Y).to_degrees();
        row("Height", format!("{:.1} m", state.position.y));
        row("Speed over ground", format!("{ground_speed:.1} m/s"));
        // Adding zero turns "-0.0" into "0.0".
        row("Climb", format!("{:+.1} m/s", (state.velocity.y * 10.0).round() / 10.0 + 0.0));
        row("Tilt", format!("{tilt:.0}°"));
        row("Battery", format!("{:.1} V ({:.2} V per cell)", gauge.volts, gauge.cell_volts));
        row("Charge", format!("{:.0} %", gauge.charge.max(0.0) * 100.0));
        row("Current", format!("{:.1} A", gauge.current));
        let left = match gauge.seconds_left {
            _ if gauge.charge <= RESERVE => "land now".into(),
            Some(s) => format!("about {}:{:02}", s as u32 / 60, s as u32 % 60),
            None => "-".into(),
        };
        row("Time left", left);
    });

    ui.label("Motor throttle (front at top)");
    egui::Grid::new("motors").num_columns(2).show(ui, |ui| {
        for (i, throttle) in craft.throttle.iter().enumerate() {
            let shown = if state.crashed { 0.0 } else { *throttle };
            ui.add(egui::ProgressBar::new(shown).desired_width(110.0).text(format!("{:.0}%", shown * 100.0)));
            if i % 2 == 1 {
                ui.end_row();
            }
        }
    });
    ui.separator();

    ui.checkbox(&mut settings.stabilise, "Flight controller")
        .on_hover_text("Off: sticks drive the motors directly. Try it and see why drones need one.");
    ui.add_enabled(settings.stabilise, egui::Checkbox::new(&mut settings.hold_altitude, "Altitude hold"))
        .on_hover_text("On: W/S choose climb speed. Off: W/S move the throttle.");
    ui.horizontal(|ui| {
        ui.label("Camera");
        ui.selectable_value(&mut settings.pilot_view, false, "follow");
        ui.selectable_value(&mut settings.pilot_view, true, "from the ground");
    });
    egui::Grid::new("weather").num_columns(2).show(ui, |ui| {
        let mut slider = |label: &str, value: &mut f32, max: f32, suffix: &str| {
            ui.label(label);
            ui.add(egui::Slider::new(value, 0.0..=max).suffix(suffix));
            ui.end_row();
        };
        slider("Wind", &mut settings.wind, 10.0, " m/s");
        slider("Wind from", &mut settings.heading, 360.0, "°");
        slider("Gusts", &mut settings.gusts, 4.0, " m/s");
    });
    ui.separator();
    ui.label("W / S: up and down\nA / D: turn\nArrows: tilt to move\nR: reset\nF: fail a motor, or repair");
    let reset = ui.button("Reset").clicked();
    ui.separator();
    gamepad_section(ui, settings, pad);
    reset
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gamepad_sticks_follow_the_rc_layout() {
        let mut sticks = Sticks::default();
        add_pad(&mut sticks, Vec2::new(0.5, 1.0), Vec2::new(-1.0, -0.5), 0.4);
        assert_eq!((sticks.climb, sticks.roll), (1.0, -1.0)); // full travel stays full
        assert!((sticks.yaw - 0.35).abs() < 1e-6, "{}", sticks.yaw); // softened in the middle
        assert!((sticks.pitch + 0.35).abs() < 1e-6, "{}", sticks.pitch);
    }
}
