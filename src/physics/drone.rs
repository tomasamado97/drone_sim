//! A build (which parts, where) and everything computed from it.
//! Body axes match Bevy: +X right, +Y up, -Z forward. Origin is the frame centre.

use std::f32::consts::FRAC_1_SQRT_2;

use bevy::math::{Mat3, Vec3};
use serde::{Deserialize, Serialize};

use super::parts::*;
use super::rotor;

pub const GRAVITY: f32 = 9.81;
pub const NOMINAL_CELL_VOLTS: f32 = 3.7;
/// How far the battery and payload can slide from the centre, forward or back.
pub const SLIDE_LIMIT: f32 = 0.06;

/// What the user chose. Parts are stored by name so saved files survive catalog reordering.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Build {
    pub frame: Option<String>,
    pub motor: Option<String>,
    pub prop: Option<String>,
    pub esc: Option<String>,
    pub battery: Option<String>,
    pub flight_controller: Option<String>,
    pub payload: Option<String>,
    /// Metres along Z; positive is towards the back.
    pub battery_z: f32,
    pub battery_underneath: bool,
    pub payload_z: f32,
}

impl Build {
    pub fn example() -> Self {
        Build {
            frame: Some("5 inch freestyle".into()),
            motor: Some("2207 1950KV".into()),
            prop: Some("5x4.3 three-blade".into()),
            esc: Some("50 A".into()),
            battery: Some("6S 1100 mAh".into()),
            flight_controller: Some("Standard".into()),
            ..Build::default()
        }
    }

    pub fn to_ron(&self) -> String {
        ron::ser::to_string_pretty(self, Default::default()).expect("Build is always serializable")
    }

    /// Reads a saved file. Positions are clamped because the file may be hand edited.
    pub fn from_ron(text: &str) -> Result<Self, ron::error::SpannedError> {
        let mut build: Build = ron::from_str(text)?;
        let clamp = |z: f32| if z.is_finite() { z.clamp(-SLIDE_LIMIT, SLIDE_LIMIT) } else { 0.0 };
        build.battery_z = clamp(build.battery_z);
        build.payload_z = clamp(build.payload_z);
        Ok(build)
    }
}

pub fn find<T: Part>(list: &'static [T], name: &Option<String>) -> Option<&'static T> {
    let name = name.as_deref()?;
    list.iter().find(|part| part.name() == name)
}

/// Which way each motor turns seen from above, in `motor_positions` order.
/// Neighbours turn opposite ways, so their twisting forces on the frame cancel.
pub const CLOCKWISE: [bool; 4] = [true, false, false, true];

/// Motor positions in X layout: front left, front right, back left, back right.
pub fn motor_positions(frame: &Frame) -> [Vec3; 4] {
    let d = frame.wheelbase / 2.0 * FRAC_1_SQRT_2;
    [(-d, -d), (d, -d), (-d, d), (d, d)].map(|(x, z)| Vec3::new(x, 0.0, z))
}

pub const PLATE: Vec3 = Vec3::new(0.045, 0.012, 0.09);
pub const ARM_HEIGHT: f32 = 0.006;

pub fn battery_position(build: &Build, battery: &Battery) -> Vec3 {
    let offset = PLATE.y / 2.0 + battery.size[1] / 2.0;
    let y = if build.battery_underneath { -offset } else { offset };
    Vec3::new(0.0, y, build.battery_z)
}

pub fn payload_position(build: &Build, payload: &Payload) -> Vec3 {
    // Hangs under the frame, or under the battery if that is also underneath.
    let battery_height = match find(BATTERIES, &build.battery) {
        Some(b) if build.battery_underneath => b.size[1],
        _ => 0.0,
    };
    Vec3::new(0.0, -(PLATE.y / 2.0 + battery_height + payload.size[1] / 2.0), build.payload_z)
}

/// A solid box: the building block for mass and inertia.
pub struct MassBox {
    pub mass: f32,
    pub position: Vec3,
    pub size: Vec3,
}

/// Total mass, centre of mass, and inertia tensor about the centre of mass.
pub fn mass_properties(boxes: &[MassBox]) -> (f32, Vec3, Mat3) {
    let mass: f32 = boxes.iter().map(|b| b.mass).sum();
    if mass <= 0.0 {
        return (0.0, Vec3::ZERO, Mat3::ZERO);
    }
    let centre = boxes.iter().map(|b| b.position * b.mass).sum::<Vec3>() / mass;
    let mut inertia = Mat3::ZERO;
    for b in boxes {
        // The box about its own centre...
        let s = b.size * b.size;
        inertia += Mat3::from_diagonal(Vec3::new(s.y + s.z, s.x + s.z, s.x + s.y) * (b.mass / 12.0));
        // ...plus the parallel axis theorem to move it to the drone's centre of mass.
        let r = b.position - centre;
        let outer = Mat3::from_cols(r * r.x, r * r.y, r * r.z);
        inertia += (Mat3::from_diagonal(Vec3::splat(r.length_squared())) - outer) * b.mass;
    }
    (mass, centre, inertia)
}

pub fn mass_boxes(build: &Build) -> Vec<MassBox> {
    let mut boxes = Vec::new();
    let mut add = |mass, position, size| boxes.push(MassBox { mass, position, size });
    let Some(frame) = find(FRAMES, &build.frame) else {
        return boxes;
    };
    // Frame: 40% in the centre plates, 60% along the four arms.
    add(frame.mass * 0.4, Vec3::ZERO, PLATE);
    for tip in motor_positions(frame) {
        for i in 0..5 {
            let along = (i as f32 + 0.5) / 5.0;
            add(frame.mass * 0.6 / 20.0, tip * along, Vec3::splat(ARM_HEIGHT));
        }
        if let Some(motor) = find(MOTORS, &build.motor) {
            let size = Vec3::new(2.0 * motor.radius, 0.018, 2.0 * motor.radius);
            add(motor.mass, tip + Vec3::Y * 0.012, size);
        }
        // Props mount on motors, so without motors there is nothing to hold them.
        if let Some(prop) = find(PROPS, &build.prop).filter(|_| find(MOTORS, &build.motor).is_some()) {
            // A disk spinning or not has about the inertia of a box this size.
            let size = Vec3::new(prop.diameter * 0.7, 0.004, prop.diameter * 0.7);
            add(prop.mass, tip + Vec3::Y * 0.025, size);
        }
        if let Some(esc) = find(ESCS, &build.esc) {
            add(esc.mass, tip * 0.5, Vec3::new(0.015, 0.004, 0.025));
        }
    }
    if let Some(fc) = find(FLIGHT_CONTROLLERS, &build.flight_controller) {
        add(fc.mass, Vec3::ZERO, Vec3::new(0.03, 0.008, 0.03));
    }
    if let Some(battery) = find(BATTERIES, &build.battery) {
        add(battery.mass, battery_position(build, battery), Vec3::from_array(battery.size));
    }
    if let Some(payload) = find(PAYLOADS, &build.payload) {
        add(payload.mass, payload_position(build, payload), Vec3::from_array(payload.size));
    }
    boxes
}

/// One motor's operating point.
#[derive(Debug, Clone, Copy)]
pub struct Operating {
    pub rpm: f32,
    pub motor_current: f32,
    pub battery_current: f32,
}

/// Only available once frame, motors, props, ESCs and battery are all fitted.
#[derive(Debug, Clone, Copy)]
pub struct Performance {
    /// All four motors, full throttle.
    pub max_thrust: f32,
    pub thrust_to_weight: f32,
    pub full: Operating,
    /// `None` when the drone cannot lift itself.
    pub hover: Option<Operating>,
    pub hover_throttle: Option<f32>,
    pub downwash: f32,
}

#[derive(Debug)]
pub struct Report {
    pub mass: f32,
    pub centre_of_mass: Vec3,
    pub inertia: Mat3,
    pub missing: Vec<&'static str>,
    pub performance: Option<Performance>,
    pub warnings: Vec<String>,
}

fn performance(motor: &Motor, prop: &Prop, battery: &Battery, mass: f32) -> Performance {
    let rotor = rotor::hover_coefficients(prop);
    let open_volts = battery.cells as f32 * NOMINAL_CELL_VOLTS;

    // Full throttle: the battery voltage sags under load, which lowers the current.
    // Bisect for the voltage that agrees with its own current draw.
    let at = |volts: f32| {
        let w = rotor::motor_speed(motor, rotor.kq, volts);
        (w, rotor::motor_current(motor, rotor.kq * w * w))
    };
    let (mut low, mut high) = (0.0, open_volts);
    for _ in 0..40 {
        let volts = (low + high) / 2.0;
        if volts + 4.0 * at(volts).1 * battery.resistance > open_volts {
            high = volts;
        } else {
            low = volts;
        }
    }
    let (w_max, i_max) = at(low);
    let max_thrust = 4.0 * rotor.kt * w_max * w_max;
    let weight = mass * GRAVITY;
    let thrust_to_weight = max_thrust / weight;

    // Hover: each motor carries a quarter of the weight.
    let (mut hover, mut hover_throttle) = (None, None);
    if thrust_to_weight >= 1.0 {
        let w = (weight / 4.0 / rotor.kt).sqrt();
        let current = rotor::motor_current(motor, rotor.kq * w * w);
        let needed = rotor::motor_voltage(motor, w, current);
        // The ESC switches the battery on and off, so battery current = throttle * motor current.
        let mut throttle = needed / open_volts;
        for _ in 0..20 {
            throttle = needed / (open_volts - 4.0 * throttle * current * battery.resistance);
        }
        hover_throttle = Some(throttle);
        hover = Some(Operating {
            rpm: w * 60.0 / std::f32::consts::TAU,
            motor_current: current,
            battery_current: 4.0 * throttle * current,
        });
    }

    Performance {
        max_thrust,
        thrust_to_weight,
        full: Operating {
            rpm: w_max * 60.0 / std::f32::consts::TAU,
            motor_current: i_max,
            battery_current: 4.0 * i_max,
        },
        hover,
        hover_throttle,
        downwash: rotor::induced_velocity(weight / 4.0, prop.diameter),
    }
}

pub fn analyse(build: &Build) -> Report {
    let (mass, centre_of_mass, inertia) = mass_properties(&mass_boxes(build));
    let frame = find(FRAMES, &build.frame);
    let motor = find(MOTORS, &build.motor);
    let prop = find(PROPS, &build.prop);
    let esc = find(ESCS, &build.esc);
    let battery = find(BATTERIES, &build.battery);

    let missing: Vec<&str> = [
        ("frame", frame.is_none()),
        ("motors", motor.is_none()),
        ("props", prop.is_none()),
        ("ESCs", esc.is_none()),
        ("battery", battery.is_none()),
        ("flight controller", find(FLIGHT_CONTROLLERS, &build.flight_controller).is_none()),
    ]
    .into_iter()
    .filter_map(|(label, absent)| absent.then_some(label))
    .collect();

    let mut warnings = Vec::new();
    if prop.is_some() && motor.is_none() {
        warnings.push("Props are not mounted: fit motors first.".into());
    }
    if let (Some(frame), Some(prop)) = (frame, prop) {
        let spacing = frame.wheelbase * FRAC_1_SQRT_2; // between neighbouring motors
        if prop.diameter >= spacing {
            warnings.push(format!(
                "Props collide: {:.0} mm wide, motors only {:.0} mm apart.",
                prop.diameter * 1000.0,
                spacing * 1000.0
            ));
        }
    }
    if let (Some(motor), Some(battery)) = (motor, battery)
        && battery.cells > motor.max_cells
    {
        warnings.push(format!("Motors are rated for {}S, battery is {}S.", motor.max_cells, battery.cells));
    }
    if let (Some(esc), Some(battery)) = (esc, battery)
        && battery.cells > esc.max_cells
    {
        warnings.push(format!("ESCs are rated for {}S, battery is {}S.", esc.max_cells, battery.cells));
    }

    let performance = match (frame, motor, prop, esc, battery) {
        (Some(_), Some(motor), Some(prop), Some(esc), Some(battery)) => {
            let perf = performance(motor, prop, battery, mass);
            let current = perf.full.motor_current;
            if current > motor.max_current {
                warnings.push(format!(
                    "Full throttle pulls {current:.0} A per motor, motor limit is {:.0} A.",
                    motor.max_current
                ));
            }
            if current > esc.max_current {
                warnings.push(format!(
                    "Full throttle pulls {current:.0} A per motor, ESC limit is {:.0} A.",
                    esc.max_current
                ));
            }
            let battery_limit = battery.c_rating * battery.capacity_ah;
            if perf.full.battery_current > battery_limit {
                warnings.push(format!(
                    "Full throttle pulls {:.0} A, battery limit is {battery_limit:.0} A.",
                    perf.full.battery_current
                ));
            }
            if perf.thrust_to_weight < 1.0 {
                warnings.push("Too heavy: it cannot take off.".into());
            } else if perf.thrust_to_weight < 2.0 {
                warnings.push("Thrust-to-weight below 2: sluggish, little margin for wind.".into());
            }
            Some(perf)
        }
        _ => None,
    };

    let offset = Vec3::new(centre_of_mass.x, 0.0, centre_of_mass.z).length();
    if offset > 0.01 {
        warnings.push(format!(
            "Centre of mass is {:.0} mm off centre: some motors must work harder.",
            offset * 1000.0
        ));
    }

    Report { mass, centre_of_mass, inertia, missing, performance, warnings }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inertia_of_known_shapes() {
        // Two 1 kg point masses 2 m apart on X.
        let point = |x| MassBox { mass: 1.0, position: Vec3::new(x, 0.0, 0.0), size: Vec3::ZERO };
        let (mass, centre, inertia) = mass_properties(&[point(-1.0), point(1.0)]);
        assert_eq!((mass, centre), (2.0, Vec3::ZERO));
        assert_eq!(inertia, Mat3::from_diagonal(Vec3::new(0.0, 2.0, 2.0)));

        // One solid box: I = m (b^2 + c^2) / 12.
        let cube = MassBox { mass: 12.0, position: Vec3::ONE, size: Vec3::new(1.0, 2.0, 3.0) };
        let (_, _, inertia) = mass_properties(&[cube]);
        assert_eq!(inertia, Mat3::from_diagonal(Vec3::new(13.0, 10.0, 5.0)));
    }

    #[test]
    fn example_build_is_a_believable_quad() {
        let report = analyse(&Build::example());
        assert!(report.missing.is_empty());
        assert!(report.centre_of_mass.x.abs() < 1e-6);
        assert!((0.5..0.8).contains(&report.mass), "mass {}", report.mass);
        let perf = report.performance.unwrap();
        assert!((8.0..16.0).contains(&perf.thrust_to_weight), "twr {}", perf.thrust_to_weight);
        assert!((0.1..0.5).contains(&perf.hover_throttle.unwrap()), "{:?}", perf.hover_throttle);
        // Hover thrust equals weight.
        let w = perf.hover.unwrap().rpm * std::f32::consts::TAU / 60.0;
        let kt = rotor::hover_coefficients(&PROPS[1]).kt;
        assert!((4.0 * kt * w * w - report.mass * GRAVITY).abs() < 0.01);
    }

    #[test]
    fn moving_the_battery_back_moves_the_centre_of_mass() {
        let build = Build { battery_z: 0.05, ..Build::example() };
        let report = analyse(&build);
        assert!(report.centre_of_mass.z > 0.01);
        assert!(report.warnings.iter().any(|w| w.contains("off centre")));
    }

    #[test]
    fn mismatched_parts_warn() {
        let build = Build {
            prop: Some("7x3.5 two-blade".into()),
            motor: Some("2207 2550KV".into()),
            ..Build::example()
        };
        let warnings = analyse(&build).warnings.join(" ");
        assert!(warnings.contains("Props collide"), "{warnings}");
        assert!(warnings.contains("rated for 4S"), "{warnings}");
    }

    #[test]
    fn empty_build_reports_what_is_missing() {
        let report = analyse(&Build::default());
        assert_eq!(report.mass, 0.0);
        assert_eq!(report.missing.len(), 6);
        assert!(report.performance.is_none());
    }

    #[test]
    fn save_and_load_round_trip() {
        let build = Build::example();
        assert_eq!(Build::from_ron(&build.to_ron()).unwrap(), build);
        assert_eq!(Build::from_ron("(battery_z: 9.0)").unwrap().battery_z, SLIDE_LIMIT);
        assert!(Build::from_ron("nonsense").is_err());
    }
}
