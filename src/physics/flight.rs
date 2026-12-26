//! The drone as a rigid body in free flight: motors, props, battery, drag, wind,
//! ground contact and crashes. World axes: +Y up, the drone starts facing -Z.

use bevy::math::{Mat3, Quat, Vec3};

use super::drone::*;
use super::faults::{Faults, Noise};
use super::parts::*;
use super::power::{AVIONICS_CURRENT, cell_volts};
use super::rotor::{self, AIR_DENSITY, RotorCoefficients, RotorTable};
use super::tunnel;

/// Physics step. Ground contact is stiff, so it needs to be short.
pub const STEP: f32 = 1.0 / 2000.0;
pub(super) const DRAG_COEFFICIENT: f32 = 1.1; // blunt shapes
/// Real motors and props never match exactly. This is why a quad with no stabiliser tips over.
const MOTOR_MISMATCH: [f32; 4] = [1.0, 0.985, 1.01, 0.995];
/// How lopsided a broken prop is: the missing weight times its distance from the shaft,
/// per share broken off, as a fraction of (prop mass × radius).
const IMBALANCE: f32 = 0.2;
/// Harder than this onto the ground breaks something (m/s). Above the fastest descent
/// altitude hold allows, so holding "down" until touchdown is survivable.
const CRASH_SPEED: f32 = 3.5;

/// Obstacles on the field: (x, z) of each post.
pub const POSTS: [(f32, f32); 8] =
    [(-3.0, -5.0), (3.0, -5.0), (-6.0, -12.0), (0.0, -12.0), (6.0, -12.0), (-8.0, 2.0), (8.0, 2.0), (0.0, 9.0)];
pub const POST_HEIGHT: f32 = 3.0;
pub const POST_RADIUS: f32 = 0.08;

/// Everything about the drone that stays fixed during a flight.
pub struct Airframe {
    pub mass: f32,
    pub inertia: Mat3,
    inertia_inverse: Mat3,
    /// Centre of mass, measured from the frame centre.
    pub centre_of_mass: Vec3,
    /// Prop hubs relative to the centre of mass.
    hubs: [Vec3; 4],
    /// Motor offset from the frame centre along X and along Z.
    pub arm: f32,
    pub(super) table: RotorTable,
    pub hover: RotorCoefficients,
    pub motor: &'static Motor,
    pub(super) battery: &'static Battery,
    esc_limit: f32,
    pub(super) prop_radius: f32,
    prop_mass: f32,
    /// Inertia of the spinning prop and motor bell.
    spin_inertia: f32,
    /// Area facing each body axis, m^2.
    pub(super) drag_area: Vec3,
    /// Points that can touch the ground, relative to the centre of mass.
    contacts: Vec<Vec3>,
    /// Distance from the centre to the outer edge of the props.
    pub(super) reach: f32,
}

impl Airframe {
    /// `None` until everything needed to fly is fitted.
    pub fn new(build: &Build) -> Option<Self> {
        Self::loaded(build, &Faults::default())
    }

    /// The same, carrying whatever extra weight `faults` sticks to it.
    pub fn loaded(build: &Build, faults: &Faults) -> Option<Self> {
        let frame = find(FRAMES, &build.frame)?;
        let motor = find(MOTORS, &build.motor)?;
        let prop = find(PROPS, &build.prop)?;
        let esc = find(ESCS, &build.esc)?;
        let battery = find(BATTERIES, &build.battery)?;
        find(FLIGHT_CONTROLLERS, &build.flight_controller)?;

        let mut boxes = mass_boxes(build);
        if faults.weight > 0.0 {
            let at = Vec3::new(faults.weight_at.x, 0.0, faults.weight_at.y);
            boxes.push(MassBox { mass: faults.weight, position: at, size: Vec3::splat(0.02) });
        }
        let (mass, com, inertia) = mass_properties(&boxes);
        let radius = prop.diameter / 2.0;

        let (mut drag_area, mut contacts) = (Vec3::ZERO, Vec::new());
        for solid in tunnel::solids(build, -com) {
            let turn = Quat::from_rotation_y(solid.yaw);
            let s = solid.size;
            let (sin, cos) = (solid.yaw.sin().abs(), solid.yaw.cos().abs());
            drag_area += Vec3::new(
                s.y * (s.x * sin + s.z * cos), // seen from the side
                s.x * s.z,                     // from above
                s.y * (s.x * cos + s.z * sin), // from the front
            );
            for corner in 0..8 {
                let sign = Vec3::new(
                    if corner & 1 == 0 { -0.5 } else { 0.5 },
                    if corner & 2 == 0 { -0.5 } else { 0.5 },
                    if corner & 4 == 0 { -0.5 } else { 0.5 },
                );
                contacts.push(solid.centre + turn * (s * sign));
            }
        }

        Some(Airframe {
            mass,
            inertia,
            inertia_inverse: inertia.inverse(),
            centre_of_mass: com,
            hubs: motor_positions(frame).map(|p| p + Vec3::Y * 0.025 - com),
            arm: motor_positions(frame)[1].x,
            table: RotorTable::new(prop),
            hover: rotor::hover_coefficients(prop),
            motor,
            battery,
            esc_limit: esc.max_current,
            prop_radius: radius,
            prop_mass: prop.mass,
            spin_inertia: prop.mass * prop.diameter * prop.diameter / 12.0 + 0.6 * motor.mass * motor.radius * motor.radius,
            drag_area,
            contacts,
            reach: frame.wheelbase / 2.0 + radius * 0.7,
        })
    }

    pub fn nominal_volts(&self) -> f32 {
        self.battery.cells as f32 * NOMINAL_CELL_VOLTS
    }

    pub fn cells(&self) -> u32 {
        self.battery.cells
    }

    pub fn li_ion(&self) -> bool {
        self.battery.li_ion
    }

    /// Charge left, 1 when full. Goes slightly below 0 when run completely flat.
    pub fn charge(&self, used_ah: f32) -> f32 {
        1.0 - used_ah / self.battery.capacity_ah
    }

    /// Charge used when this share is left.
    pub fn used_at(&self, charge: f32) -> f32 {
        (1.0 - charge) * self.battery.capacity_ah
    }

    /// Battery voltage with nothing connected.
    pub fn open_volts(&self, used_ah: f32) -> f32 {
        self.battery.cells as f32 * cell_volts(self.battery.li_ion, self.charge(used_ah))
    }

    /// Thrust of one motor at full throttle, roughly.
    pub fn max_motor_thrust(&self) -> f32 {
        let w = rotor::motor_speed(self.motor, self.hover.kq, self.nominal_volts() * 0.85);
        self.hover.kt * w * w
    }

    /// State of a drone sitting on the pad.
    pub fn at_rest(&self) -> State {
        let lowest = self.contacts.iter().map(|p| p.y).fold(0.0, f32::min);
        State {
            position: Vec3::new(0.0, -lowest, 0.0),
            velocity: Vec3::ZERO,
            orientation: Quat::IDENTITY,
            rates: Vec3::ZERO,
            motor_speed: [0.0; 4],
            volts: self.open_volts(0.0),
            current: 0.0,
            used_ah: 0.0,
            accel: Vec3::Y * GRAVITY,
            faults: Faults::default(),
            prop_angle: [0.0; 4],
            on_ground: true,
            crashed: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct State {
    /// Centre of mass, world.
    pub position: Vec3,
    pub velocity: Vec3,
    pub orientation: Quat,
    /// Angular velocity in body axes, rad/s.
    pub rates: Vec3,
    pub motor_speed: [f32; 4],
    /// Battery voltage under the present load.
    pub volts: f32,
    pub current: f32,
    /// Charge taken from the battery so far.
    pub used_ah: f32,
    /// What an accelerometer on board feels: all forces but gravity, per kg, body axes.
    pub accel: Vec3,
    /// What is broken. Healthy unless something sets it.
    pub faults: Faults,
    /// How far round each prop is, radians. Only matters for a lopsided one.
    prop_angle: [f32; 4],
    pub on_ground: bool,
    pub crashed: bool,
}

/// Advances the state by `dt`. `throttle` is 0 to 1 per motor.
pub fn step(air: &Airframe, s: &mut State, throttle: [f32; 4], wind: Vec3, dt: f32) {
    let motor = air.motor;
    let k = rotor::torque_constant(motor);
    let to_body = s.orientation.inverse();
    let airspeed = to_body * (s.velocity - wind); // drone relative to air, body axes

    let (mut force, mut torque) = (Vec3::ZERO, Vec3::ZERO); // body axes
    let mut current = AVIONICS_CURRENT;
    for i in 0..4 {
        let power = s.faults.motor[i];
        let damage = s.faults.prop[i];
        let throttle = if s.crashed { 0.0 } else { throttle[i].clamp(0.0, 1.0) * power };
        let w = s.motor_speed[i];
        // The hub moves with the drone and also because the drone is turning.
        let hub = airspeed + s.rates.cross(air.hubs[i]);
        let tip_speed = w * air.prop_radius;
        let mut c = if tip_speed > 1.0 { air.table.at(hub.y / tip_speed) } else { air.hover };
        // A broken blade lifts less, but still drags about half as much.
        c.kt *= 1.0 - damage;
        c.kq *= 1.0 - 0.5 * damage;

        // DC motor: the battery voltage minus the back-voltage drives current, which makes torque.
        let mut amps = ((throttle * s.volts - k * w) / motor.resistance).clamp(-0.5 * air.esc_limit, air.esc_limit);
        if power <= 0.0 {
            amps = 0.0; // a dead motor neither pushes nor brakes: the prop coasts
        }
        let friction = if w > 0.0 { motor.idle_current } else { motor.idle_current.min(amps.max(0.0)) };
        let spin_up = (k * (amps - friction) - c.kq * w * w) / air.spin_inertia;
        s.motor_speed[i] = (w + spin_up * dt).max(0.0);
        current += throttle * amps.max(0.0);

        let thrust = c.kt * w * w * MOTOR_MISMATCH[i];
        // Moving sideways through a spinning rotor drags on it.
        let sideways = Vec3::new(hub.x, 0.0, hub.z) * (-air.hover.kt / air.prop_radius * w);
        let mut push = Vec3::Y * thrust + sideways;
        if damage > 0.0 {
            // What is left is lopsided, so it pulls round with it: that is vibration.
            s.prop_angle[i] = (s.prop_angle[i] + w * dt) % std::f32::consts::TAU;
            let pull = damage * IMBALANCE * air.prop_mass * air.prop_radius * w * w;
            let outwards = Vec3::new(s.prop_angle[i].cos(), 0.0, s.prop_angle[i].sin());
            push += outwards * pull;
            // The missing lift goes round with the blade too, and rocks the drone.
            let missing = thrust * damage / (1.0 - damage);
            torque += (outwards * 0.75 * air.prop_radius).cross(Vec3::NEG_Y * missing);
        }
        force += push;
        torque += air.hubs[i].cross(push);
        // Turning a prop one way twists the frame the other way.
        let spin = if CLOCKWISE[i] { 1.0 } else { -1.0 };
        let shaft = if w > 0.0 { c.kq * w * w + air.spin_inertia * spin_up } else { 0.0 };
        torque.y += spin * shaft;
    }
    // The battery empties, and its voltage sags with current. Smoothed, or the two chase each other.
    s.used_ah += current * dt / 3600.0;
    let sagged = (air.open_volts(s.used_ah) - air.battery.resistance * current).max(0.0);
    s.volts += (sagged - s.volts) * 0.2;
    s.current = current;

    force -= 0.5 * AIR_DENSITY * DRAG_COEFFICIENT * airspeed.length() * air.drag_area * airspeed;
    torque -= air.inertia * s.rates * 0.5; // air resists spinning a little

    let mut world_force = s.orientation * force + Vec3::NEG_Y * GRAVITY * air.mass;

    // Ground: each touching point is a damped spring with friction.
    let (spring, damper) = (air.mass * 400.0, air.mass * 3.5);
    let mut touching = false;
    for &point in &air.contacts {
        let arm = s.orientation * point;
        let depth = -(s.position.y + arm.y);
        if depth <= 0.0 {
            continue;
        }
        touching = true;
        let speed = s.velocity + s.orientation * s.rates.cross(point);
        let up = (spring * depth - damper * speed.y).max(0.0);
        let grip = Vec3::new(speed.x, 0.0, speed.z) * -damper;
        let ground = Vec3::Y * up + grip.clamp_length_max(0.8 * up);
        world_force += ground;
        torque += point.cross(to_body * ground);
        if speed.y < -CRASH_SPEED {
            s.crashed = true;
        }
    }
    let upright = (s.orientation * Vec3::Y).y;
    if touching && upright < 0.3 {
        s.crashed = true;
    }
    // A spinning prop that touches the ground breaks.
    for i in 0..4 {
        if s.motor_speed[i] > 300.0 {
            for edge in [Vec3::X, -Vec3::X, Vec3::Z, -Vec3::Z] {
                if (s.position + s.orientation * (air.hubs[i] + edge * air.prop_radius)).y < 0.0 {
                    s.crashed = true;
                }
            }
        }
    }
    for (x, z) in POSTS {
        let away = Vec3::new(s.position.x - x, 0.0, s.position.z - z);
        let limit = POST_RADIUS + air.reach;
        if s.position.y < POST_HEIGHT && away.length() < limit {
            s.crashed = true;
            let out = away.normalize_or_zero();
            s.position += out * (limit - away.length());
            s.velocity -= out * s.velocity.dot(out).min(0.0) * 1.2;
        }
    }
    s.on_ground = touching;
    s.accel = to_body * (world_force / air.mass + Vec3::Y * GRAVITY);

    // Newton for the movement, Euler's equations for the turning.
    s.velocity += world_force / air.mass * dt;
    s.position += s.velocity * dt;
    let gyroscopic = s.rates.cross(air.inertia * s.rates);
    s.rates += air.inertia_inverse * (torque - gyroscopic) * dt;
    s.orientation = (s.orientation * Quat::from_scaled_axis(s.rates * dt)).normalize();
}

/// Random gusts that wander around the mean wind.
#[derive(Default)]
pub struct Gusts {
    now: Vec3,
    noise: Noise,
}

impl Gusts {
    /// The wind right now. `strength` is the typical gust size in m/s.
    pub fn wind(&mut self, mean: Vec3, strength: f32, dt: f32) -> Vec3 {
        // Each gust fades over about a second while new random pushes arrive.
        let noise = Vec3::new(self.noise.sample(), self.noise.sample() * 0.4, self.noise.sample());
        self.now += -self.now * dt + noise * strength * (6.0 * dt).sqrt();
        mean + self.now
    }
}
