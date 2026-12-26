//! The flight controller. Loops inside loops:
//!   stick → wanted tilt → wanted turn rate → wanted torque → four motor throttles.
//! The turn rate loop is a PID; its numbers (and the tilt loop's) can be tuned.

use bevy::math::{Quat, Vec2, Vec3};

use super::drone::{CLOCKWISE, GRAVITY};
use super::faults::{Estimator, Sensors};
use super::flight::{self, Airframe, STEP, State};
use super::rotor;

/// What can be tuned.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Gains {
    /// Tilt error → wanted turn rate.
    pub angle_p: f32,
    /// Turn rate error → angular acceleration.
    pub rate_p: f32,
    /// Adds up the error over time: removes steady errors, such as an off-centre weight.
    pub rate_i: f32,
    /// Brakes quick changes of the turn rate.
    pub rate_d: f32,
    /// How late the gyro reading arrives because it is filtered, seconds.
    pub delay: f32,
}

impl Default for Gains {
    fn default() -> Self {
        Gains { angle_p: 8.0, rate_p: 25.0, rate_i: 60.0, rate_d: 0.2, delay: 0.004 }
    }
}

/// Ready-made settings to compare.
pub fn presets() -> [(&'static str, Gains); 4] {
    let good = Gains::default();
    [
        ("Good", good),
        ("Sluggish", Gains { angle_p: 3.0, rate_p: 15.0, ..good }),
        ("Bouncy", Gains { angle_p: 22.0, ..good }),
        ("Shaky", Gains { rate_p: 60.0, rate_d: 0.0, delay: 0.020, ..good }),
    ]
}

const INTEGRAL_LIMIT: f32 = 120.0; // rad/s^2; a badly placed battery needs about 45
const CLIMB_P: f32 = 4.0;
const CLIMB_I: f32 = 2.0;
pub const MAX_TILT: f32 = 35.0; // degrees
pub const MAX_CLIMB: f32 = 3.0; // m/s
const MAX_YAW_RATE: f32 = 3.0; // rad/s
const IDLE: f32 = 0.03;

/// Pilot input, each from -1 to 1.
#[derive(Clone, Copy, Default)]
pub struct Sticks {
    /// Positive is forward.
    pub pitch: f32,
    /// Positive is right.
    pub roll: f32,
    /// Positive turns right.
    pub yaw: f32,
    /// Positive is up.
    pub climb: f32,
}

#[derive(Default)]
pub struct Controller {
    pub gains: Gains,
    pub sensors: Sensors,
    /// Only used when the sensors are not perfect.
    pub estimator: Estimator,
    /// The I term, rad/s^2.
    integral: Vec3,
    /// Turn rate as the controller sees it: filtered, so a little late.
    gyro: Vec3,
    climb_memory: f32,
    /// Used when altitude hold is off: the climb stick moves this up and down.
    pub throttle: f32,
}

impl Controller {
    /// Returns the throttle for each motor. `stabilise` off passes the sticks straight
    /// to the motors, to show what flying without a flight controller is like.
    pub fn update(
        &mut self,
        air: &Airframe,
        state: &State,
        sticks: Sticks,
        stabilise: bool,
        hold_altitude: bool,
        dt: f32,
    ) -> [f32; 4] {
        let gains = self.gains;
        // What the controller believes: the truth, or what it makes of its sensors.
        if self.sensors.perfect {
            (self.estimator.orientation, self.estimator.gyro) = (state.orientation, state.rates);
        } else {
            self.estimator.read(&self.sensors, state.rates, state.accel, dt);
        }
        let orientation = self.estimator.orientation;
        let previous = self.gyro;
        self.gyro += (self.estimator.gyro - self.gyro) * (dt / (gains.delay + dt));

        let hold = hold_altitude && stabilise;
        if !hold {
            self.throttle = (self.throttle + sticks.climb * 0.5 * dt).clamp(0.0, 1.0);
        }
        let resting = state.on_ground && if hold { sticks.climb <= 0.0 } else { self.throttle < 0.05 };
        if resting {
            (self.integral, self.climb_memory) = (Vec3::ZERO, 0.0);
            if hold {
                self.throttle = 0.0;
            }
            return [IDLE; 4];
        }

        // Signs for the mixer: which motors to speed up for each kind of turn.
        let side = [-1.0, 1.0, -1.0, 1.0]; // X of each motor
        let back = [-1.0, -1.0, 1.0, 1.0]; // Z of each motor
        let spin = CLOCKWISE.map(|cw| if cw { 1.0 } else { -1.0 });

        if !stabilise {
            return std::array::from_fn(|i| {
                let turn = back[i] * sticks.pitch - side[i] * sticks.roll - spin[i] * sticks.yaw;
                (self.throttle + 0.04 * turn).clamp(IDLE, 1.0)
            });
        }

        // Which way should "up" for the drone point? Tilting it is how a quad accelerates.
        let forward = orientation * Vec3::NEG_Z;
        let heading = (-forward.x).atan2(-forward.z);
        // Both sticks together must not tilt further than either alone.
        let lean = Vec2::new(sticks.pitch, sticks.roll).clamp_length_max(1.0) * MAX_TILT.to_radians();
        let wanted_up = Quat::from_rotation_y(heading)
            * Quat::from_rotation_x(-lean.x)
            * Quat::from_rotation_z(-lean.y)
            * Vec3::Y;
        let target = orientation.inverse() * wanted_up; // in body axes
        let axis = Vec3::Y.cross(target);
        let angle = axis.length().atan2(target.y);

        let mut wanted_rate = axis.normalize_or_zero() * angle * gains.angle_p;
        wanted_rate.y = -sticks.yaw * MAX_YAW_RATE;
        let error = wanted_rate - self.gyro;
        self.integral = (self.integral + error * gains.rate_i * dt).clamp_length_max(INTEGRAL_LIMIT);
        // D looks at the measured turn only, so a sudden stick move does not kick it.
        let turning = (self.gyro - previous) / dt;
        let mut acceleration = error * gains.rate_p + self.integral - turning * gains.rate_d;
        acceleration.y = acceleration.y.clamp(-30.0, 30.0); // yaw is weak; do not let it take over
        let torque = air.inertia * acceleration + self.gyro.cross(air.inertia * self.gyro);

        // Total thrust.
        let up = (orientation * Vec3::Y).y;
        let total = if hold {
            let error = sticks.climb * MAX_CLIMB - state.velocity.y;
            self.climb_memory = (self.climb_memory + error * dt).clamp(-4.0, 4.0);
            let wanted = GRAVITY + error * CLIMB_P + self.climb_memory * CLIMB_I;
            let total = air.mass * wanted.max(0.0) / up.max(0.5); // tilted thrust lifts less, so push harder
            // Follow along, so switching altitude hold off does not drop the drone.
            self.throttle = (total / (4.0 * air.max_motor_thrust())).sqrt().min(1.0);
            total
        } else {
            self.throttle * self.throttle * 4.0 * air.max_motor_thrust()
        };

        // Mixer: share the total thrust and the three torques between the motors.
        let twist = air.hover.kq / air.hover.kt; // yaw torque per newton of thrust
        let mut thrust: [f32; 4] = std::array::from_fn(|i| {
            total / 4.0 - back[i] * torque.x / (4.0 * air.arm)
                + side[i] * torque.z / (4.0 * air.arm)
                + spin[i] * torque.y / (4.0 * twist)
        });
        // Keeping level matters more than total thrust, so shift all four into range together.
        let limit = air.max_motor_thrust();
        let lowest = thrust.iter().copied().fold(f32::MAX, f32::min);
        let highest = thrust.iter().copied().fold(0.0, f32::max);
        let shift = (-lowest).max(0.0) - (highest - limit).max(0.0);
        thrust.iter_mut().for_each(|t| *t = (*t + shift).clamp(0.0, limit));

        thrust.map(|t| {
            let w = (t / air.hover.kt).sqrt();
            let amps = rotor::motor_current(air.motor, air.hover.kq * w * w);
            (rotor::motor_voltage(air.motor, w, amps) / state.volts.max(1.0)).clamp(IDLE, 1.0)
        })
    }
}

/// Size of the test step, degrees of forward tilt.
pub const TEST_STEP: f32 = 20.0;
/// Time between points in a `Response`, seconds.
pub const SAMPLE: f32 = 0.005;
/// Points recorded before the step is made.
pub const LEAD: usize = 20;

/// What happens after the pitch stick is suddenly pushed.
pub struct Response {
    /// Forward tilt in degrees, one point every `SAMPLE`.
    pub angle: Vec<f32>,
    /// Average throttle of the two front and the two back motors.
    pub front: Vec<f32>,
    pub back: Vec<f32>,
    /// How far past the target it went, percent of the step.
    pub overshoot: f32,
    /// Seconds until it stays within 1° of the target. `None` if it never does.
    pub settle: Option<f32>,
    pub tumbled: bool,
}

impl Response {
    /// Motors still swinging long after the step.
    pub fn shaking(&self) -> bool {
        let late = &self.front[self.front.len() - 60..];
        let (low, high) = late.iter().fold((1.0_f32, 0.0_f32), |(l, h), &v| (l.min(v), h.max(v)));
        high - low > 0.05
    }

    pub fn verdict(&self) -> &'static str {
        if self.tumbled {
            "Unstable: it flips."
        } else if self.shaking() {
            "Motors keep shaking: too much gain for this sensor delay."
        } else if self.overshoot > 15.0 {
            "Overshoots: less angle P, or more rate P or D."
        } else if self.settle.is_none() && self.angle.iter().any(|&a| a > TEST_STEP - 1.0) {
            "Never settles on the target."
        } else if self.settle.is_none_or(|t| t > 0.6) {
            "Sluggish: try more angle P or rate P."
        } else {
            "Good: quick, with little overshoot."
        }
    }
}

/// Flies the drone in a hover, pushes the pitch stick, and records what it does.
pub fn step_response(air: &Airframe, gains: Gains) -> Response {
    let mut state = air.at_rest();
    state.position.y = 50.0;
    state.on_ground = false;
    // Half charged: the voltage a battery has for most of a flight.
    state.used_ah = air.used_at(0.5);
    state.volts = air.open_volts(state.used_ah);
    state.motor_speed = [(air.mass * GRAVITY / 4.0 / air.hover.kt).sqrt(); 4];
    let mut control = Controller { gains, ..Default::default() };

    let (mut angle, mut front, mut back, mut tumbled) = (Vec::new(), Vec::new(), Vec::new(), false);
    let every = (SAMPLE / STEP).round() as i32;
    let lead = LEAD as i32 * every;
    // One second to settle into the hover, then the recording.
    for i in -(1.0 / STEP) as i32..(1.5 / STEP) as i32 {
        let pitch = if i >= 0 { TEST_STEP / MAX_TILT } else { 0.0 };
        let throttle = control.update(air, &state, Sticks { pitch, ..Default::default() }, true, true, STEP);
        flight::step(air, &mut state, throttle, Vec3::ZERO, STEP);
        tumbled |= (state.orientation * Vec3::Y).y < 0.2;
        if i >= -lead && i % every == 0 {
            angle.push((-(state.orientation * Vec3::NEG_Z).y).clamp(-1.0, 1.0).asin().to_degrees());
            front.push((throttle[0] + throttle[1]) / 2.0);
            back.push((throttle[2] + throttle[3]) / 2.0);
        }
    }

    let after = &angle[LEAD..];
    let overshoot = (after.iter().copied().fold(0.0, f32::max) / TEST_STEP - 1.0).max(0.0) * 100.0;
    let last_outside = after.iter().rposition(|a| (a - TEST_STEP).abs() > 1.0);
    let settle = match last_outside {
        None => Some(0.0),
        Some(i) if i + 20 < after.len() => Some((i + 1) as f32 * SAMPLE),
        Some(_) => None,
    };
    Response { angle, front, back, overshoot, settle, tumbled }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::drone::Build;
    use crate::physics::flight::{self, STEP};

    struct Sim {
        air: Airframe,
        state: State,
        control: Controller,
        stabilise: bool,
    }

    impl Sim {
        fn new(build: &Build) -> Self {
            let air = Airframe::new(build).unwrap();
            let state = air.at_rest();
            Sim { air, state, control: Controller::default(), stabilise: true }
        }

        fn run(&mut self, seconds: f32, sticks: Sticks) {
            for _ in 0..(seconds / STEP) as u32 {
                let throttle = self.control.update(&self.air, &self.state, sticks, self.stabilise, true, STEP);
                flight::step(&self.air, &mut self.state, throttle, Vec3::ZERO, STEP);
            }
        }

        /// Takes off and settles into a hover.
        fn airborne(build: &Build) -> Self {
            let mut sim = Sim::new(build);
            sim.run(1.5, Sticks { climb: 1.0, ..Default::default() });
            sim.run(3.0, Sticks::default());
            assert!(!sim.state.crashed);
            sim
        }

        fn tilt(&self) -> f32 {
            (self.state.orientation * Vec3::Y).angle_between(Vec3::Y).to_degrees()
        }
    }

    #[test]
    fn rests_quietly_on_the_ground() {
        let mut sim = Sim::new(&Build::example());
        let start = sim.state.position;
        sim.run(3.0, Sticks::default());
        assert!(!sim.state.crashed && sim.state.on_ground);
        assert!(sim.state.position.distance(start) < 0.01, "moved to {}", sim.state.position);
    }

    #[test]
    fn takes_off_and_holds_level_and_height() {
        let mut sim = Sim::airborne(&Build::example());
        let before = sim.state;
        assert!(before.position.y > 2.0, "height {}", before.position.y);
        sim.run(3.0, Sticks::default());
        assert!((sim.state.position.y - before.position.y).abs() < 0.15, "height {}", sim.state.position.y);
        assert!(sim.tilt() < 1.0, "tilt {}", sim.tilt());
        // Nothing holds position (that needs GPS): it coasts, and only air drag slows it.
        let along = |v: Vec3| Vec3::new(v.x, 0.0, v.z).length();
        assert!(along(sim.state.velocity) < along(before.velocity).min(0.3), "speed {}", sim.state.velocity);
    }

    #[test]
    fn holding_down_lands_it_in_one_piece() {
        let mut sim = Sim::airborne(&Build::example());
        sim.run(5.0, Sticks { climb: -1.0, ..Default::default() });
        assert!(!sim.state.crashed && sim.state.on_ground);
        assert!(sim.tilt() < 3.0, "tilt {}", sim.tilt());
    }

    #[test]
    fn sticks_move_it_the_right_way() {
        let move_with = |sticks: Sticks| {
            let mut sim = Sim::airborne(&Build::example());
            let before = sim.state.position;
            sim.run(0.8, sticks);
            assert!(!sim.state.crashed);
            (sim.state.position - before, sim.state.orientation * Vec3::NEG_Z)
        };
        let (forward, _) = move_with(Sticks { pitch: 0.5, ..Default::default() });
        assert!(forward.z < -0.5 && forward.x.abs() < 0.2, "{forward}");
        let mut both = Sim::airborne(&Build::example());
        both.run(1.0, Sticks { pitch: 1.0, roll: 1.0, ..Default::default() });
        assert!(both.tilt() < MAX_TILT + 2.0, "tilt {}", both.tilt());
        let (right, _) = move_with(Sticks { roll: 0.5, ..Default::default() });
        assert!(right.x > 0.5 && right.z.abs() < 0.2, "{right}");
        let (_, facing) = move_with(Sticks { yaw: 0.3, ..Default::default() });
        assert!(facing.x > 0.3, "turned to {facing}");
    }

    #[test]
    fn stabiliser_copes_with_an_off_centre_weight() {
        let build = Build { battery_z: 0.04, ..Build::example() };
        let mut sim = Sim::airborne(&build);
        sim.run(3.0, Sticks::default());
        assert!(sim.tilt() < 1.0, "tilt {}", sim.tilt());
        // The back motors carry more.
        let w = sim.state.motor_speed;
        assert!(w[2] + w[3] > w[0] + w[1], "{w:?}");
    }

    #[test]
    fn without_stabiliser_it_tips_over() {
        let mut sim = Sim::airborne(&Build::example());
        sim.control.throttle = 0.3;
        sim.stabilise = false;
        let mut worst = 0.0_f32;
        for _ in 0..40 {
            sim.run(0.1, Sticks::default());
            worst = worst.max(sim.tilt());
        }
        assert!(worst > 45.0, "tilted only {worst}");
    }

    #[test]
    fn falling_is_gravity_minus_drag_and_ends_in_a_crash() {
        let mut sim = Sim::new(&Build::example());
        sim.state.position.y = 20.0;
        for _ in 0..(1.0 / STEP) as u32 {
            flight::step(&sim.air, &mut sim.state, [0.0; 4], Vec3::ZERO, STEP);
        }
        assert!((-9.81..-8.5).contains(&sim.state.velocity.y), "{}", sim.state.velocity.y);
        for _ in 0..(2.0 / STEP) as u32 {
            flight::step(&sim.air, &mut sim.state, [0.0; 4], Vec3::ZERO, STEP);
        }
        assert!(sim.state.crashed);
    }

    const OTHER_SIZES: [(&str, &str, &str, &str); 2] = [
        ("3 inch compact", "1404 3800KV", "3x3 three-blade", "4S 850 mAh"),
        ("7 inch long range", "2807 1300KV", "7x3.5 two-blade", "6S 3000 mAh Li-ion"),
    ];

    #[test]
    fn every_frame_size_can_fly() {
        for (frame, motor, prop, battery) in OTHER_SIZES {
            let build = Build {
                frame: Some(frame.into()),
                motor: Some(motor.into()),
                prop: Some(prop.into()),
                battery: Some(battery.into()),
                ..Build::example()
            };
            let mut sim = Sim::airborne(&build);
            sim.run(2.0, Sticks::default());
            assert!(sim.tilt() < 2.0 && !sim.state.crashed, "{frame}: tilt {}", sim.tilt());
        }
    }

    #[test]
    fn step_test_tells_good_gains_from_bad() {
        let air = Airframe::new(&Build::example()).unwrap();
        let results = presets().map(|(name, gains)| {
            let r = step_response(&air, gains);
            println!("{name}: overshoot {:.0} %, settle {:?}, {}", r.overshoot, r.settle, r.verdict());
            assert!(!r.tumbled, "{name}");
            r
        });
        let [good, sluggish, bouncy, shaky] = results;
        assert!(good.verdict().starts_with("Good"));
        assert!(sluggish.settle.is_none_or(|t| t > 0.6));
        assert!(bouncy.overshoot > 15.0);
        assert!(shaky.settle.is_none() && shaky.shaking());
        assert!(!sluggish.shaking() && !bouncy.shaking());

        // Far too much gain flips it. A little D is what holds that off.
        let wild = Gains { rate_p: 200.0, rate_d: 0.0, ..Gains::default() };
        assert!(step_response(&air, wild).tumbled);
    }

    #[test]
    fn without_the_i_term_an_off_centre_weight_leaves_an_error() {
        let air = Airframe::new(&Build { battery_z: 0.04, ..Build::example() }).unwrap();
        let end = |gains| *step_response(&air, gains).angle.last().unwrap();
        let with = (end(Gains::default()) - TEST_STEP).abs();
        let without = (end(Gains { rate_i: 0.0, ..Gains::default() }) - TEST_STEP).abs();
        println!("off centre: error {with:.2}° with I, {without:.2}° without");
        assert!(without > 2.0 && without > 3.0 * with);
    }

    #[test]
    fn default_gains_suit_every_frame_size() {
        for (frame, motor, prop, battery) in OTHER_SIZES {
            let build = Build {
                frame: Some(frame.into()),
                motor: Some(motor.into()),
                prop: Some(prop.into()),
                battery: Some(battery.into()),
                ..Build::example()
            };
            let r = step_response(&Airframe::new(&build).unwrap(), Gains::default());
            println!("{frame}: overshoot {:.0} %, settle {:?}, {}", r.overshoot, r.settle, r.verdict());
            assert!(r.verdict().starts_with("Good"), "{frame}: {}", r.verdict());
        }
    }
}
