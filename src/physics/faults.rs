//! Things going wrong: broken parts, extra weight, and imperfect sensors.

use bevy::math::{Quat, Vec2, Vec3};

use super::drone::GRAVITY;

/// Damage to the drone. The default is a healthy one.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Faults {
    /// Share of its power each motor still has: 1 healthy, 0 dead.
    pub motor: [f32; 4],
    /// Share of each prop broken off.
    pub prop: [f32; 4],
    /// Something heavy stuck to the drone, kg.
    pub weight: f32,
    /// Where it is stuck: metres right of and behind the frame centre.
    pub weight_at: Vec2,
}

impl Default for Faults {
    fn default() -> Self {
        Faults { motor: [1.0; 4], prop: [0.0; 4], weight: 0.0, weight_at: Vec2::ZERO }
    }
}

/// How good the flight controller's motion sensors are.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Sensors {
    /// The controller reads the truth, and the numbers below are ignored.
    pub perfect: bool,
    /// Random jitter of the turn-rate sensor, degrees per second.
    pub gyro_noise: f32,
    /// Steady false reading of the turn-rate sensor, degrees per second.
    pub gyro_drift: f32,
    /// Random jitter of the accelerometer, m/s^2.
    pub accel_noise: f32,
    /// How quickly the tilt estimate is pulled towards what the accelerometer says, per second.
    pub trust: f32,
}

impl Default for Sensors {
    fn default() -> Self {
        Sensors { perfect: true, gyro_noise: 1.0, gyro_drift: 0.3, accel_noise: 0.5, trust: 0.2 }
    }
}

impl Sensors {
    pub fn presets() -> [(&'static str, Sensors); 3] {
        let perfect = Sensors::default();
        let typical = Sensors { perfect: false, ..perfect };
        let bad = Sensors { gyro_noise: 8.0, gyro_drift: 3.0, accel_noise: 2.0, ..typical };
        [("Perfect", perfect), ("Typical", typical), ("Bad", bad)]
    }
}

/// Cheap random numbers, the same on every run.
pub struct Noise(u32);

impl Default for Noise {
    fn default() -> Self {
        Noise(0x2545_F491)
    }
}

impl Noise {
    /// A different run of numbers for each `number`. 0 is the default.
    pub fn seeded(number: usize) -> Self {
        Noise(Noise::default().0 ^ (number as u32).wrapping_mul(0x9E37_79B9))
    }

    /// -1 to 1, evenly spread.
    pub fn sample(&mut self) -> f32 {
        // xorshift
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0 as f32 / u32::MAX as f32 * 2.0 - 1.0
    }

    /// Three independent numbers with a typical size of 1.
    fn jitter(&mut self) -> Vec3 {
        Vec3::new(self.sample(), self.sample(), self.sample()) * 3.0_f32.sqrt()
    }
}

/// The flight controller's idea of which way up it is, built from its sensors.
#[derive(Default)]
pub struct Estimator {
    pub orientation: Quat,
    /// The latest turn-rate reading, body axes, rad/s.
    pub gyro: Vec3,
    noise: Noise,
}

impl Estimator {
    /// Takes one reading of the true motion. `accel` is what an accelerometer feels:
    /// every force except gravity, divided by mass, in body axes.
    pub fn read(&mut self, sensors: &Sensors, rates: Vec3, accel: Vec3, dt: f32) {
        let drift = Vec3::new(0.7, 0.5, -0.5).normalize() * sensors.gyro_drift.to_radians();
        self.gyro = rates + drift + self.noise.jitter() * sensors.gyro_noise.to_radians();
        // Add up the turning. Any false reading adds up too.
        self.orientation = (self.orientation * Quat::from_scaled_axis(self.gyro * dt)).normalize();

        // When not speeding up, the accelerometer points straight up, which corrects the tilt.
        // It says nothing about which way the nose points.
        let felt = accel + self.noise.jitter() * sensors.accel_noise;
        if (0.5 * GRAVITY..1.5 * GRAVITY).contains(&felt.length()) {
            let estimated_up = self.orientation.inverse() * Vec3::Y;
            let turn = felt.normalize().cross(estimated_up) * sensors.trust * dt;
            self.orientation = (self.orientation * Quat::from_scaled_axis(turn)).normalize();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::drone::{Build, CLOCKWISE};
    use crate::physics::flight::{self, Airframe, STEP, State};
    use crate::physics::pid::{Controller, Sticks};

    struct Sim {
        air: Airframe,
        state: State,
        control: Controller,
    }

    impl Sim {
        /// Takes off and hovers.
        fn new() -> Self {
            let air = Airframe::new(&Build::example()).unwrap();
            let state = air.at_rest();
            let mut sim = Sim { air, state, control: Controller::default() };
            sim.run(1.5, Sticks { climb: 1.0, ..Default::default() });
            sim.run(3.0, Sticks::default());
            sim
        }

        fn run(&mut self, seconds: f32, sticks: Sticks) {
            for _ in 0..(seconds / STEP) as u32 {
                let throttle = self.control.update(&self.air, &self.state, sticks, true, true, STEP);
                flight::step(&self.air, &mut self.state, throttle, Vec3::ZERO, STEP);
            }
        }

        fn tilt(&self) -> f32 {
            (self.state.orientation * Vec3::Y).angle_between(Vec3::Y).to_degrees()
        }

        /// How far the controller's idea of "up" is from the truth, degrees.
        fn tilt_error(&self) -> f32 {
            let felt = self.control.estimator.orientation.inverse() * Vec3::Y;
            felt.angle_between(self.state.orientation.inverse() * Vec3::Y).to_degrees()
        }

        /// Size of the pitch and roll shaking, rad/s.
        fn shake(&mut self) -> f32 {
            let mut sum = 0.0;
            for _ in 0..400 {
                self.run(STEP, Sticks::default());
                sum += self.state.rates.x.powi(2) + self.state.rates.z.powi(2);
            }
            (sum / 400.0).sqrt()
        }
    }

    #[test]
    fn a_dead_motor_cannot_be_flown_around() {
        let mut sim = Sim::new();
        sim.state.faults.motor[0] = 0.0;
        let (mut worst_tilt, mut fastest_spin) = (0.0_f32, 0.0_f32);
        for _ in 0..30 {
            sim.run(0.1, Sticks::default());
            worst_tilt = worst_tilt.max(sim.tilt());
            fastest_spin = fastest_spin.max(sim.state.rates.length());
        }
        assert!(worst_tilt > 60.0, "{worst_tilt}");
        assert!(fastest_spin > 5.0, "{fastest_spin}");
    }

    #[test]
    fn a_weak_motor_is_covered_up_by_the_controller() {
        let mut sim = Sim::new();
        sim.state.faults.motor[0] = 0.8;
        sim.run(3.0, Sticks::default());
        assert!(sim.tilt() < 2.0 && !sim.state.crashed, "{}", sim.tilt());
        // It is told to work harder than the motor across from it used to.
        let speed = sim.state.motor_speed;
        assert!((speed[0] / speed[1] - 1.0).abs() < 0.05, "{speed:?}");
    }

    #[test]
    fn a_broken_prop_shakes_the_drone() {
        let mut sim = Sim::new();
        let quiet = sim.shake();
        sim.state.faults.prop[1] = 0.25;
        sim.run(2.0, Sticks::default());
        let shaking = sim.shake();
        println!("shake: healthy {quiet:.3} rad/s, broken prop {shaking:.3} rad/s");
        assert!(shaking > 0.05 && shaking > 10.0 * quiet);
        assert!(!sim.state.crashed && sim.tilt() < 10.0, "{}", sim.tilt());
        // Less thrust per turn, so that motor has to spin faster.
        let speed = sim.state.motor_speed;
        assert!(speed[1] > 1.05 * speed[2], "{speed:?}");
        assert!(CLOCKWISE[1] == CLOCKWISE[2]); // same direction, so a fair pair to compare
    }

    #[test]
    fn extra_weight_loads_the_motors_nearest_to_it() {
        let build = Build::example();
        let mut sim = Sim::new();
        let load = Faults { weight: 0.1, weight_at: Vec2::new(0.06, 0.06), ..Faults::default() };
        sim.air = Airframe::loaded(&build, &load).unwrap();
        sim.run(4.0, Sticks::default());
        let speed = sim.state.motor_speed; // FL, FR, BL, BR; the weight is back right
        assert!(!sim.state.crashed && sim.tilt() < 3.0, "{}", sim.tilt());
        assert!(speed[3] > speed[0] * 1.15, "{speed:?}");
    }

    /// A multirotor's accelerometer mostly feels its own thrust, so it only helps once
    /// speed has built up and air drag gives it the hint. Hence the long run.
    #[test]
    fn without_the_accelerometer_drift_builds_up() {
        let drift = 2.0; // degrees per second
        let error_after = |trust| {
            let mut sim = Sim::new();
            sim.control.sensors = Sensors { perfect: false, gyro_noise: 0.0, gyro_drift: drift, accel_noise: 0.0, trust };
            sim.run(20.0, Sticks::default());
            sim.tilt_error()
        };
        let (alone, corrected) = (error_after(0.0), error_after(1.0));
        println!("after 20 s of {drift}°/s drift: {alone:.1}° with gyro alone, {corrected:.1}° with accelerometer");
        // Only the parts of the drift that tip the drone count: the rest turns its heading.
        assert!(alone > 20.0 && corrected < 0.35 * alone);
    }

    /// D looks at how fast the gyro reading changes, so it blows noise up, and the motors
    /// waste power chasing it. Real drones get hot motors this way.
    #[test]
    fn d_turns_gyro_noise_into_wasted_current() {
        let current = |rate_d| {
            let mut sim = Sim::new();
            sim.control.sensors = Sensors::presets()[2].1;
            sim.control.gains.rate_d = rate_d;
            sim.run(2.0, Sticks::default());
            let mut sum = 0.0;
            for _ in 0..4000 {
                sim.run(STEP, Sticks::default());
                sum += sim.state.current;
            }
            sum / 4000.0
        };
        let (with, without) = (current(0.2), current(0.0));
        println!("bad sensors in hover: {with:.1} A with D, {without:.1} A without");
        assert!(with > 1.5 * without);
    }

    #[test]
    fn typical_sensors_are_still_flyable() {
        for (name, sensors) in Sensors::presets().into_iter().take(2) {
            let mut sim = Sim::new();
            sim.control.sensors = sensors;
            sim.run(5.0, Sticks { pitch: 0.4, ..Default::default() });
            sim.run(5.0, Sticks::default());
            println!("{name}: tilt {:.1}°, estimate off by {:.1}°", sim.tilt(), sim.tilt_error());
            assert!(!sim.state.crashed && sim.tilt() < 8.0, "{name}: {}", sim.tilt());
        }
    }
}
