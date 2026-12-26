//! Propeller (blade element momentum theory) and DC motor.

use std::f32::consts::{PI, TAU};

use super::parts::{Motor, Prop};

pub const AIR_DENSITY: f32 = 1.225; // kg/m^3 at sea level

// Blade section, typical of small drone props at low Reynolds number.
const LIFT_SLOPE: f32 = 5.7; // per radian of angle of attack
const MAX_LIFT: f32 = 1.0; // stall
const ZERO_LIFT_ANGLE: f32 = -0.05; // radians; negative because the blade is cambered
const DRAG_MIN: f32 = 0.02;
const DRAG_FROM_LIFT: f32 = 0.02; // drag grows with lift squared

/// A spinning prop obeys `thrust = kt * w^2` and `torque = kq * w^2` (w in rad/s).
#[derive(Debug, Clone, Copy)]
pub struct RotorCoefficients {
    pub kt: f32,
    pub kq: f32,
}

pub fn hover_coefficients(prop: &Prop) -> RotorCoefficients {
    coefficients(prop, 0.0)
}

/// Coefficients at a range of climb speeds, so flight does not redo the sums every step.
pub struct RotorTable([RotorCoefficients; 21]);

impl RotorTable {
    const STEP: f32 = 0.02;

    pub fn new(prop: &Prop) -> Self {
        RotorTable(std::array::from_fn(|i| coefficients(prop, i as f32 * Self::STEP)))
    }

    /// `climb` is the speed of the rotor along its own axis divided by its tip speed.
    pub fn at(&self, climb: f32) -> RotorCoefficients {
        let place = (climb / Self::STEP).clamp(0.0, 19.999);
        let (i, t) = (place as usize, place.fract());
        let (a, b) = (self.0[i], self.0[i + 1]);
        RotorCoefficients { kt: a.kt + (b.kt - a.kt) * t, kq: a.kq + (b.kq - a.kq) * t }
    }
}

/// Blade element momentum theory: cut the blade into rings. In each ring, find the
/// inflow where the lift of the blade pieces equals the momentum given to the air.
/// Climbing (`climb > 0`) feeds air into the disk, which lowers the blade's angle and thrust.
/// Descending is treated as hover: momentum theory does not hold there.
fn coefficients(prop: &Prop, climb: f32) -> RotorCoefficients {
    const RINGS: usize = 40;
    const HUB: f32 = 0.15; // the inner 15% is hub, not blade
    let radius = prop.diameter / 2.0;
    let solidity = prop.blades as f32 * prop.chord / (PI * radius);
    let dx = (1.0 - HUB) / RINGS as f32;

    let (mut ct, mut cq) = (0.0, 0.0);
    for i in 0..RINGS {
        let x = HUB + (i as f32 + 0.5) * dx; // ring radius as a fraction of R
        let blade_angle = (prop.pitch / (TAU * x * radius)).atan();
        let lift = |inflow: f32| {
            let angle_of_attack = blade_angle - (inflow / x).atan() - ZERO_LIFT_ANGLE;
            (LIFT_SLOPE * angle_of_attack).clamp(-MAX_LIFT, MAX_LIFT)
        };
        // Prandtl tip loss: air leaks round the blade tips, so outer rings work less well.
        let tip_loss = |inflow: f32| {
            let exponent = -(prop.blades as f32) * (1.0 - x) / (2.0 * inflow.max(1e-4));
            2.0 / PI * exponent.exp().acos()
        };
        // Bisection: blade thrust falls and momentum thrust rises as inflow grows.
        let (mut low, mut high) = (climb / 2.0, 1.0_f32);
        for _ in 0..30 {
            let mid = (low + high) / 2.0;
            if 0.5 * solidity * lift(mid) * x * x > 4.0 * tip_loss(mid) * mid * (mid - climb) * x {
                low = mid;
            } else {
                high = mid;
            }
        }
        let inflow = low;
        let cl = lift(inflow);
        let cd = DRAG_MIN + DRAG_FROM_LIFT * cl * cl;
        let dct = 0.5 * solidity * cl * x * x * dx;
        ct += dct;
        // Torque: tilted lift (induced power) plus blade drag (profile power).
        cq += inflow * dct + 0.5 * solidity * cd * x * x * x * dx;
    }

    let area = PI * radius * radius;
    RotorCoefficients {
        kt: ct * AIR_DENSITY * area * radius * radius,
        kq: cq * AIR_DENSITY * area * radius * radius * radius,
    }
}

/// Air speed through the rotor disk in hover, from momentum theory.
/// Far below the disk the wake reaches twice this.
pub fn induced_velocity(thrust: f32, prop_diameter: f32) -> f32 {
    let area = PI * (prop_diameter / 2.0).powi(2);
    (thrust / (2.0 * AIR_DENSITY * area)).sqrt()
}

/// Torque constant (N·m per A), equal to the back-EMF constant (V per rad/s).
pub fn torque_constant(motor: &Motor) -> f32 {
    60.0 / (TAU * motor.kv)
}

/// Speed (rad/s) where motor torque equals prop torque at this voltage.
pub fn motor_speed(motor: &Motor, kq: f32, volts: f32) -> f32 {
    // kq w^2 + (k^2 / R) w - k (V/R - I0) = 0, take the positive root.
    let k = torque_constant(motor);
    let drive = k * (volts / motor.resistance - motor.idle_current);
    if drive <= 0.0 {
        return 0.0;
    }
    let damping = k * k / motor.resistance;
    (-damping + (damping * damping + 4.0 * kq * drive).sqrt()) / (2.0 * kq)
}

/// Current through the motor winding when the prop needs `torque`.
pub fn motor_current(motor: &Motor, torque: f32) -> f32 {
    torque / torque_constant(motor) + motor.idle_current
}

/// Voltage the motor needs to hold speed `w` while drawing `current`.
pub fn motor_voltage(motor: &Motor, w: f32, current: f32) -> f32 {
    torque_constant(motor) * w + motor.resistance * current
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::parts::PROPS;

    #[test]
    fn induced_velocity_matches_momentum_theory() {
        // A 5 inch prop lifting 2 N moves air at about 8 m/s.
        let v = induced_velocity(2.0, 0.127);
        assert!((v - 8.03).abs() < 0.05, "{v}");
    }

    #[test]
    fn props_cannot_beat_the_ideal_rotor() {
        for prop in PROPS {
            let c = hover_coefficients(prop);
            let w = 2000.0;
            let thrust = c.kt * w * w;
            let shaft_power = c.kq * w * w * w;
            let ideal_power = thrust * induced_velocity(thrust, prop.diameter);
            let figure_of_merit = ideal_power / shaft_power;
            assert!((0.35..0.85).contains(&figure_of_merit), "{}: {figure_of_merit}", prop.name);
        }
    }

    #[test]
    fn thrust_falls_as_the_drone_climbs() {
        let table = RotorTable::new(&PROPS[1]);
        assert_eq!(table.at(0.0).kt, hover_coefficients(&PROPS[1]).kt);
        for i in 1..20 {
            let climb = i as f32 * 0.02;
            assert!(table.at(climb).kt < table.at(climb - 0.02).kt, "at {climb}");
        }
        // Near the speed the blade pitch screws forward, there is little thrust left.
        assert!(table.at(0.27).kt < 0.3 * table.at(0.0).kt);
    }

    #[test]
    fn motor_solution_balances() {
        let motor = &crate::physics::parts::MOTORS[2];
        let kq = hover_coefficients(&PROPS[1]).kq;
        let w = motor_speed(motor, kq, 22.2);
        let current = motor_current(motor, kq * w * w);
        assert!((motor_voltage(motor, w, current) - 22.2).abs() < 0.01);
    }
}
