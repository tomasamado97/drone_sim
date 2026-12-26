//! Battery charge and efficiency: how long it flies, and where the power goes.

use super::drone::GRAVITY;
use super::flight::{Airframe, DRAG_COEFFICIENT};
use super::parts::Battery;
use super::pid::MAX_TILT;
use super::rotor::{self, AIR_DENSITY};

/// Drawn by the flight controller, receiver and so on (A).
pub const AVIONICS_CURRENT: f32 = 0.4;
/// Land with this share left: running a lithium pack flat damages it.
pub const RESERVE: f32 = 0.2;

/// Resting voltage of one cell against charge left (0 to 1). Below zero it collapses.
pub fn cell_volts(li_ion: bool, charge: f32) -> f32 {
    const CHARGE: [f32; 10] = [-0.05, 0.0, 0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 0.9, 1.0];
    const LIPO: [f32; 10] = [0.0, 3.3, 3.6, 3.69, 3.75, 3.8, 3.87, 3.99, 4.08, 4.2];
    const LI_ION: [f32; 10] = [0.0, 2.8, 3.1, 3.3, 3.45, 3.62, 3.78, 3.95, 4.05, 4.2];
    let volts = if li_ion { LI_ION } else { LIPO };
    let charge = charge.clamp(CHARGE[0], 1.0);
    let i = CHARGE.iter().rposition(|&c| c <= charge).unwrap_or(0).min(8);
    let t = (charge - CHARGE[i]) / (CHARGE[i + 1] - CHARGE[i]);
    volts[i] + (volts[i + 1] - volts[i]) * t
}

/// Below this voltage per cell, under load, it is time to land.
pub fn low_cell_volts(li_ion: bool) -> f32 {
    if li_ion { 3.0 } else { 3.5 }
}

/// Minutes of flight at a steady current, keeping the reserve.
pub fn minutes(capacity_ah: f32, current: f32) -> f32 {
    (1.0 - RESERVE) * capacity_ah / current * 60.0
}

/// Hover time for a build whose motors draw `motor_current` from this battery.
pub fn hover_minutes(battery: &Battery, motor_current: f32) -> f32 {
    minutes(battery.capacity_ah, motor_current + AVIONICS_CURRENT)
}

/// Steady level flight in calm air.
#[derive(Debug, Clone, Copy)]
pub struct Trim {
    /// Degrees of forward tilt.
    pub tilt: f32,
    /// Power taken from the battery.
    pub watts: f32,
    pub current: f32,
    pub minutes: f32,
    pub range_km: f32,
}

impl Airframe {
    /// (total thrust in grams, electric power in watts) with all motors at `w` rad/s.
    fn lift_and_power(&self, w: f32) -> (f32, f32) {
        let amps = rotor::motor_current(self.motor, self.hover.kq * w * w);
        let grams = 4.0 * self.hover.kt * w * w / GRAVITY * 1000.0;
        (grams, 4.0 * rotor::motor_voltage(self.motor, w, amps) * amps)
    }

    /// Grams of thrust per watt, from slow to full throttle: (total thrust in grams, g/W).
    pub fn efficiency_curve(&self) -> Vec<(f32, f32)> {
        let top = rotor::motor_speed(self.motor, self.hover.kq, self.nominal_volts());
        (8..=50)
            .map(|i| {
                let (grams, watts) = self.lift_and_power(top * i as f32 / 50.0);
                (grams, grams / watts)
            })
            .collect()
    }

    /// The same, at the thrust that holds this drone up.
    pub fn hover_efficiency(&self) -> (f32, f32) {
        let (grams, watts) = self.lift_and_power((self.mass * GRAVITY / 4.0 / self.hover.kt).sqrt());
        (grams, grams / watts)
    }

    /// Level flight at `speed` m/s. `None` if the drone cannot go that fast.
    pub fn level_flight(&self, speed: f32) -> Option<Trim> {
        let weight = self.mass * GRAVITY;
        let drag = 0.5 * AIR_DENSITY * DRAG_COEFFICIENT * speed * speed;
        let mut w = (weight / 4.0 / self.hover.kt).sqrt();
        let (mut tilt, mut coefficients) = (0.0_f32, self.hover);
        // Tilt, thrust and motor speed depend on each other: go round until they agree.
        for _ in 0..30 {
            // Forwards: gravity's share must beat body drag and the drag of the spinning rotors.
            let rotor_drag = 4.0 * self.hover.kt / self.prop_radius * w * speed;
            tilt = ((drag * self.drag_area.z + rotor_drag) / weight).atan();
            // Upwards: thrust carries the weight and the drag pushing down on the tilted body.
            let thrust = weight * tilt.cos() + drag * tilt.sin() * self.drag_area.y;
            // A tilted rotor has air coming in from above, as if it were climbing.
            coefficients = self.table.at(speed * tilt.sin() / (w * self.prop_radius));
            // So fast that the blades no longer bite the air.
            if coefficients.kt <= 0.0 {
                return None;
            }
            w += ((thrust / 4.0 / coefficients.kt).sqrt() - w) * 0.5;
        }

        let amps = rotor::motor_current(self.motor, coefficients.kq * w * w);
        let power = 4.0 * rotor::motor_voltage(self.motor, w, amps) * amps;
        let volts = self.nominal_volts();
        // The battery sags a little, so it has to give more current for the same power.
        let current = power / (volts - self.battery.resistance * power / volts) + AVIONICS_CURRENT;
        if tilt.to_degrees() > MAX_TILT || rotor::motor_voltage(self.motor, w, amps) > volts {
            return None;
        }
        let minutes = minutes(self.battery.capacity_ah, current);
        Some(Trim {
            tilt: tilt.to_degrees(),
            watts: current * volts,
            current,
            minutes,
            range_km: speed * minutes * 60.0 / 1000.0,
        })
    }
}

#[cfg(test)]
mod tests {
    use bevy::math::Vec3;

    use super::*;
    use crate::physics::drone::{Build, analyse, find};
    use crate::physics::flight::{self, STEP, State};
    use crate::physics::parts::BATTERIES;
    use crate::physics::pid::{Controller, Sticks};

    fn fly(air: &Airframe, state: &mut State, control: &mut Controller, sticks: Sticks, seconds: f32) {
        for _ in 0..(seconds / STEP) as u32 {
            let throttle = control.update(air, state, sticks, true, true, STEP);
            flight::step(air, state, throttle, Vec3::ZERO, STEP);
        }
    }

    fn airborne(build: &Build) -> (Airframe, State, Controller) {
        let air = Airframe::new(build).unwrap();
        let (mut state, mut control) = (air.at_rest(), Controller::default());
        fly(&air, &mut state, &mut control, Sticks { climb: 1.0, ..Default::default() }, 3.0);
        fly(&air, &mut state, &mut control, Sticks::default(), 3.0);
        (air, state, control)
    }

    #[test]
    fn cell_voltage_falls_as_it_empties() {
        for li_ion in [false, true] {
            assert!((cell_volts(li_ion, 1.0) - 4.2).abs() < 1e-5);
            assert_eq!(cell_volts(li_ion, -1.0), 0.0);
            for i in -4..100 {
                let c = i as f32 / 100.0;
                assert!(cell_volts(li_ion, c + 0.01) >= cell_volts(li_ion, c), "{c}");
            }
        }
    }

    #[test]
    fn charge_used_matches_current_and_time() {
        let (air, mut state, mut control) = airborne(&Build::example());
        let (before, current) = (state.used_ah, state.current);
        fly(&air, &mut state, &mut control, Sticks::default(), 30.0);
        let used = state.used_ah - before;
        assert!((used - current * 30.0 / 3600.0).abs() < 0.02 * used, "{used} at {current} A");
    }

    #[test]
    fn predicted_hover_time_matches_the_flying_drone() {
        let build = Build::example();
        let (air, mut state, mut control) = airborne(&build);
        state.used_ah = air.used_at(0.5);
        fly(&air, &mut state, &mut control, Sticks::default(), 3.0);
        let hover = analyse(&build).performance.unwrap().hover.unwrap();
        let battery = find(BATTERIES, &build.battery).unwrap();
        let predicted = hover.battery_current + AVIONICS_CURRENT;
        println!("hover: predicted {predicted:.2} A, simulated {:.2} A, {:.1} min", state.current, hover_minutes(battery, hover.battery_current));
        assert!((state.current / predicted - 1.0).abs() < 0.1);
    }

    #[test]
    fn level_flight_sums_match_the_flying_drone() {
        let (air, mut state, mut control) = airborne(&Build::example());
        state.used_ah = air.used_at(0.5);
        state.position.y = 20.0; // above the posts
        fly(&air, &mut state, &mut control, Sticks { pitch: 0.5, ..Default::default() }, 25.0);
        let speed = Vec3::new(state.velocity.x, 0.0, state.velocity.z).length();
        let trim = air.level_flight(speed).unwrap();
        println!("at {speed:.1} m/s: sums {:.1}° {:.2} A, simulator {:.1}° {:.2} A", trim.tilt, trim.current, MAX_TILT * 0.5, state.current);
        assert!(!state.crashed);
        assert!((trim.tilt - MAX_TILT * 0.5).abs() < 2.0, "{}", trim.tilt);
        assert!((trim.current / state.current - 1.0).abs() < 0.1, "{}", trim.current);
    }

    #[test]
    fn an_empty_battery_brings_it_down() {
        let (air, mut state, mut control) = airborne(&Build::example());
        state.used_ah = air.used_at(-0.04);
        fly(&air, &mut state, &mut control, Sticks::default(), 5.0);
        assert!(state.position.y < 1.0, "still at {}", state.position.y);
    }

    #[test]
    fn range_is_best_at_some_speed_in_between() {
        let air = Airframe::new(&Build::example()).unwrap();
        let ranges: Vec<f32> = (1..40).filter_map(|v| air.level_flight(v as f32)).map(|t| t.range_km).collect();
        let best = ranges.iter().copied().fold(0.0, f32::max);
        println!("speeds reached: {} m/s, best range {best:.1} km, at top speed {:.1} km", ranges.len(), ranges.last().unwrap());
        assert!(ranges.len() > 10, "{}", ranges.len());
        assert!(best > ranges[0] && best > *ranges.last().unwrap());
    }

    #[test]
    fn weight_costs_flight_time_and_thrust_costs_efficiency() {
        let time = |build: &Build| {
            let current = analyse(build).performance.unwrap().hover.unwrap().battery_current;
            hover_minutes(find(BATTERIES, &build.battery).unwrap(), current)
        };
        let loaded = Build { payload: Some("Sensor box".into()), ..Build::example() };
        assert!(time(&loaded) < 0.8 * time(&Build::example()));
        for battery in BATTERIES {
            let build = Build { battery: Some(battery.name.into()), ..Build::example() };
            println!("{}: {:.1} min", battery.name, time(&build));
        }

        let air = Airframe::new(&Build::example()).unwrap();
        let (grams, efficiency) = air.hover_efficiency();
        for (g, e) in air.efficiency_curve() {
            if g > grams {
                assert!(e < efficiency, "{g} g at {e} g/W");
            }
        }
        println!("hover: {grams:.0} g at {efficiency:.1} g/W");
    }
}
