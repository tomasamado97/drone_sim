//! Several drones flying one mission in formation. A single drone is a swarm of one, so live
//! flight and the simulate button both run this code.

use bevy::math::{Vec2, Vec3};

use super::drone::Build;
use super::faults::Faults;
use super::flight::{self, Airframe, Gusts, STEP, State};
use super::nav::{Autopilot, Conditions, Task};
use super::pid::{Controller, Sticks};

pub const MAX_DRONES: usize = 12;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Shape {
    Line,
    Vee,
    Grid,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Formation {
    /// Off: one drone.
    pub swarm: bool,
    pub count: usize,
    pub shape: Shape,
    /// Between neighbours, m.
    pub spacing: f32,
}

impl Default for Formation {
    fn default() -> Self {
        Formation { swarm: false, count: 5, shape: Shape::Vee, spacing: 3.0 }
    }
}

impl Formation {
    /// Each drone's pad, which is also how far to the side of the route it flies. Drone 1 first.
    pub fn places(&self) -> Vec<Vec2> {
        if !self.swarm {
            return vec![Vec2::ZERO];
        }
        let count = self.count.clamp(2, MAX_DRONES);
        let columns = (count as f32).sqrt().ceil() as usize;
        let mut places: Vec<Vec2> = (0..count)
            .map(|i| {
                let place = match self.shape {
                    Shape::Line => Vec2::new(i as f32, 0.0),
                    // Drone 1 leads, the rest go alternately right and left, further back.
                    Shape::Vee => {
                        let rank = i.div_ceil(2) as f32;
                        Vec2::new(if i % 2 == 1 { rank } else { -rank }, rank)
                    }
                    Shape::Grid => Vec2::new((i % columns) as f32, (i / columns) as f32),
                };
                place * self.spacing
            })
            .collect();
        // Centre the formation on home.
        let centre = places.iter().sum::<Vec2>() / count as f32;
        places.iter_mut().for_each(|p| *p -= centre);
        places
    }
}

pub struct Drone {
    pub state: State,
    pub control: Controller,
    pub autopilot: Autopilot,
    gusts: Gusts,
    /// It collided with another drone.
    pub hit: bool,
}

/// Fresh drones on their pads.
pub fn line_up(air: &Airframe, formation: &Formation) -> Vec<Drone> {
    formation
        .places()
        .into_iter()
        .enumerate()
        .map(|(i, place)| {
            let mut state = air.at_rest();
            (state.position.x, state.position.z) = (place.x, place.y);
            Drone {
                state,
                control: Controller::default(),
                autopilot: Autopilot::new(place, i),
                // Drones this close together feel the same gusts.
                // ponytail: one gust for the whole swarm; vary it with distance for very wide ones.
                gusts: Gusts::default(),
                hit: false,
            }
        })
        .collect()
}

fn flat(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

/// One physics step of every drone. The pilot's sticks go to all of them; broken motors and
/// props are drone 1's alone. Returns drone 1's throttles.
pub fn tick(air: &Airframe, drones: &mut [Drone], pilot: Sticks, now: &Conditions) -> [f32; 4] {
    // How far out is the GPS of a teammate that can still talk?
    let shared = drones.iter().find_map(|drone| {
        let at = flat(drone.state.position);
        let gps = &drone.autopilot.gps;
        (!drone.state.crashed && gps.own_gps() && !now.signals.deaf(at)).then(|| gps.position - at)
    });

    // Route points are taken together, or the drones fall out of step and cross paths.
    // This is the earliest point any drone in touch is still on its way to.
    let behind = drones
        .iter()
        .filter(|d| !d.state.crashed && !now.signals.deaf(flat(d.state.position)))
        .filter_map(|d| match d.autopilot.task {
            Task::Takeoff => Some(0),
            Task::Goto(i) if d.autopilot.arrived.is_none() => Some(i),
            _ => None,
        })
        .min();
    for drone in drones.iter_mut() {
        let heard = !now.signals.deaf(flat(drone.state.position));
        drone.autopilot.hold = matches!(drone.autopilot.task, Task::Goto(i) if heard && behind.is_some_and(|b| b <= i));
    }

    let mut first = [0.0; 4];
    for (i, drone) in drones.iter_mut().enumerate() {
        let Drone { state, control, autopilot, gusts, .. } = drone;
        (control.gains, control.sensors) = (now.gains, now.sensors);
        state.faults = if i == 0 { now.faults } else { Faults::default() };
        let (sticks, own) = autopilot.update(state, pilot, &now.mission, &now.signals, shared, STEP);
        // The autopilot needs the flight controller and altitude hold.
        let throttle = control.update(air, state, sticks, own || now.stabilise, own || now.hold_altitude, STEP);
        let wind = gusts.wind(now.wind, now.gusts, STEP);
        flight::step(air, state, throttle, wind, STEP);
        if i == 0 {
            first = throttle;
        }
    }

    for i in 1..drones.len() {
        let (before, rest) = drones.split_at_mut(i);
        let b = &mut rest[0];
        for a in before {
            if !(a.state.crashed && b.state.crashed) && a.state.position.distance(b.state.position) < 2.0 * air.reach {
                for drone in [a, &mut *b] {
                    drone.hit |= !drone.state.crashed;
                    drone.state.crashed = true;
                }
            }
        }
    }
    first
}

/// How the route went for one drone, when flown ahead of time.
pub struct Preview {
    /// Where it really flew, twice a second.
    pub track: Vec<Vec2>,
    pub seconds: f32,
    /// Charge left at the end, 1 is full.
    pub charge: f32,
    pub reached: usize,
    /// Metres from its pad at the end.
    pub from_home: f32,
    pub outcome: String,
}

pub struct Report {
    /// Drone 1 first.
    pub drones: Vec<Preview>,
    /// The nearest any two drones came, centre to centre, m. Infinite for one drone.
    pub closest: f32,
}

/// Flies the whole route now, as fast as the computer can.
pub fn preview(build: &Build, now: &Conditions) -> Option<Report> {
    let air = Airframe::loaded(build, &now.faults)?;
    let mut drones = line_up(&air, &now.formation);
    drones.iter_mut().for_each(|d| d.autopilot.start());
    let mut tracks: Vec<Vec<Vec2>> = drones.iter().map(|d| vec![d.autopilot.home]).collect();
    // When each drone's flight was over, and the charge it had then.
    let mut ended: Vec<Option<(f32, f32)>> = vec![None; drones.len()];
    let mut closest = f32::INFINITY;
    let mut steps = 0_u32;
    let limit = (20.0 * 60.0 / STEP) as u32;
    while steps < limit && ended.iter().any(Option::is_none) {
        tick(&air, &mut drones, Sticks::default(), now);
        steps += 1;
        let seconds = steps as f32 * STEP;
        for ((drone, track), end) in drones.iter().zip(&mut tracks).zip(&mut ended) {
            if end.is_some() {
                continue;
            }
            if steps % 1000 == 0 {
                track.push(flat(drone.state.position));
            }
            // Still on the pad after a while: it is not going to take off.
            let stuck = seconds > 5.0 && drone.autopilot.task == Task::Takeoff && drone.state.on_ground;
            if drone.state.crashed || drone.autopilot.task == Task::Done || stuck {
                *end = Some((seconds, air.charge(drone.state.used_ah)));
            }
        }
        if steps % 100 == 0 {
            for (i, a) in drones.iter().enumerate() {
                for b in &drones[i + 1..] {
                    closest = closest.min(a.state.position.distance(b.state.position));
                }
            }
        }
    }

    let drones = drones
        .iter()
        .zip(tracks)
        .zip(ended)
        .map(|((drone, mut track), end)| {
            let (state, autopilot) = (&drone.state, &drone.autopilot);
            let (seconds, charge) = end.unwrap_or((steps as f32 * STEP, air.charge(state.used_ah)));
            track.push(flat(state.position));
            let outcome = if drone.hit {
                "Collided".into()
            } else if state.crashed {
                "Crashed".into()
            } else if autopilot.task != Task::Done {
                "Did not finish".into()
            } else if !autopilot.why.is_empty() {
                format!("Cut short: {}", autopilot.why)
            } else {
                "Route flown".into()
            };
            Preview {
                track,
                seconds,
                charge,
                reached: autopilot.reached,
                from_home: flat(state.position).distance(autopilot.home),
                outcome,
            }
        })
        .collect();
    Some(Report { drones, closest })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::faults::Sensors;
    use crate::physics::nav::{Mission, Signals};
    use crate::physics::pid::Gains;

    fn conditions(formation: Formation, signals: Signals) -> Conditions {
        Conditions {
            gains: Gains::default(),
            sensors: Sensors::default(),
            faults: Faults::default(),
            signals,
            mission: Mission::example(),
            formation,
            wind: Vec3::ZERO,
            gusts: 0.0,
            stabilise: true,
            hold_altitude: true,
        }
    }

    fn swarm(count: usize, shape: Shape) -> Formation {
        Formation { swarm: true, count, shape, ..Default::default() }
    }

    fn run(now: &Conditions) -> Report {
        let report = preview(&Build::example(), now).unwrap();
        for (i, d) in report.drones.iter().enumerate() {
            println!("drone {}: {}, {} points, {:.0} s, {:.1} m from pad", i + 1, d.outcome, d.reached, d.seconds, d.from_home);
        }
        println!("closest {:.2} m", report.closest);
        report
    }

    fn flew(report: &Report) -> usize {
        report.drones.iter().filter(|d| d.outcome == "Route flown").count()
    }

    #[test]
    fn places_are_centred_and_apart() {
        for shape in [Shape::Line, Shape::Vee, Shape::Grid] {
            let places = swarm(MAX_DRONES, shape).places();
            assert_eq!(places.len(), MAX_DRONES);
            assert!(places.iter().sum::<Vec2>().length() < 1e-3, "{shape:?}");
            for (i, a) in places.iter().enumerate() {
                assert!(places[i + 1..].iter().all(|b| a.distance(*b) > 2.9), "{shape:?}");
            }
        }
        assert_eq!(Formation::default().places(), [Vec2::ZERO]);
    }

    #[test]
    fn every_formation_flies_the_route_without_touching() {
        for shape in [Shape::Line, Shape::Vee, Shape::Grid] {
            for wind in [Vec3::ZERO, Vec3::new(4.0, 0.0, 2.0)] {
                let formation = swarm(6, shape);
                let now = Conditions { wind, gusts: wind.length() / 3.0, ..conditions(formation, Signals::default()) };
                let report = run(&now);
                assert_eq!(flew(&report), 6, "{shape:?} {wind}");
                assert!(report.closest > 1.5, "{shape:?}: {}", report.closest);
                assert!(report.drones.iter().all(|d| d.from_home < 2.0));
            }
        }
    }

    #[test]
    fn drones_take_route_points_together() {
        let mut now = conditions(swarm(5, Shape::Vee), Signals::default());
        (now.wind, now.gusts) = (Vec3::new(5.0, 0.0, 3.0), 2.0);
        let air = Airframe::new(&Build::example()).unwrap();
        let mut drones = line_up(&air, &now.formation);
        drones.iter_mut().for_each(|d| d.autopilot.start());
        for _ in 0..(30.0 / STEP) as u32 {
            tick(&air, &mut drones, Sticks::default(), &now);
            assert!(drones.iter().all(|d| d.autopilot.reached == drones[0].autopilot.reached));
        }
        assert!(drones[0].autopilot.reached >= 2);
    }

    #[test]
    fn drones_on_top_of_each_other_collide() {
        let now = conditions(Formation { spacing: 0.1, ..swarm(2, Shape::Line) }, Signals::default());
        let report = run(&now);
        assert!(report.drones.iter().all(|d| d.outcome == "Collided"));
    }

    #[test]
    fn a_broken_drone_does_not_stop_the_others() {
        let mut now = conditions(swarm(4, Shape::Line), Signals::default());
        now.faults.motor[0] = 0.0;
        let report = run(&now);
        assert_ne!(report.drones[0].outcome, "Route flown");
        assert_eq!(flew(&report), 3);
    }

    #[test]
    fn teammates_outside_the_jamming_guide_those_inside() {
        // The circle covers one side of a wide line only.
        let area = Some((Vec2::new(12.0, -15.0), 10.0));
        let formation = Formation { spacing: 6.0, ..swarm(4, Shape::Line) };
        let jammed = Signals { jam_gps: true, area, ..Default::default() };
        let alone = run(&conditions(formation, jammed));
        assert!(flew(&alone) < 4);
        let helped = run(&conditions(formation, Signals { share_position: true, ..jammed }));
        assert_eq!(flew(&helped), 4);
    }
}
