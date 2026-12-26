//! Finding the way: GPS, the radio link and what attacks them, and the autopilot that
//! flies a route. Map positions are `Vec2(x, z)` in metres, home at zero, north is -z.
//!
//! Jamming drowns a signal, so it is simply gone. Spoofing replaces it with a believable
//! false one, so the drone does not know anything is wrong.

use bevy::math::{Vec2, Vec3};

use super::drone::{Build, GRAVITY};
use super::faults::{Faults, Noise, Sensors};
use super::flight::{self, Airframe, Gusts, STEP, State};
use super::pid::{Controller, Gains, MAX_TILT, Sticks};

/// Height for flying home, over the posts.
const RETURN_HEIGHT: f32 = 5.0;
/// Seconds without GPS before the autopilot gives up and lands.
const GPS_PATIENCE: f32 = 5.0;
/// A position this far from where the drone expected to be is not believed (m).
const JUMP_LIMIT: f32 = 3.0;

/// What the drone does when it can no longer hear the pilot.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Failsafe {
    /// Finish the route, or hover if there is none.
    CarryOn,
    ReturnHome,
    Land,
}

/// Attacks on the drone's signals, and how it defends itself.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Signals {
    pub jam_radio: bool,
    pub jam_gps: bool,
    pub spoof: bool,
    /// How far the false position ends up from the true one, m.
    pub spoof_distance: f32,
    /// Which way the false position is pushed, degrees from north.
    pub spoof_bearing: f32,
    /// How fast it is pushed there, m/s. Slow is hard to notice.
    pub spoof_speed: f32,
    /// Centre and radius of where the attacks reach. `None` is everywhere.
    pub area: Option<(Vec2, f32)>,
    pub failsafe: Failsafe,
    /// Reject GPS positions that jump.
    pub check_gps: bool,
}

impl Default for Signals {
    fn default() -> Self {
        Signals {
            jam_radio: false,
            jam_gps: false,
            spoof: false,
            spoof_distance: 20.0,
            spoof_bearing: 90.0,
            spoof_speed: 1.0,
            area: None,
            failsafe: Failsafe::ReturnHome,
            check_gps: false,
        }
    }
}

impl Signals {
    pub fn reaches(&self, at: Vec2) -> bool {
        self.area.is_none_or(|(centre, radius)| at.distance(centre) <= radius)
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Waypoint {
    pub at: Vec2,
    pub height: f32,
}

#[derive(Clone, PartialEq, Debug)]
pub struct Mission {
    pub points: Vec<Waypoint>,
    /// m/s
    pub speed: f32,
    /// Fly home after the last point. Otherwise land there.
    pub return_home: bool,
}

impl Default for Mission {
    fn default() -> Self {
        Mission { points: Vec::new(), speed: 6.0, return_home: true }
    }
}

impl Mission {
    pub fn example() -> Self {
        let points = [(0.0, -25.0, 5.0), (30.0, -40.0, 8.0), (35.0, 5.0, 5.0)]
            .map(|(x, z, height)| Waypoint { at: Vec2::new(x, z), height });
        Mission { points: points.to_vec(), ..Default::default() }
    }

    /// Length of the route from home, in a straight line between points (m).
    pub fn length(&self) -> f32 {
        let mut at = Vec2::ZERO;
        let mut length = 0.0;
        for point in &self.points {
            length += at.distance(point.at);
            at = point.at;
        }
        if self.return_home { length + at.length() } else { length }
    }
}

/// The receiver. Ten readings a second, a little noisy.
#[derive(Default)]
pub struct Gps {
    pub position: Vec2,
    pub velocity: Vec2,
    pub fix: bool,
    /// The check has caught a false signal and ignores GPS from now on.
    pub distrusted: bool,
    /// How far the spoofer has pushed the position.
    offset: Vec2,
    wait: f32,
    noise: Noise,
}

impl Gps {
    fn update(&mut self, truth: Vec2, velocity: Vec2, signals: &Signals, dt: f32) {
        let reached = signals.reaches(truth);
        let before = self.offset;
        if signals.spoof && reached {
            let bearing = signals.spoof_bearing.to_radians();
            let wanted = Vec2::new(bearing.sin(), -bearing.cos()) * signals.spoof_distance;
            self.offset += (wanted - self.offset).clamp_length_max(signals.spoof_speed * dt);
        } else {
            self.offset = Vec2::ZERO; // the real signal is back
        }
        if !signals.check_gps {
            self.distrusted = false;
        }

        self.position += self.velocity * dt; // carry on between readings
        self.wait -= dt;
        if self.wait > 0.0 {
            return;
        }
        self.wait += 0.1;
        if signals.jam_gps && reached {
            self.fix = false;
            return;
        }
        let mut jitter = |size: f32| Vec2::new(self.noise.sample(), self.noise.sample()) * size;
        let position = truth + self.offset + jitter(0.4);
        let drifting = if self.offset == before { Vec2::ZERO } else { (self.offset - before).normalize() * signals.spoof_speed };
        // A spoofer fakes the speed to match, or it would be caught at once.
        let speed = velocity + jitter(0.1) + drifting;
        if signals.check_gps && self.fix && position.distance(self.position) > JUMP_LIMIT {
            self.distrusted = true;
        }
        (self.position, self.velocity, self.fix) = (position, speed, !self.distrusted);
    }
}

/// What is flying the drone.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Task {
    #[default]
    Manual,
    Takeoff,
    Goto(usize),
    Hold(Vec2),
    Return,
    /// Coming down, over this spot if it knows where it is.
    Land(Vec2),
    Done,
}

#[derive(Default)]
pub struct Autopilot {
    pub task: Task,
    pub gps: Gps,
    /// Why the autopilot changed its plan, if it did.
    pub why: &'static str,
    /// Route points reached.
    pub reached: usize,
    /// Extra push that builds up against wind, m/s^2.
    integral: Vec2,
    lost_for: f32,
    height: f32,
}

fn flat(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

impl Autopilot {
    pub fn start(&mut self) {
        (self.task, self.why, self.reached, self.integral) = (Task::Takeoff, "", 0, Vec2::ZERO);
    }

    pub fn stop(&mut self) {
        (self.task, self.why) = (Task::Manual, "");
    }

    fn land(&mut self, why: &'static str) {
        (self.task, self.why) = (Task::Land(self.gps.position), why);
    }

    /// Stick positions that steer towards `target`.
    fn steer(&mut self, target: Vec2, speed: f32, heading: f32, dt: f32) -> Sticks {
        let away = target - self.gps.position;
        let distance = away.length();
        // Slow down in time to stop there.
        let wanted = away.normalize_or_zero() * speed.min(0.7 * distance).min((5.0 * distance).sqrt());
        let error = wanted - self.gps.velocity;
        if error.length() < 3.0 {
            self.integral = (self.integral + error * 0.6 * dt).clamp_length_max(6.0);
        }
        // Tilting by an angle accelerates by about g times that angle.
        let lean = ((error * 1.8).clamp_length_max(5.0) + self.integral) / GRAVITY;
        let forward = Vec2::new(-heading.sin(), -heading.cos());
        let right = Vec2::new(heading.cos(), -heading.sin());
        let limit = MAX_TILT.to_radians();
        let mut sticks = Sticks {
            pitch: (lean.dot(forward) / limit).clamp(-1.0, 1.0),
            roll: (lean.dot(right) / limit).clamp(-1.0, 1.0),
            ..Default::default()
        };
        if distance > 4.0 {
            // Turn the nose the way it is going.
            let turn = (-away.x).atan2(-away.y) - heading;
            let turn = turn.sin().atan2(turn.cos()); // the short way round
            sticks.yaw = -turn.clamp(-0.6, 0.6);
        }
        sticks
    }

    /// Decides the sticks for this step: the pilot's, or its own. True if its own.
    pub fn update(&mut self, state: &State, pilot: Sticks, mission: &Mission, signals: &Signals, dt: f32) -> (Sticks, bool) {
        let truth = flat(state.position);
        self.gps.update(truth, flat(state.velocity), signals, dt);
        let deaf = signals.jam_radio && signals.reaches(truth);

        // The pilot takes over by moving a stick, if the drone can hear it.
        let moved = [pilot.pitch, pilot.roll, pilot.yaw, pilot.climb].iter().any(|v| v.abs() > 0.2);
        if !deaf && moved {
            self.stop();
        }
        if deaf && !state.on_ground && matches!(self.task, Task::Manual | Task::Takeoff | Task::Goto(_)) {
            match signals.failsafe {
                Failsafe::ReturnHome => (self.task, self.why) = (Task::Return, "radio lost"),
                Failsafe::Land => self.land("radio lost"),
                Failsafe::CarryOn if self.task == Task::Manual => {
                    (self.task, self.why) = (Task::Hold(self.gps.position), "radio lost");
                    self.height = state.position.y;
                }
                Failsafe::CarryOn => {}
            }
        }
        if self.task == Task::Manual {
            return (if deaf { Sticks::default() } else { pilot }, false);
        }

        if self.task == Task::Takeoff && state.position.y > 2.0 {
            self.task = Task::Goto(0);
        }
        if let Task::Goto(i) = self.task {
            match mission.points.get(i) {
                Some(point) => {
                    self.height = point.height;
                    let there = self.gps.fix && self.gps.position.distance(point.at) < 1.5;
                    if there && (state.position.y - point.height).abs() < 1.0 {
                        (self.task, self.reached) = (Task::Goto(i + 1), i + 1);
                    }
                }
                None if mission.return_home => self.task = Task::Return,
                None => self.task = Task::Land(self.gps.position),
            }
        }

        let target = match self.task {
            Task::Goto(i) => mission.points.get(i).map(|p| p.at),
            Task::Hold(at) | Task::Land(at) => Some(at),
            Task::Return => {
                self.height = RETURN_HEIGHT;
                if self.gps.fix && self.gps.position.length() < 1.0 {
                    self.task = Task::Land(Vec2::ZERO);
                }
                Some(Vec2::ZERO)
            }
            _ => None,
        };

        // Which way the nose points comes from the compass, taken to be perfect.
        let nose = state.orientation * Vec3::NEG_Z;
        let heading = (-nose.x).atan2(-nose.z);
        let climb = |height: f32| ((height - state.position.y) / 3.0).clamp(-0.6, 1.0);
        let sticks = match (self.task, target) {
            (Task::Takeoff, _) => Sticks { climb: 1.0, ..Default::default() },
            (Task::Land(spot), _) => {
                if state.on_ground {
                    self.task = Task::Done;
                }
                // Level out just above the ground, so it does not touch down leaning.
                let hold = self.gps.fix && state.position.y > 0.5;
                let level = Sticks::default();
                let sticks = if hold { self.steer(spot, 1.5, heading, dt) } else { level };
                Sticks { climb: if state.position.y > 1.5 { -0.35 } else { -0.2 }, yaw: 0.0, ..sticks }
            }
            (_, Some(target)) if self.gps.fix => {
                self.lost_for = 0.0;
                let speed = mission.speed;
                Sticks { climb: climb(self.height), ..self.steer(target, speed, heading, dt) }
            }
            (_, Some(_)) => {
                // No position: stay level and hope it comes back.
                self.lost_for += dt;
                if self.lost_for > GPS_PATIENCE {
                    self.land(if self.gps.distrusted { "GPS looks false" } else { "no GPS" });
                }
                Sticks { climb: climb(self.height), ..Default::default() }
            }
            _ => Sticks { climb: -1.0, ..Default::default() }, // done: motors idle on the ground
        };
        (sticks, true)
    }

    /// One line about what it is doing.
    pub fn status(&self) -> String {
        let doing = match self.task {
            Task::Manual => return String::new(),
            Task::Takeoff => "taking off".into(),
            Task::Goto(i) => format!("flying to point {}", i + 1),
            Task::Hold(_) => "holding position".into(),
            Task::Return => "returning home".into(),
            Task::Land(_) => "landing".into(),
            Task::Done => "finished".into(),
        };
        if self.why.is_empty() { format!("Autopilot: {doing}") } else { format!("Autopilot: {doing} ({})", self.why) }
    }
}

/// Everything around a flight that can be changed while it goes on.
#[derive(Clone, PartialEq)]
pub struct Conditions {
    pub gains: Gains,
    pub sensors: Sensors,
    pub faults: Faults,
    pub signals: Signals,
    pub mission: Mission,
    /// Mean wind, m/s.
    pub wind: Vec3,
    pub gusts: f32,
    pub stabilise: bool,
    pub hold_altitude: bool,
}

/// One physics step of autopilot, flight controller and drone. Returns the throttles.
pub fn tick(
    air: &Airframe,
    state: &mut State,
    control: &mut Controller,
    autopilot: &mut Autopilot,
    gusts: &mut Gusts,
    pilot: Sticks,
    now: &Conditions,
) -> [f32; 4] {
    (control.gains, control.sensors, state.faults) = (now.gains, now.sensors, now.faults);
    let (sticks, own) = autopilot.update(state, pilot, &now.mission, &now.signals, STEP);
    // The autopilot needs the flight controller and altitude hold.
    let throttle = control.update(air, state, sticks, own || now.stabilise, own || now.hold_altitude, STEP);
    let wind = gusts.wind(now.wind, now.gusts, STEP);
    flight::step(air, state, throttle, wind, STEP);
    throttle
}

/// How a route went when flown ahead of time.
pub struct Preview {
    /// Where it really flew, twice a second.
    pub track: Vec<Vec2>,
    pub seconds: f32,
    /// Charge left at the end, 1 is full.
    pub charge: f32,
    pub reached: usize,
    /// Metres from home at the end.
    pub from_home: f32,
    pub outcome: String,
}

/// Flies the whole route now, as fast as the computer can.
pub fn preview(build: &Build, now: &Conditions) -> Option<Preview> {
    let air = Airframe::loaded(build, &now.faults)?;
    let mut state = air.at_rest();
    let (mut control, mut autopilot, mut gusts) = (Controller::default(), Autopilot::default(), Gusts::default());
    autopilot.start();
    let mut track = vec![Vec2::ZERO];
    let mut steps = 0_u32;
    let limit = (20.0 * 60.0 / STEP) as u32;
    while steps < limit && !state.crashed && autopilot.task != Task::Done {
        tick(&air, &mut state, &mut control, &mut autopilot, &mut gusts, Sticks::default(), now);
        steps += 1;
        if steps % 1000 == 0 {
            track.push(flat(state.position));
        }
        // Still on the pad after a while: it is not going to take off.
        if steps as f32 * STEP > 5.0 && autopilot.task == Task::Takeoff && state.on_ground {
            break;
        }
    }
    track.push(flat(state.position));
    let outcome = if state.crashed {
        "Crashed".into()
    } else if autopilot.task != Task::Done {
        "Did not finish".into()
    } else if !autopilot.why.is_empty() {
        format!("Cut short: {}", autopilot.why)
    } else {
        "Route flown".into()
    };
    Some(Preview {
        track,
        seconds: steps as f32 * STEP,
        charge: air.charge(state.used_ah),
        reached: autopilot.reached,
        from_home: flat(state.position).length(),
        outcome,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn conditions(signals: Signals) -> Conditions {
        Conditions {
            gains: Gains::default(),
            sensors: Sensors::default(),
            faults: Faults::default(),
            signals,
            mission: Mission::example(),
            wind: Vec3::ZERO,
            gusts: 0.0,
            stabilise: true,
            hold_altitude: true,
        }
    }

    fn run(now: &Conditions) -> Preview {
        let preview = preview(&Build::example(), now).unwrap();
        println!(
            "{}: {} points, {:.0} s, {:.0} % left, ends {:.1} m from home",
            preview.outcome, preview.reached, preview.seconds, preview.charge * 100.0, preview.from_home
        );
        preview
    }

    /// Closest the true track came to a point.
    fn closest(preview: &Preview, at: Vec2) -> f32 {
        preview.track.iter().map(|p| p.distance(at)).fold(f32::MAX, f32::min)
    }

    #[test]
    fn flies_the_route_and_comes_home_in_wind_and_gusts() {
        for wind in [Vec3::ZERO, Vec3::new(5.0, 0.0, 3.0)] {
            let now = Conditions { wind, gusts: wind.length() / 4.0, sensors: Sensors::presets()[1].1, ..conditions(Signals::default()) };
            let flown = run(&now);
            assert_eq!(flown.outcome, "Route flown");
            assert_eq!(flown.reached, 3);
            assert!(flown.from_home < 2.0, "{}", flown.from_home);
            for point in &now.mission.points {
                assert!(closest(&flown, point.at) < 3.5, "{point:?}");
            }
        }
    }

    #[test]
    fn jammed_gps_makes_it_give_up_and_land() {
        let area = Some((Vec2::new(30.0, -40.0), 15.0));
        let flown = run(&conditions(Signals { jam_gps: true, area, ..Default::default() }));
        assert_eq!(flown.outcome, "Cut short: no GPS");
        assert_eq!(flown.reached, 1);
        assert!(flown.from_home > 20.0);
    }

    #[test]
    fn jammed_radio_triggers_the_chosen_failsafe() {
        let area = Some((Vec2::new(0.0, -25.0), 10.0));
        let jammed = |failsafe| run(&conditions(Signals { jam_radio: true, area, failsafe, ..Default::default() }));
        let home = jammed(Failsafe::ReturnHome);
        assert!(home.from_home < 2.0 && home.reached == 0, "{}", home.from_home);
        let landed = jammed(Failsafe::Land);
        assert!(landed.from_home > 12.0 && landed.reached == 0, "{}", landed.from_home);
        assert_eq!(jammed(Failsafe::CarryOn).reached, 3); // a route does not need the radio
    }

    #[test]
    fn returning_home_without_gps_is_not_possible() {
        let signals = Signals { jam_radio: true, jam_gps: true, area: Some((Vec2::new(0.0, -25.0), 10.0)), ..Default::default() };
        let flown = run(&conditions(signals));
        assert_eq!(flown.outcome, "Cut short: no GPS");
        assert!(flown.from_home > 10.0);
    }

    #[test]
    fn spoofing_lands_it_somewhere_else() {
        // Pushed 20 m east, so it corrects 20 m west of where it should be.
        let flown = run(&conditions(Signals { spoof: true, ..Default::default() }));
        assert_eq!(flown.outcome, "Route flown"); // the drone thinks all went well
        let end = *flown.track.last().unwrap();
        assert!(end.distance(Vec2::new(-20.0, 0.0)) < 3.0, "{end}");
    }

    #[test]
    fn the_gps_check_catches_a_jump_but_not_a_slow_pull() {
        let checked = |spoof_speed| {
            run(&conditions(Signals { spoof: true, check_gps: true, spoof_speed, area: Some((Vec2::new(0.0, -25.0), 10.0)), ..Default::default() }))
        };
        assert_eq!(checked(200.0).outcome, "Cut short: GPS looks false");
        // A slow pull passes the check: the drone never complains.
        let fooled = run(&conditions(Signals { spoof: true, check_gps: true, spoof_speed: 1.0, ..Default::default() }));
        assert_eq!(fooled.outcome, "Route flown");
        assert!(fooled.from_home > 15.0);
    }
}
