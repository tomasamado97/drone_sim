//! Finding the way: GPS, the radio link and what attacks them, and the autopilot that
//! flies a route. Map positions are `Vec2(x, z)` in metres, home at zero, north is -z.
//!
//! Jamming drowns a signal, so it is simply gone. Spoofing replaces it with a believable
//! false one, so the drone does not know anything is wrong.

use bevy::math::{Vec2, Vec3};

use super::drone::GRAVITY;
use super::faults::{Faults, Noise, Sensors};
use super::flight::State;
use super::pid::{Gains, MAX_TILT, Sticks};
use super::swarm::Formation;

/// Height for flying home, over the posts.
const RETURN_HEIGHT: f32 = 5.0;
/// Longest a drone waits at a route point for the rest of its swarm (s).
const SWARM_PATIENCE: f32 = 10.0;
/// Seconds without GPS before the autopilot gives up and lands.
const GPS_PATIENCE: f32 = 5.0;
/// A position this far from where the drone expected to be is not believed (m).
const JUMP_LIMIT: f32 = 3.0;
/// How much further out it may expect to be for each second without GPS (m/s).
const DRIFT_ALLOWANCE: f32 = 0.25;
/// GPS speed this far from the camera's, averaged over a couple of seconds, is not believed (m/s).
const DOUBT_LIMIT: f32 = 0.3;
/// A frequency-hopping radio is only drowned this close to the jammer, as a share of its reach.
// ponytail: a flat share of the radius; model signal strength against distance if it ever matters.
pub const HOP_REACH: f32 = 0.5;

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
    /// The radio changes frequency all the time, so a jammer has to be closer.
    pub hop_radio: bool,
    /// Compare GPS with the ground seen going by, and reject it if they disagree.
    pub cross_check: bool,
    /// Without usable GPS, carry on by watching the ground go by.
    pub camera_nav: bool,
    /// In a swarm, drones with GPS tell the others where they are.
    pub share_position: bool,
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
            hop_radio: false,
            cross_check: false,
            camera_nav: false,
            share_position: false,
        }
    }
}

impl Signals {
    pub fn reaches(&self, at: Vec2) -> bool {
        self.area.is_none_or(|(centre, radius)| at.distance(centre) <= radius)
    }

    /// The drone here cannot hear the pilot or its teammates.
    pub fn deaf(&self, at: Vec2) -> bool {
        let share = if self.hop_radio { HOP_REACH } else { 1.0 };
        self.jam_radio && self.area.is_none_or(|(centre, radius)| at.distance(centre) <= radius * share)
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

/// Where the position in use comes from.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Source {
    #[default]
    Gps,
    Teammate,
    Camera,
}

/// Where the drone thinks it is: its GPS receiver (ten readings a second, a little noisy),
/// or a countermeasure standing in for it.
#[derive(Default)]
pub struct Position {
    pub position: Vec2,
    pub velocity: Vec2,
    pub fix: bool,
    pub source: Source,
    /// A check has caught a false signal and GPS is ignored from now on.
    pub distrusted: bool,
    /// How far the spoofer has pushed the position.
    offset: Vec2,
    wait: f32,
    noise: Noise,
    /// How far GPS speed has been disagreeing with the camera's.
    doubt: Vec2,
    /// Seconds spent going by the camera alone.
    blind: f32,
    /// The camera's steady error, m/s.
    bias: Vec2,
}

impl Position {
    /// Its own GPS, believed.
    pub fn own_gps(&self) -> bool {
        self.fix && self.source == Source::Gps
    }

    /// `shared` is how far out a teammate's GPS is, if one can help.
    fn update(&mut self, truth: Vec2, velocity: Vec2, signals: &Signals, shared: Option<Vec2>, dt: f32) {
        let reached = signals.reaches(truth);
        let before = self.offset;
        if signals.spoof && reached {
            let bearing = signals.spoof_bearing.to_radians();
            let wanted = Vec2::new(bearing.sin(), -bearing.cos()) * signals.spoof_distance;
            self.offset += (wanted - self.offset).clamp_length_max(signals.spoof_speed * dt);
        } else {
            self.offset = Vec2::ZERO; // the real signal is back
        }
        if !signals.check_gps && !signals.cross_check {
            self.distrusted = false;
        }

        self.position += self.velocity * dt; // carry on between readings
        self.wait -= dt;
        if self.wait > 0.0 {
            return;
        }
        self.wait += 0.1;
        // The downward camera has no radio signal to attack, but it is a little wrong.
        let seen = Vec2::from_angle(0.008).rotate(velocity) * 1.004 + self.bias;
        let mut jitter = |size: f32| Vec2::new(self.noise.sample(), self.noise.sample()) * size;
        if signals.jam_gps && reached {
            self.doubt = Vec2::ZERO;
        } else {
            let position = truth + self.offset + jitter(0.4);
            let drifting = if self.offset == before { Vec2::ZERO } else { (self.offset - before).normalize() * signals.spoof_speed };
            // A spoofer fakes the speed to match, or it would be caught at once.
            let speed = velocity + jitter(0.1) + drifting;
            if signals.cross_check {
                self.doubt += (speed - seen - self.doubt) * 0.05;
                self.distrusted |= self.doubt.length() > DOUBT_LIMIT;
            }
            let allowed = JUMP_LIMIT + DRIFT_ALLOWANCE * self.blind;
            if (signals.check_gps || signals.cross_check) && self.fix && position.distance(self.position) > allowed {
                self.distrusted = true;
            }
            if !self.distrusted {
                (self.position, self.velocity, self.fix) = (position, speed, true);
                (self.source, self.blind) = (Source::Gps, 0.0);
                return;
            }
        }

        // No usable GPS: the next best thing.
        if let Some(error) = shared.filter(|_| signals.share_position && !signals.deaf(truth)) {
            // Measured from the teammate, so it is as wrong as the teammate is.
            (self.position, self.velocity) = (truth + error + jitter(0.5), velocity + jitter(0.2));
            (self.source, self.fix, self.blind) = (Source::Teammate, true, 0.0);
        } else if signals.camera_nav {
            self.velocity = seen;
            (self.source, self.fix) = (Source::Camera, true);
            self.blind += 0.1;
        } else {
            self.fix = false;
        }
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
    pub gps: Position,
    /// This drone's pad. In a swarm it flies the route this far to the side.
    pub home: Vec2,
    /// Why the autopilot changed its plan, if it did.
    pub why: &'static str,
    /// Route points reached.
    pub reached: usize,
    /// Seconds spent at the present point, once there.
    pub arrived: Option<f32>,
    /// Teammates are still on their way to it.
    pub hold: bool,
    /// Extra push that builds up against wind, m/s^2.
    integral: Vec2,
    lost_for: f32,
    height: f32,
}

fn flat(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

impl Autopilot {
    /// For the drone on the pad at `home`. `number` makes its errors its own.
    pub fn new(home: Vec2, number: usize) -> Self {
        let gps = Position {
            position: home,
            noise: Noise::seeded(number),
            bias: Vec2::from_angle(1.0 + 2.4 * number as f32) * 0.04,
            ..Default::default()
        };
        Autopilot { gps, home, ..Default::default() }
    }

    pub fn start(&mut self) {
        (self.task, self.why, self.reached, self.integral) = (Task::Takeoff, "", 0, Vec2::ZERO);
        (self.arrived, self.hold) = (None, false);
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
    pub fn update(
        &mut self,
        state: &State,
        pilot: Sticks,
        mission: &Mission,
        signals: &Signals,
        shared: Option<Vec2>,
        dt: f32,
    ) -> (Sticks, bool) {
        let truth = flat(state.position);
        self.gps.update(truth, flat(state.velocity), signals, shared, dt);
        let deaf = signals.deaf(truth);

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
                    let there = self.gps.fix && self.gps.position.distance(point.at + self.home) < 1.5;
                    if there && (state.position.y - point.height).abs() < 1.0 {
                        self.arrived.get_or_insert(0.0);
                    }
                    if let Some(waited) = &mut self.arrived {
                        *waited += dt;
                        if !self.hold || *waited > SWARM_PATIENCE {
                            (self.task, self.reached, self.arrived) = (Task::Goto(i + 1), i + 1, None);
                        }
                    }
                }
                None if mission.return_home => self.task = Task::Return,
                None => self.task = Task::Land(self.gps.position),
            }
        }

        let target = match self.task {
            Task::Goto(i) => mission.points.get(i).map(|p| p.at + self.home),
            Task::Hold(at) | Task::Land(at) => Some(at),
            Task::Return => {
                self.height = RETURN_HEIGHT;
                if self.gps.fix && self.gps.position.distance(self.home) < 1.0 {
                    self.task = Task::Land(self.home);
                }
                Some(self.home)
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
    pub formation: Formation,
    /// Mean wind, m/s.
    pub wind: Vec3,
    pub gusts: f32,
    pub stabilise: bool,
    pub hold_altitude: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::drone::Build;
    use crate::physics::swarm::{self, Preview};

    fn conditions(signals: Signals) -> Conditions {
        Conditions {
            gains: Gains::default(),
            sensors: Sensors::default(),
            faults: Faults::default(),
            signals,
            mission: Mission::example(),
            formation: Formation::default(),
            wind: Vec3::ZERO,
            gusts: 0.0,
            stabilise: true,
            hold_altitude: true,
        }
    }

    fn run(now: &Conditions) -> Preview {
        let preview = swarm::preview(&Build::example(), now).unwrap().drones.remove(0);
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

    #[test]
    fn camera_navigation_finishes_the_route_under_gps_jamming() {
        for area in [None, Some((Vec2::new(30.0, -40.0), 15.0))] {
            let flown = run(&conditions(Signals { jam_gps: true, camera_nav: true, area, ..Default::default() }));
            assert_eq!(flown.outcome, "Route flown");
            assert_eq!(flown.reached, 3);
            assert!(flown.from_home < 8.0, "{}", flown.from_home); // it drifts, but not far
        }
    }

    #[test]
    fn the_camera_check_catches_a_slow_pull_and_the_route_is_still_flown() {
        for spoof_speed in [0.5, 1.0, 5.0, 200.0] {
            let signals = Signals { spoof: true, spoof_speed, cross_check: true, camera_nav: true, ..Default::default() };
            let flown = run(&conditions(signals));
            assert_eq!(flown.outcome, "Route flown", "{spoof_speed}");
            assert!(flown.from_home < 8.0, "{spoof_speed}: {}", flown.from_home);
        }
    }

    #[test]
    fn a_pull_slower_than_the_camera_errors_is_not_noticed() {
        let caught = |spoof_speed| {
            let signals = Signals { spoof: true, spoof_speed, cross_check: true, ..Default::default() };
            let mut gps = Position::default();
            for _ in 0..(60.0 / 0.01) as u32 {
                gps.update(Vec2::ZERO, Vec2::ZERO, &signals, None, 0.01);
            }
            gps.distrusted
        };
        assert!(caught(0.5));
        assert!(!caught(0.1));
    }

    #[test]
    fn the_camera_check_stays_quiet_without_an_attack_even_at_full_speed() {
        let mut now = conditions(Signals { cross_check: true, ..Default::default() });
        (now.mission.speed, now.wind, now.gusts) = (15.0, Vec3::new(5.0, 0.0, 3.0), 2.0);
        assert_eq!(run(&now).outcome, "Route flown"); // a false alarm would cut it short
    }

    #[test]
    fn frequency_hopping_shrinks_where_the_radio_is_drowned() {
        let area = Some((Vec2::new(0.0, -25.0), 10.0));
        let signals = Signals { jam_radio: true, hop_radio: true, area, ..Default::default() };
        assert!(!signals.deaf(Vec2::new(0.0, -18.0)));
        assert!(signals.deaf(Vec2::new(0.0, -24.0)));
    }
}
