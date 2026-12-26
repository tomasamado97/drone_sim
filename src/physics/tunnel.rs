//! What goes into the fluid grid: which cells are solid and where the rotors push.
//!
//! The solver works in "lattice units": cell size = 1, time step = 1, air density = 1.

use std::f32::consts::PI;

use bevy::math::{Quat, UVec3, Vec3};

use super::drone::*;
use super::parts::*;
use super::rotor::{AIR_DENSITY, hover_coefficients, induced_velocity};

pub const AIR_VISCOSITY: f32 = 1.5e-5; // m^2/s
/// The fastest air we expect is scaled to this many cells per step. Higher is faster but unstable.
pub const LATTICE_SPEED: f32 = 0.12;

#[derive(Clone, Copy)]
pub struct Grid {
    pub size: UVec3,
    /// Cell width in metres.
    pub dx: f32,
    /// World position of the grid's lowest corner.
    pub origin: Vec3,
}

impl Grid {
    /// A 1 m cube standing on the ground.
    pub fn standard() -> Self {
        Grid { size: UVec3::splat(128), dx: 1.0 / 128.0, origin: Vec3::new(-0.5, 0.0, -0.5) }
    }

    pub fn cell_count(&self) -> usize {
        (self.size.x * self.size.y * self.size.z) as usize
    }

    pub fn index(&self, x: u32, y: u32, z: u32) -> usize {
        (x + self.size.x * (y + self.size.y * z)) as usize
    }

    /// Time step that makes `max_speed` (m/s) equal `LATTICE_SPEED`.
    pub fn time_step(&self, max_speed: f32) -> f32 {
        LATTICE_SPEED * self.dx / max_speed
    }

    /// Relaxation time for real air. It sits just above 0.5, where the method is fragile,
    /// so it is floored; the turbulence model adds more viscosity where the flow needs it.
    pub fn relaxation_time(&self, dt: f32) -> f32 {
        let viscosity = AIR_VISCOSITY * dt / (self.dx * self.dx);
        (3.0 * viscosity + 0.5).max(0.501)
    }

    /// Calls `f` with the index and world position of every cell centre inside the box.
    fn for_cells_in(&self, low: Vec3, high: Vec3, mut f: impl FnMut(usize, Vec3)) {
        let to_cell = |p: Vec3| ((p - self.origin) / self.dx).floor().max(Vec3::ZERO).as_uvec3();
        let (a, b) = (to_cell(low), to_cell(high).min(self.size - 1));
        for z in a.z..=b.z {
            for y in a.y..=b.y {
                for x in a.x..=b.x {
                    let centre = self.origin + (UVec3::new(x, y, z).as_vec3() + 0.5) * self.dx;
                    f(self.index(x, y, z), centre);
                }
            }
        }
    }
}

/// A solid box, turned by `yaw` about the vertical axis. World coordinates.
pub struct Solid {
    pub centre: Vec3,
    pub size: Vec3,
    pub yaw: f32,
}

/// A rotor seen as a disk that pushes air down: an "actuator disk".
pub struct Disk {
    pub centre: Vec3,
    pub radius: f32,
    /// Newtons.
    pub thrust: f32,
}

/// Height of the prop disks above the frame centre.
const HUB_HEIGHT: f32 = 0.025;

/// The drone's solid parts, with the frame centre at `position`.
pub fn solids(build: &Build, position: Vec3) -> Vec<Solid> {
    let mut list = Vec::new();
    let mut add = |centre: Vec3, size: Vec3, yaw: f32| list.push(Solid { centre: position + centre, size, yaw });
    let Some(frame) = find(FRAMES, &build.frame) else {
        return list;
    };
    add(Vec3::ZERO, PLATE, 0.0);
    for tip in motor_positions(frame) {
        add(tip / 2.0, Vec3::new(tip.length(), ARM_HEIGHT, 0.014), (-tip.z).atan2(tip.x));
        if let Some(motor) = find(MOTORS, &build.motor) {
            add(tip + Vec3::Y * 0.01, Vec3::new(2.0 * motor.radius, 0.02, 2.0 * motor.radius), 0.0);
        }
    }
    if let Some(battery) = find(BATTERIES, &build.battery) {
        add(battery_position(build, battery), Vec3::from_array(battery.size), 0.0);
    }
    if let Some(payload) = find(PAYLOADS, &build.payload) {
        add(payload_position(build, payload), Vec3::from_array(payload.size), 0.0);
    }
    list
}

/// The four prop disks, each carrying `thrust` newtons. Empty without motors and props.
pub fn disks(build: &Build, position: Vec3, thrust: f32) -> Vec<Disk> {
    let (Some(frame), Some(_), Some(prop)) =
        (find(FRAMES, &build.frame), find(MOTORS, &build.motor), find(PROPS, &build.prop))
    else {
        return Vec::new();
    };
    motor_positions(frame)
        .map(|tip| Disk { centre: position + tip + Vec3::Y * HUB_HEIGHT, radius: prop.diameter / 2.0, thrust })
        .into()
}

/// Fastest a blade tip may move, cells per step. Lattice sound travels at 0.58.
const TIP_SPEED: f32 = 0.25;

/// Rotors as separate spinning blades instead of disks ("actuator lines"): each blade
/// pushes the air where it is right now, so it leaves its own trail and tip vortex.
pub struct Spin {
    /// rad/s
    pub speed: f32,
    pub blades: u32,
    /// Newtons per rotor.
    pub thrust: f32,
    /// Torque needed for each newton of thrust, m.
    pub torque_per_thrust: f32,
    pub radius: f32,
}

/// `None` without motors and props.
pub fn spin(build: &Build, thrust: f32) -> Option<Spin> {
    let prop = find(PROPS, &build.prop)?;
    find(MOTORS, &build.motor)?;
    let hover = hover_coefficients(prop);
    Some(Spin {
        speed: (thrust / hover.kt).sqrt(),
        blades: prop.blades,
        thrust,
        torque_per_thrust: hover.kq / hover.kt,
        radius: prop.diameter / 2.0,
    })
}

/// What the shader needs, in lattice units.
pub struct LatticeSpin {
    /// Radians per step.
    pub turn: f32,
    /// Force per cell on the blade line where the blade is loaded most (roughly).
    pub load: f32,
    /// Sideways force for each unit of downward force.
    pub swirl: f32,
}

impl Spin {
    /// The longest time step that keeps the tips slow enough, but no longer than `most`.
    pub fn time_step(&self, grid: &Grid, most: f32) -> f32 {
        most.min(TIP_SPEED * grid.dx / (self.speed * self.radius).max(1e-3))
    }

    pub fn lattice(&self, grid: &Grid, dt: f32) -> LatticeSpin {
        let unit = AIR_DENSITY * grid.dx.powi(4) / (dt * dt);
        LatticeSpin {
            turn: self.speed * dt,
            load: blade_load(self.thrust / unit / self.blades as f32, self.radius / grid.dx),
            swirl: self.torque_per_thrust / self.radius * 16.0 / (3.0 * PI),
        }
    }
}

/// The shader loads a blade as x * sqrt(1 - x^2) along it (x = 0 hub, 1 tip), which falls
/// to nothing at the tip as on a real blade, smeared sideways as exp(-gap^2 / 2.25).
/// This scales it so the whole blade adds up to `force`. Lengths in cells.
pub fn blade_load(force: f32, radius: f32) -> f32 {
    force / (PI * 2.25 * radius / 3.0)
}

/// Marks the cells each rotor's blades can reach: w = -(rotor number + 1).
pub fn mark_rotor_zones(grid: &Grid, cells: &mut [[f32; 4]], disks: &[Disk]) {
    for (n, disk) in disks.iter().enumerate() {
        let reach = disk.radius + 3.0 * grid.dx;
        let low = disk.centre - Vec3::new(reach, 4.0 * grid.dx, reach);
        let high = disk.centre + Vec3::new(reach, 4.0 * grid.dx, reach);
        grid.for_cells_in(low, high, |i, p| {
            let offset = p - disk.centre;
            if offset.x.hypot(offset.z) <= reach && cells[i][3] == 0.0 {
                cells[i][3] = -(n as f32 + 1.0);
            }
        });
    }
}

/// The fastest air to expect: the far wake of a rotor plus the wind.
pub fn expected_speed(disks: &[Disk], wind: f32) -> f32 {
    let wake = disks
        .iter()
        .map(|d| 2.0 * induced_velocity(d.thrust, 2.0 * d.radius))
        .fold(0.0, f32::max);
    (wake + wind).max(3.0)
}

/// One entry per cell: force on the air (x, y, z) in lattice units, and 1.0 in w if solid.
pub fn cells(grid: &Grid, solids: &[Solid], disks: &[Disk], dt: f32, floor: bool) -> Vec<[f32; 4]> {
    let mut cells = vec![[0.0; 4]; grid.cell_count()];
    if floor {
        for z in 0..grid.size.z {
            for x in 0..grid.size.x {
                cells[grid.index(x, 0, z)][3] = 1.0;
            }
        }
    }
    for solid in solids {
        let unturn = Quat::from_rotation_y(-solid.yaw);
        // Parts thinner than a cell are thickened so they do not vanish between cell centres.
        let half = (solid.size / 2.0).max(Vec3::splat(grid.dx / 2.0));
        let reach = Vec3::splat(half.length());
        grid.for_cells_in(solid.centre - reach, solid.centre + reach, |i, p| {
            if (unturn * (p - solid.centre)).abs().cmple(half).all() {
                cells[i][3] = 1.0;
            }
        });
    }
    for disk in disks {
        // Two layers of cells around the disk plane share the thrust equally.
        let reach = Vec3::new(disk.radius, grid.dx, disk.radius);
        let mut inside = Vec::new();
        grid.for_cells_in(disk.centre - reach, disk.centre + reach, |i, p| {
            let offset = p - disk.centre;
            let in_disk = offset.x.hypot(offset.z) <= disk.radius;
            if in_disk && offset.y >= -grid.dx && offset.y < grid.dx && cells[i][3] == 0.0 {
                inside.push(i);
            }
        });
        // Newtons to lattice force: divide by density * dx^4 / dt^2.
        let unit = AIR_DENSITY * grid.dx.powi(4) / (dt * dt);
        let per_cell = disk.thrust / unit / inside.len().max(1) as f32;
        for i in inside {
            cells[i][1] -= per_cell; // the rotor lifts the drone, so it pushes the air down
        }
    }
    cells
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotor_cells_add_up_to_the_thrust() {
        let grid = Grid::standard();
        let position = Vec3::new(0.0, 0.5, 0.0);
        let disks = disks(&Build::example(), position, 1.35);
        assert_eq!(disks.len(), 4);
        let dt = grid.time_step(expected_speed(&disks, 0.0));
        let cells = cells(&grid, &solids(&Build::example(), position), &disks, dt, false);
        let pushed: f32 = cells.iter().map(|c| c[1]).sum();
        let newtons = -pushed * AIR_DENSITY * grid.dx.powi(4) / (dt * dt);
        assert!((newtons - 4.0 * 1.35).abs() < 0.01, "{newtons}");
    }

    #[test]
    fn solid_box_fills_the_right_number_of_cells() {
        let grid = Grid { size: UVec3::splat(20), dx: 1.0, origin: Vec3::ZERO };
        let cube = Solid { centre: Vec3::splat(10.0), size: Vec3::new(4.0, 2.0, 6.0), yaw: 0.0 };
        let count = |cells: Vec<[f32; 4]>| cells.iter().filter(|c| c[3] == 1.0).count();
        assert_eq!(count(cells(&grid, &[cube], &[], 1.0, false)), 4 * 2 * 6);
        assert_eq!(count(cells(&grid, &[], &[], 1.0, true)), 20 * 20);
    }

    #[test]
    fn arms_point_from_the_centre_to_the_motors() {
        let build = Build::example();
        let frame = find(FRAMES, &build.frame).unwrap();
        let arms = solids(&build, Vec3::ZERO);
        for tip in motor_positions(frame) {
            let points_there = arms.iter().any(|s| {
                let end = s.centre + Quat::from_rotation_y(s.yaw) * Vec3::X * s.size.x / 2.0;
                end.distance(tip) < 1e-4
            });
            assert!(points_there, "no arm reaches {tip}");
        }
    }
}
