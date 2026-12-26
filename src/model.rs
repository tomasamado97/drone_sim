//! The 3D model of a build. Looks only: mass and air flow use the simple shapes in `physics`.

use std::f32::consts::{FRAC_PI_2, PI, TAU};

use bevy::{
    asset::RenderAssetUsages,
    mesh::{Indices, PrimitiveTopology, VertexAttributeValues},
    prelude::*,
};

use crate::builder::{CurrentBuild, DISPLAY_HEIGHT};
use crate::physics::drone::*;
use crate::physics::parts::*;

#[derive(Component)]
pub struct DroneModel;

/// One spinning prop. The number is its motor, in `motor_positions` order.
#[derive(Component)]
pub struct Propeller(pub usize);

/// How a surface reflects light.
#[derive(Clone, Copy, PartialEq)]
struct Finish {
    color: [f32; 3],
    metallic: f32,
    roughness: f32,
}

const fn finish(r: f32, g: f32, b: f32, metallic: f32, roughness: f32) -> Finish {
    Finish { color: [r, g, b], metallic, roughness }
}

const CARBON: Finish = finish(0.045, 0.047, 0.055, 0.3, 0.35);
const ALUMINIUM: Finish = finish(0.72, 0.74, 0.78, 0.8, 0.35);
const STEEL: Finish = finish(0.45, 0.46, 0.48, 0.9, 0.25);
const COPPER: Finish = finish(0.85, 0.45, 0.2, 0.7, 0.35);
const BELL: Finish = finish(0.11, 0.12, 0.15, 0.7, 0.3);
const ANODISED_RED: Finish = finish(0.75, 0.04, 0.06, 0.6, 0.3);
const RUBBER: Finish = finish(0.015, 0.015, 0.015, 0.0, 0.9);
const PCB: Finish = finish(0.02, 0.22, 0.1, 0.1, 0.5);
const CHIP: Finish = finish(0.02, 0.02, 0.025, 0.2, 0.4);
const GOLD: Finish = finish(0.9, 0.68, 0.2, 0.9, 0.3);
const WIRE_RED: Finish = finish(0.65, 0.02, 0.02, 0.0, 0.5);
const PLASTIC_YELLOW: Finish = finish(0.95, 0.7, 0.02, 0.0, 0.45);
const PLASTIC_GREY: Finish = finish(0.55, 0.57, 0.6, 0.0, 0.5);
const PACK: Finish = finish(0.07, 0.08, 0.2, 0.1, 0.4);
const LENS: Finish = finish(0.03, 0.05, 0.12, 0.9, 0.05);
const FRONT_PROP: Finish = finish(0.95, 0.28, 0.03, 0.0, 0.35);
const REAR_PROP: Finish = finish(0.05, 0.55, 0.65, 0.0, 0.35);

/// Collects meshes, sharing one material between pieces with the same finish.
struct Pieces<'a> {
    meshes: &'a mut Assets<Mesh>,
    materials: &'a mut Assets<StandardMaterial>,
    cache: Vec<(Finish, Handle<StandardMaterial>)>,
    list: Vec<(Mesh3d, MeshMaterial3d<StandardMaterial>, Transform)>,
}

impl Pieces<'_> {
    fn add(&mut self, mesh: impl Into<Mesh>, look: Finish, transform: Transform) {
        let material = match self.cache.iter().find(|(f, _)| *f == look) {
            Some((_, handle)) => handle.clone(),
            None => {
                let [r, g, b] = look.color;
                let handle = self.materials.add(StandardMaterial {
                    base_color: Color::srgb(r, g, b),
                    metallic: look.metallic,
                    perceptual_roughness: look.roughness,
                    ..default()
                });
                self.cache.push((look, handle.clone()));
                handle
            }
        };
        self.list.push((Mesh3d(self.meshes.add(mesh)), MeshMaterial3d(material), transform));
    }

    fn block(&mut self, size: Vec3, look: Finish, at: Vec3) {
        self.add(Cuboid::from_size(size), look, Transform::from_translation(at));
    }

    /// Upright cylinder.
    fn rod(&mut self, radius: f32, height: f32, look: Finish, at: Vec3) {
        self.add(Cylinder::new(radius, height), look, Transform::from_translation(at));
    }

    /// Cylinder from one point to another.
    fn wire(&mut self, from: Vec3, to: Vec3, radius: f32, look: Finish) {
        let span = to - from;
        let turn = Quat::from_rotation_arc(Vec3::Y, span.normalize());
        self.add(
            Cylinder::new(radius, span.length()),
            look,
            Transform::from_translation((from + to) / 2.0).with_rotation(turn),
        );
    }

    /// Flat plate cut from a convex outline. Points are (x, z), seen from above.
    fn plate(&mut self, outline: &[Vec2], thickness: f32, look: Finish, transform: Transform) {
        // Extrusion works in the XY plane, so lay it down afterwards.
        let points: Vec<Vec2> = outline.iter().map(|p| Vec2::new(p.x, -p.y)).collect();
        let shape = ConvexPolygon::new(points).expect("plate outlines are convex");
        let mesh = Mesh::from(Extrusion::new(shape, thickness))
            .rotated_by(Quat::from_rotation_x(-FRAC_PI_2));
        self.add(mesh, look, transform);
    }
}

/// One propeller blade pointing along +X, twisted so its angle matches the prop's pitch.
fn blade_mesh(prop: &Prop, clockwise: bool) -> Mesh {
    const STATIONS: usize = 16;
    // Cross-section: (position along chord, which surface). +0.5 is the leading edge.
    const SECTION: [(f32, f32); 8] = [
        (0.5, 0.0), (0.3, 1.0), (0.0, 1.0), (-0.3, 1.0),
        (-0.5, 0.0), (-0.3, -1.0), (0.0, -1.0), (0.3, -1.0),
    ];
    let radius = prop.diameter / 2.0;
    let forward_is = if clockwise { 1.0 } else { -1.0 };
    let mut positions: Vec<[f32; 3]> = Vec::new();
    for i in 0..=STATIONS {
        let x = 0.12 + 0.88 * i as f32 / STATIONS as f32;
        let tip = ((x - 0.88) / 0.12).max(0.0);
        let chord = prop.chord * 2.1 * (x * (1.15 - x)).sqrt() * (1.0 - 0.75 * tip * tip);
        let twist = (prop.pitch / (TAU * x * radius)).atan().min(0.8);
        for (s, side) in SECTION {
            let bulge = 1.0 - (2.0 * s) * (2.0 * s);
            let height = chord * bulge * (0.05 + 0.045 * side); // camber + thickness
            let along = s * chord * twist.cos() - height * twist.sin();
            let up = s * chord * twist.sin() + height * twist.cos();
            positions.push([x * radius, up, forward_is * along]);
        }
    }

    let n = SECTION.len() as u32;
    let mut indices: Vec<u32> = Vec::new();
    for i in 0..STATIONS as u32 {
        for j in 0..n {
            let (a, b) = (i * n + j, i * n + (j + 1) % n);
            indices.extend([a, b, a + n, b, b + n, a + n]);
        }
    }
    let end = STATIONS as u32 * n;
    for j in 1..n - 1 {
        indices.extend([0, j + 1, j, end, end + j, end + j + 1]); // close root and tip
    }
    // Mirroring for the other spin direction turns faces inside out: a negative volume says so.
    let volume: f32 = indices
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(positions[i as usize]));
            a.dot(b.cross(c))
        })
        .sum();
    if volume < 0.0 {
        indices.chunks_mut(3).for_each(|t| t.swap(1, 2));
    }

    // Bevy's own normal calculation rounds triangles this small to zero, so do it here.
    let mut normals = vec![Vec3::ZERO; positions.len()];
    for t in indices.chunks(3) {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(positions[i as usize]));
        let face = (b - a).cross(c - a); // longer for bigger triangles
        t.iter().for_each(|&i| normals[i as usize] += face);
    }
    let normals: Vec<[f32; 3]> = normals.iter().map(|n| n.normalize_or_zero().to_array()).collect();

    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, VertexAttributeValues::Float32x3(positions))
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, VertexAttributeValues::Float32x3(normals))
        .with_inserted_indices(Indices::U32(indices))
}

fn frame_pieces(p: &mut Pieces, frame: &Frame) {
    let (w, l) = (PLATE.x / 2.0, PLATE.z / 2.0);
    let octagon = |w: f32, l: f32| {
        [(-w * 0.5, -l), (w * 0.5, -l), (w, -l * 0.6), (w, l * 0.6), (w * 0.5, l), (-w * 0.5, l), (-w, l * 0.6), (-w, -l * 0.6)]
            .map(|(x, z)| Vec2::new(x, z))
    };
    p.plate(&octagon(w, l), 0.0025, CARBON, Transform::from_xyz(0.0, -PLATE.y / 2.0, 0.0));
    p.plate(&octagon(w * 0.75, l), 0.002, CARBON, Transform::from_xyz(0.0, PLATE.y / 2.0, 0.0));
    for (x, z) in [(-1.0, -0.8), (1.0, -0.8), (-1.0, 0.0), (1.0, 0.0), (-1.0, 0.8), (1.0, 0.8)] {
        let at = Vec3::new(x * w * 0.6, 0.0, z * l);
        let look = if z < 0.0 { ANODISED_RED } else { ALUMINIUM };
        p.rod(0.0022, PLATE.y, look, at);
        p.rod(0.0018, 0.0015, STEEL, at + Vec3::Y * (PLATE.y / 2.0 + 0.0015));
    }
    for tip in motor_positions(frame) {
        let outward = Quat::from_rotation_arc(Vec3::X, tip.normalize());
        let arm = [(0.0, -0.009), (tip.length(), -0.0055), (tip.length(), 0.0055), (0.0, 0.009)]
            .map(|(x, z)| Vec2::new(x, z));
        let low = -PLATE.y / 2.0 + 0.0035;
        p.plate(&arm, 0.0045, CARBON, Transform::from_xyz(0.0, low, 0.0).with_rotation(outward));
        p.rod(0.012, 0.0045, CARBON, tip + Vec3::Y * low);
        // Soft printed guard under the arm tip; red at the front.
        let look = if tip.z < 0.0 { ANODISED_RED } else { RUBBER };
        p.rod(0.0095, 0.008, look, tip + Vec3::Y * (low - 0.006));
    }
}

/// Outrunner motor: fixed copper windings inside a spinning bell.
fn motor_pieces(p: &mut Pieces, motor: &Motor, tip: Vec3) {
    let r = motor.radius;
    let at = |y: f32| tip + Vec3::Y * y;
    p.rod(r * 0.9, 0.003, ALUMINIUM, at(0.001)); // mount base
    p.rod(r * 0.45, 0.012, STEEL, at(0.008)); // stator core
    for i in 0..12 {
        let turn = Quat::from_rotation_y(i as f32 * TAU / 12.0);
        p.add(
            Capsule3d::new(r * 0.11, 0.006),
            COPPER,
            Transform::from_translation(at(0.0085) + turn * Vec3::X * r * 0.64),
        );
    }
    for i in 0..6 {
        let turn = Quat::from_rotation_y(i as f32 * TAU / 6.0);
        p.add(
            Cuboid::new(r * 0.12, 0.011, r * 0.42),
            BELL,
            Transform::from_translation(at(0.009) + turn * Vec3::X * r * 0.94).with_rotation(turn),
        );
    }
    p.add(Torus::new(r * 0.86, r), BELL, Transform::from_translation(at(0.0045)));
    p.rod(r, 0.004, BELL, at(0.016));
    p.add(Torus::new(r * 0.68, r * 0.86), ANODISED_RED, Transform::from_translation(at(0.018)));
    p.rod(0.0024, 0.014, STEEL, at(0.022)); // shaft
}

/// Height of the prop above the arm tip.
const PROP_HEIGHT: f32 = 0.022;

fn prop_pieces(p: &mut Pieces, prop: &Prop, tip: Vec3, clockwise: bool) {
    let hub = tip + Vec3::Y * PROP_HEIGHT;
    let look = if tip.z < 0.0 { FRONT_PROP } else { REAR_PROP };
    let blade = blade_mesh(prop, clockwise);
    for i in 0..prop.blades {
        let turn = Quat::from_rotation_y(0.4 + i as f32 * TAU / prop.blades as f32);
        p.add(blade.clone(), look, Transform::from_translation(hub).with_rotation(turn));
    }
    p.rod(prop.diameter * 0.065, 0.006, look, hub);
    p.add(
        Cylinder::new(0.0042, 0.004).mesh().resolution(6), // hex lock nut
        STEEL,
        Transform::from_translation(hub + Vec3::Y * 0.005),
    );
}

/// ESC on one arm, with its three motor wires when a motor is fitted.
fn esc_pieces(p: &mut Pieces, tip: Vec3, motor: Option<&Motor>) {
    let outward = Quat::from_rotation_arc(Vec3::X, tip.normalize());
    let local = |x: f32, y: f32, z: f32| tip * 0.5 + outward * Vec3::new(x, 0.0, z) + Vec3::Y * y;
    let mut chip = |size: Vec3, look: Finish, x: f32, y: f32, z: f32| {
        p.add(Cuboid::from_size(size), look, Transform::from_translation(local(x, y, z)).with_rotation(outward));
    };
    chip(Vec3::new(0.027, 0.0015, 0.014), PCB, 0.0, 0.0, 0.0);
    for x in [-0.007, 0.002] {
        for z in [-0.0035, 0.0035] {
            chip(Vec3::new(0.0055, 0.0016, 0.005), CHIP, x, 0.0016, z);
        }
    }
    chip(Vec3::new(0.0035, 0.002, 0.006), GOLD, 0.0105, 0.0016, 0.0);
    if let Some(motor) = motor {
        for z in [-0.0028, 0.0, 0.0028] {
            let end = tip - tip.normalize() * motor.radius * 0.8 + outward * Vec3::Z * z;
            p.wire(local(0.012, 0.002, z), end, 0.0009, RUBBER);
        }
    }
    p.wire(local(-0.013, 0.001, 0.002), Vec3::new(0.0, -0.001, 0.0), 0.001, WIRE_RED);
    p.wire(local(-0.013, 0.001, -0.002), Vec3::new(0.0, -0.001, 0.0), 0.001, RUBBER);
}

fn flight_controller_pieces(p: &mut Pieces) {
    p.block(Vec3::new(0.03, 0.0016, 0.03), PCB, Vec3::Y * 0.001);
    p.add(
        Cuboid::new(0.009, 0.0018, 0.009), // processor
        CHIP,
        Transform::from_xyz(0.0, 0.0028, 0.0).with_rotation(Quat::from_rotation_y(PI / 4.0)),
    );
    p.block(Vec3::new(0.0035, 0.0016, 0.0035), CHIP, Vec3::new(0.008, 0.0028, -0.007)); // gyro
    p.block(Vec3::new(0.0035, 0.003, 0.008), ALUMINIUM, Vec3::new(-0.0145, 0.0035, 0.0)); // USB
    for i in 0..6 {
        p.block(Vec3::new(0.002, 0.0006, 0.0014), GOLD, Vec3::new(-0.008 + i as f32 * 0.0032, 0.0021, 0.0135));
    }
    for (x, z) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        p.rod(0.0028, 0.005, RUBBER, Vec3::new(x * 0.0125, 0.0, z * 0.0125));
    }
}

fn battery_pieces(p: &mut Pieces, battery: &Battery, at: Vec3, underneath: bool) {
    let size = Vec3::from_array(battery.size);
    p.block(size * Vec3::new(1.0, 1.0, 0.94), PACK, at);
    for end in [-0.485, 0.485] {
        p.block(size * Vec3::new(0.92, 0.92, 0.03), RUBBER, at + Vec3::Z * size.z * end);
    }
    p.block(size * Vec3::new(1.02, 1.02, 0.32), PLASTIC_YELLOW, at - Vec3::Z * size.z * 0.2); // label
    p.block(size * Vec3::new(1.06, 1.06, 0.16), RUBBER, at + Vec3::Z * size.z * 0.18); // strap
    // Power leads from the back end down to an XT60 plug.
    let back = at + Vec3::Z * size.z * 0.5;
    let towards_frame = if underneath { 1.0 } else { -1.0 };
    let plug = back + Vec3::new(0.0, towards_frame * size.y * 0.45, 0.022);
    for (x, look) in [(-0.004, WIRE_RED), (0.004, RUBBER)] {
        p.wire(back + Vec3::X * x, plug + Vec3::X * x, 0.0022, look);
    }
    p.block(Vec3::new(0.016, 0.008, 0.012), PLASTIC_YELLOW, plug + Vec3::Z * 0.004);
}

fn payload_pieces(p: &mut Pieces, payload: &Payload, at: Vec3) {
    let size = Vec3::from_array(payload.size);
    let front = -size.z / 2.0;
    if payload.name == "Action camera" {
        p.block(size, CHIP, at);
        let face = Quat::from_rotation_x(FRAC_PI_2);
        for (radius, depth, out, look) in [
            (0.015, 0.006, 0.003, BELL),
            (0.012, 0.004, 0.0065, ANODISED_RED),
            (0.0095, 0.004, 0.0075, LENS),
        ] {
            let lens_at = at + Vec3::new(size.x * 0.18, 0.0, front - out);
            p.add(Cylinder::new(radius, depth), look, Transform::from_translation(lens_at).with_rotation(face));
        }
        p.block(Vec3::new(0.018, 0.02, 0.001), LENS, at + Vec3::new(-size.x * 0.27, 0.0, front - 0.0005));
        p.rod(0.0045, 0.002, ALUMINIUM, at + Vec3::new(-size.x * 0.25, size.y / 2.0, 0.0));
    } else {
        p.block(size, PLASTIC_GREY, at);
        p.add(Sphere::new(0.018), LENS, Transform::from_translation(at - Vec3::Y * size.y / 2.0));
        for i in 0..4 {
            p.block(Vec3::new(0.001, size.y * 0.6, 0.006), CHIP, at + Vec3::new(size.x / 2.0, 0.0, -0.018 + i as f32 * 0.012));
        }
        p.wire(at + Vec3::new(0.03, size.y / 2.0, 0.03), at + Vec3::new(0.055, size.y / 2.0, 0.05), 0.0015, RUBBER);
    }
}

/// Throws the old model away and spawns a new one.
pub fn rebuild_model(
    mut commands: Commands,
    build: Res<CurrentBuild>,
    old: Query<Entity, With<DroneModel>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    for entity in &old {
        commands.entity(entity).despawn();
    }
    let build = &build.0;
    let Some(frame) = find(FRAMES, &build.frame) else {
        return;
    };
    let mut p = Pieces { meshes: &mut meshes, materials: &mut materials, cache: Vec::new(), list: Vec::new() };

    frame_pieces(&mut p, frame);
    let motor = find(MOTORS, &build.motor);
    let mut propellers = Vec::new();
    for (i, (tip, clockwise)) in motor_positions(frame).into_iter().zip(CLOCKWISE).enumerate() {
        if find(ESCS, &build.esc).is_some() {
            esc_pieces(&mut p, tip, motor);
        }
        if let Some(motor) = motor {
            motor_pieces(&mut p, motor, tip);
            // Props mount on motors.
            if let Some(prop) = find(PROPS, &build.prop) {
                // Keep each prop's pieces apart, around its own hub, so it can spin.
                let first = p.list.len();
                prop_pieces(&mut p, prop, tip, clockwise);
                let hub = tip + Vec3::Y * PROP_HEIGHT;
                let mut pieces = p.list.split_off(first);
                pieces.iter_mut().for_each(|(_, _, at)| at.translation -= hub);
                propellers.push((i, hub, pieces));
            }
        }
    }
    if find(FLIGHT_CONTROLLERS, &build.flight_controller).is_some() {
        flight_controller_pieces(&mut p);
    }
    if let Some(battery) = find(BATTERIES, &build.battery) {
        battery_pieces(&mut p, battery, battery_position(build, battery), build.battery_underneath);
    }
    if let Some(payload) = find(PAYLOADS, &build.payload) {
        payload_pieces(&mut p, payload, payload_position(build, payload));
    }

    let pieces = p.list;
    commands
        .spawn((DroneModel, Transform::from_xyz(0.0, DISPLAY_HEIGHT, 0.0), Visibility::default()))
        .with_children(|parent| {
            for bundle in pieces {
                parent.spawn(bundle);
            }
            for (i, hub, blades) in propellers {
                parent
                    .spawn((Propeller(i), Transform::from_translation(hub), Visibility::default()))
                    .with_children(|prop| {
                        for bundle in blades {
                            prop.spawn(bundle);
                        }
                    });
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blade_tops_face_up_for_both_spin_directions() {
        for clockwise in [true, false] {
            let mesh = blade_mesh(&PROPS[1], clockwise);
            let normals = mesh.attribute(Mesh::ATTRIBUTE_NORMAL).unwrap().as_float3().unwrap();
            // Vertex 2 of each ring is the middle of the upper surface.
            assert!(normals[8 * 8 + 2][1] > 0.5, "{:?}", normals[8 * 8 + 2]);
        }
    }
}
