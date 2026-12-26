//! Wind tunnel mode: the drone held still in a 1 m box of simulated air.
//!
//! Main world: controls, what goes in the grid, and the things drawn on screen.
//! Render world: owns the GPU solver and runs it once per frame.

pub mod solver;

use std::sync::Arc;

use bevy::{
    asset::RenderAssetUsages,
    camera::visibility::NoFrustumCulling,
    core_pipeline::schedule::camera_driver,
    light::NotShadowCaster,
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
    reflect::TypePath,
    render::{
        Render, RenderApp, RenderSystems,
        extract_resource::{ExtractResource, ExtractResourcePlugin},
        render_asset::RenderAssets,
        render_resource::{
            AsBindGroup, BindGroup, ShaderType, TextureFormat, TextureUsages,
        },
        renderer::{RenderContext, RenderDevice, RenderGraph, RenderQueue},
        storage::{GpuShaderBuffer, ShaderBuffer},
        texture::GpuImage,
    },
    shader::ShaderRef,
};
use bevy_egui::egui;

use crate::Mode;
use crate::builder::{CurrentBuild, DISPLAY_HEIGHT};
use crate::model::{DroneModel, Propeller};
use crate::physics::drone::{Build, CLOCKWISE, GRAVITY, analyse};
use crate::physics::tunnel::*;
use solver::{PARTICLES, Params, Solver};

#[derive(Resource, Clone, PartialEq)]
pub struct Settings {
    /// m/s
    pub wind: f32,
    /// Degrees. 0 is a headwind.
    pub heading: f32,
    /// Rotor thrust as a multiple of what hovering needs.
    pub thrust: f32,
    /// Frame centre above the ground, metres.
    pub height: f32,
    pub ground: bool,
    pub show_slice: bool,
    pub show_smoke: bool,
    /// 0 side, 1 top, 2 front.
    pub slice_axis: u32,
    /// 0 to 1 across the box.
    pub slice_position: f32,
    /// What the slice shows: 0 speed, 1 pressure, 2 swirl.
    pub view: u32,
    /// Spinning blades instead of disks.
    pub blades: bool,
    pub steps_per_frame: u32,
    pub paused: bool,
    pub restarts: u32,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            wind: 0.0,
            heading: 0.0,
            thrust: 1.0,
            height: 0.65,
            ground: true,
            show_slice: true,
            show_smoke: true,
            slice_axis: 2,
            slice_position: 0.58, // through two of the rotors
            view: 0,
            blades: false,
            steps_per_frame: 4,
            paused: false,
            restarts: 0,
        }
    }
}

/// Numbers shown in the panel.
#[derive(Resource, Default)]
pub struct Info {
    time_step: f32,
    max_speed: f32,
    simulated: f32,
    frame_time: f32,
    rotors: bool,
    /// Steps since the air was restarted.
    steps: u32,
    /// Blade turn per step in radians. Zero with disks.
    turn: f32,
}

/// Everything the render world needs, copied over every frame.
#[derive(Resource, Clone, ExtractResource, Default)]
#[extract_app(RenderApp)]
struct Frame {
    active: bool,
    /// Changes when `cells` does, which also restarts the flow.
    version: u32,
    cells: Arc<Vec<[f32; 4]>>,
    params: Params,
    steps: u32,
    slice: Handle<Image>,
    particles: Handle<ShaderBuffer>,
}

#[derive(Component)]
struct Slice([Handle<Mesh>; 3]);

#[derive(Component)]
struct Smoke;

#[derive(ShaderType, Clone, Copy, Debug, Default)]
struct SmokeView {
    clip_from_world: Mat4,
    right: Vec4,
    up: Vec4,
    grid: Vec4,
    colour_scale: Vec4,
}

#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
struct SmokeMaterial {
    #[uniform(0)]
    view: SmokeView,
    #[storage(1, read_only)]
    particles: Handle<ShaderBuffer>,
}

impl Material for SmokeMaterial {
    fn vertex_shader() -> ShaderRef {
        "shaders/smoke.wgsl".into()
    }
    fn fragment_shader() -> ShaderRef {
        "shaders/smoke.wgsl".into()
    }
    fn alpha_mode(&self) -> AlphaMode {
        AlphaMode::Blend
    }
}

pub struct TunnelPlugin;

impl Plugin for TunnelPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((MaterialPlugin::<SmokeMaterial>::default(), ExtractResourcePlugin::<Frame>::default()))
            .init_resource::<Settings>()
            .init_resource::<Info>()
            .init_resource::<Frame>()
            .add_systems(Startup, setup)
            .add_systems(Update, (fill_grid, advance, place_things, draw_box).chain());
        app.sub_app_mut(RenderApp)
            .add_systems(Render, prepare.in_set(RenderSystems::PrepareBindGroups))
            .add_systems(RenderGraph, simulate.before(camera_driver));
    }
}

/// Flat mesh from corners, each with a texture coordinate.
fn quad(corners: [Vec3; 4]) -> Mesh {
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, corners.to_vec())
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 1.0, 0.0]; 4])
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
        .with_inserted_indices(Indices::U32(vec![0, 1, 2, 0, 2, 3]))
}

fn setup(
    mut commands: Commands,
    mut frame: ResMut<Frame>,
    mut images: ResMut<Assets<Image>>,
    mut buffers: ResMut<Assets<ShaderBuffer>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut smoke: ResMut<Assets<SmokeMaterial>>,
) {
    let grid = Grid::standard();
    let mut image = Image::new_target_texture(grid.size.x, grid.size.y, TextureFormat::Rgba8Unorm, None);
    image.asset_usage = RenderAssetUsages::RENDER_WORLD;
    image.texture_descriptor.usage =
        TextureUsages::COPY_DST | TextureUsages::STORAGE_BINDING | TextureUsages::TEXTURE_BINDING;
    frame.slice = images.add(image);
    frame.particles = buffers.add(ShaderBuffer::with_size(PARTICLES as u64 * 16, RenderAssetUsages::RENDER_WORLD));

    // One square per slice direction, each one metre across.
    let square = |a: Vec3, b: Vec3| quad([Vec3::ZERO, a, a + b, b]);
    let sides = [
        meshes.add(square(Vec3::Z, Vec3::Y)),
        meshes.add(square(Vec3::X, Vec3::Z)),
        meshes.add(square(Vec3::X, Vec3::Y)),
    ];
    let material = materials.add(StandardMaterial {
        base_color_texture: Some(frame.slice.clone()),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        cull_mode: None,
        ..default()
    });
    commands.spawn((
        Mesh3d(sides[2].clone()),
        Slice(sides),
        MeshMaterial3d(material),
        Transform::default(),
        Visibility::Hidden,
        NotShadowCaster,
    ));

    let mut data = Vec::new();
    let mut indices = Vec::new();
    for i in 0..PARTICLES {
        for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            data.push([i as f32, x, y]);
        }
        indices.extend([0, 1, 2, 0, 2, 3].map(|corner| i * 4 + corner));
    }
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, data)
        .with_inserted_indices(Indices::U32(indices));
    commands.spawn((
        Smoke,
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(smoke.add(SmokeMaterial { view: default(), particles: frame.particles.clone() })),
        Transform::default(),
        Visibility::Hidden,
        NotShadowCaster,
        NoFrustumCulling, // the mesh's "positions" are not positions
    ));
}

fn drone_position(settings: &Settings) -> Vec3 {
    Vec3::Y * settings.height
}

/// Rebuilds the grid contents when the drone or the conditions change.
#[allow(clippy::type_complexity)]
fn fill_grid(
    mode: Res<State<Mode>>,
    build: Res<CurrentBuild>,
    settings: Res<Settings>,
    mut frame: ResMut<Frame>,
    mut info: ResMut<Info>,
    mut previous: Local<Option<(Build, [f32; 4], [bool; 2], u32)>>,
) {
    if *mode.get() != Mode::Tunnel {
        return;
    }
    let s = &*settings;
    let key = (build.0.clone(), [s.wind, s.heading, s.thrust, s.height], [s.ground, s.blades], s.restarts);
    if previous.as_ref() == Some(&key) {
        return;
    }
    *previous = Some(key);

    let grid = Grid::standard();
    let position = drone_position(s);
    // Analysed here rather than read from `CurrentReport`, which may not have caught up yet.
    let report = analyse(&build.0);
    let mut thrust = s.thrust * report.mass * GRAVITY / 4.0;
    if let Some(performance) = &report.performance {
        thrust = thrust.min(performance.max_thrust / 4.0);
    }
    let disks = disks(&build.0, position, thrust);
    let max_speed = expected_speed(&disks, s.wind);
    let spin = if s.blades { spin(&build.0, thrust) } else { None };
    let mut dt = grid.time_step(max_speed);
    if let Some(spin) = &spin {
        dt = spin.time_step(&grid, dt);
    }
    let wind = Quat::from_rotation_y(s.heading.to_radians()) * Vec3::Z * s.wind * dt / grid.dx;

    // With blades the disks push nothing: the shader does, where each blade is.
    let pushing = if spin.is_some() { &[] } else { &disks[..] };
    let mut filled = cells(&grid, &solids(&build.0, position), pushing, dt, s.ground);
    if spin.is_some() {
        mark_rotor_zones(&grid, &mut filled, &disks);
    }
    frame.cells = Arc::new(filled);
    frame.version += 1;
    let mut rotors = [Vec4::ZERO; 4];
    for (slot, disk) in rotors.iter_mut().zip(&disks) {
        *slot = ((disk.centre - grid.origin) / grid.dx).extend(disk.radius / grid.dx);
    }
    frame.params = Params {
        size: grid.size,
        wind,
        tau: grid.relaxation_time(dt),
        floor_solid: s.ground as u32,
        colour_scale: max_speed * dt / grid.dx,
        rotor_count: disks.len() as u32,
        rotors,
        ..Params::default()
    };
    let mut turn = 0.0;
    if let Some(spin) = &spin {
        let lattice = spin.lattice(&grid, dt);
        frame.params.spin = Vec4::from_array(CLOCKWISE.map(|cw| if cw { 1.0 } else { -1.0 }));
        frame.params.blades = spin.blades;
        frame.params.turn = lattice.turn;
        frame.params.load = lattice.load;
        frame.params.swirl = lattice.swirl;
        turn = lattice.turn;
    }
    *info = Info { time_step: dt, max_speed, simulated: 0.0, rotors: !disks.is_empty(), steps: 0, turn, ..*info };
}

/// Per-frame choices: how far to step and what to show.
fn advance(
    mode: Res<State<Mode>>,
    settings: Res<Settings>,
    time: Res<Time>,
    mut frame: ResMut<Frame>,
    mut info: ResMut<Info>,
) {
    frame.active = *mode.get() == Mode::Tunnel;
    if !frame.active {
        return;
    }
    frame.steps = if settings.paused { 0 } else { settings.steps_per_frame };
    let grid = Grid::standard();
    frame.params.advance = frame.steps as f32;
    frame.params.seed = frame.params.seed.wrapping_add(1);
    frame.params.slice_axis = settings.slice_axis;
    frame.params.slice_pos = (settings.slice_position * (grid.size.x - 1) as f32).round() as u32;
    frame.params.view_mode = settings.view;
    frame.params.clock = info.steps;
    info.steps = info.steps.wrapping_add(frame.steps);
    info.simulated += frame.steps as f32 * info.time_step;
    info.frame_time += (time.delta_secs() - info.frame_time) * 0.05;
}

#[allow(clippy::type_complexity, clippy::too_many_arguments)]
fn place_things(
    mode: Res<State<Mode>>,
    settings: Res<Settings>,
    camera: Single<(&Transform, &Projection), With<Camera3d>>,
    mut drone: Query<&mut Transform, (With<DroneModel>, Without<Camera3d>)>,
    slice: Single<(&Slice, &mut Mesh3d, &mut Transform, &mut Visibility), (Without<DroneModel>, Without<Camera3d>)>,
    smoke: Single<(&MeshMaterial3d<SmokeMaterial>, &mut Visibility), (With<Smoke>, Without<Slice>)>,
    mut materials: ResMut<Assets<SmokeMaterial>>,
    info: Res<Info>,
    mut props: Query<(&Propeller, &mut Transform), (Without<DroneModel>, Without<Camera3d>, Without<Slice>)>,
) {
    let active = *mode.get() == Mode::Tunnel;
    // In flight the drone is posed by the physics; otherwise it is held still and level.
    if *mode.get() != Mode::Fly {
        let height = if active { settings.height } else { DISPLAY_HEIGHT };
        for mut transform in &mut drone {
            *transform = Transform::from_xyz(0.0, height, 0.0);
        }
    }
    if active && info.turn > 0.0 {
        // Turn the drawn blades to where the solver has them.
        let angle = info.steps as f32 * info.turn;
        for (prop, mut transform) in &mut props {
            let direction = if CLOCKWISE[prop.0] { -1.0 } else { 1.0 };
            transform.rotation = Quat::from_rotation_y(direction * angle);
        }
    }
    let show = |on: bool| if on { Visibility::Visible } else { Visibility::Hidden };

    let grid = Grid::standard();
    let (meshes, mut mesh, mut transform, mut visibility) = slice.into_inner();
    *visibility = show(active && settings.show_slice);
    let axis = settings.slice_axis as usize;
    mesh.0 = meshes.0[axis].clone();
    let cell = (settings.slice_position * (grid.size.x - 1) as f32).round();
    let across = [Vec3::X, Vec3::Y, Vec3::Z][axis];
    transform.translation = grid.origin + across * (cell + 0.5) * grid.dx;

    let (material, mut visibility) = smoke.into_inner();
    *visibility = show(active && settings.show_smoke);
    if active && let Some(mut material) = materials.get_mut(&material.0) {
        let (camera, projection) = *camera;
        let size = 0.0022; // metres
        material.view = SmokeView {
            clip_from_world: projection.get_clip_from_view() * camera.to_matrix().inverse(),
            right: (camera.right() * size).extend(0.0),
            up: (camera.up() * size).extend(0.0),
            grid: grid.origin.extend(grid.dx),
            colour_scale: Vec4::splat(info.max_speed * info.time_step / grid.dx),
        };
    }
}

/// Wireframe of the simulated volume.
fn draw_box(mode: Res<State<Mode>>, mut gizmos: Gizmos) {
    if *mode.get() == Mode::Tunnel {
        let grid = Grid::standard();
        let size = grid.size.as_vec3() * grid.dx;
        gizmos.primitive_3d(
            &Cuboid::from_size(size),
            Isometry3d::from_translation(grid.origin + size / 2.0),
            Color::srgb(0.4, 0.7, 0.9),
        );
    }
}

pub fn panel(ui: &mut egui::Ui, settings: &mut Settings, info: &Info) {
    egui::Grid::new("tunnel").num_columns(2).show(ui, |ui| {
        let slider = |ui: &mut egui::Ui, label: &str, value: &mut f32, range, suffix: &str, help: &str| {
            ui.label(label).on_hover_text(help);
            ui.add(egui::Slider::new(value, range).suffix(suffix));
            ui.end_row();
        };
        slider(ui, "Wind", &mut settings.wind, 0.0..=10.0, " m/s", "Changing it restarts the air.");
        slider(ui, "Wind from", &mut settings.heading, 0.0..=360.0, "°", "0 is straight at the nose.");
        slider(ui, "Rotor thrust", &mut settings.thrust, 0.0..=3.0, " × hover", "1 is what floating needs.");
        slider(ui, "Height", &mut settings.height, 0.1..=0.75, " m", "Low heights show ground effect.");
        ui.label("Ground");
        ui.checkbox(&mut settings.ground, "solid floor");
        ui.end_row();

        ui.label("Show");
        ui.horizontal(|ui| {
            ui.checkbox(&mut settings.show_smoke, "smoke");
            ui.checkbox(&mut settings.show_slice, "slice");
        });
        ui.end_row();
        ui.label("Slice view");
        ui.horizontal(|ui| {
            for (axis, name) in [(2, "front"), (0, "side"), (1, "top")] {
                ui.selectable_value(&mut settings.slice_axis, axis, name);
            }
        });
        ui.end_row();
        ui.label("Rotors");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut settings.blades, false, "disks");
            ui.selectable_value(&mut settings.blades, true, "spinning blades")
                .on_hover_text("Each blade pushes the air where it is, leaving tip vortices. Time runs about 2× slower.");
        });
        ui.end_row();
        ui.label("Slice position");
        ui.add(egui::Slider::new(&mut settings.slice_position, 0.0..=1.0).show_value(false));
        ui.end_row();
        ui.label("Slice shows");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut settings.view, 0, "speed");
            ui.selectable_value(&mut settings.view, 1, "pressure");
            ui.selectable_value(&mut settings.view, 2, "swirl");
        });
        ui.end_row();

        ui.label("Speed").on_hover_text("Solver steps per frame. More is faster but lowers the frame rate.");
        ui.add(egui::Slider::new(&mut settings.steps_per_frame, 1..=16).suffix(" steps/frame"));
        ui.end_row();
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut settings.paused, "Pause");
        if ui.button("Restart air").clicked() {
            settings.restarts += 1;
        }
    });
    ui.separator();

    let grid = Grid::standard();
    if settings.view == 1 {
        ui.label("Slice: blue is lower pressure, red is higher.");
    } else if settings.view == 2 {
        ui.label("Slice: how fast the air is turning. Bright spots are vortex cores.");
    } else {
        ui.label(format!("Slice: blue is still, red is {:.0} m/s or more.", info.max_speed));
    }
    if info.frame_time > 0.0 {
        ui.label(format!("{:.0} frames per second", 1.0 / info.frame_time));
        if !settings.paused {
            let slow = info.frame_time / (settings.steps_per_frame as f32 * info.time_step);
            ui.label(format!("Slow motion: {slow:.0}× slower than real"));
        }
    }
    ui.label(format!("Simulated time: {:.0} ms", info.simulated * 1000.0));
    ui.small(format!(
        "Grid {}³, cells {:.1} mm. Shows the shape of the flow, not engineering numbers.",
        grid.size.x,
        grid.dx * 1000.0
    ));
    if !info.rotors {
        ui.label("Fit frame, motors and props in Build to see rotor wash.");
    }
}

// ---- Render world ----

struct GpuTunnel {
    solver: Solver,
    views: BindGroup,
    version: u32,
    needs_reset: bool,
}

#[derive(Resource)]
struct Gpu(GpuTunnel);

fn prepare(
    mut commands: Commands,
    frame: Res<Frame>,
    gpu: Option<ResMut<Gpu>>,
    device: Res<RenderDevice>,
    queue: Res<RenderQueue>,
    images: Res<RenderAssets<GpuImage>>,
    buffers: Res<RenderAssets<GpuShaderBuffer>>,
) {
    if !frame.active {
        return;
    }
    let Some(mut gpu) = gpu else {
        // First visit: a few hundred megabytes of GPU memory, so not allocated at startup.
        let (Some(image), Some(particles)) = (images.get(&frame.slice), buffers.get(&frame.particles)) else {
            return;
        };
        let solver = Solver::new(&device, &queue, Grid::standard().size);
        let views = solver.view_group(&device, &particles.buffer, &image.texture_view);
        commands.insert_resource(Gpu(GpuTunnel { solver, views, version: 0, needs_reset: false }));
        return;
    };
    let gpu = &mut gpu.0;
    if gpu.version != frame.version {
        gpu.solver.set_cells(&queue, &frame.cells);
        gpu.version = frame.version;
        gpu.needs_reset = true;
    }
    gpu.solver.set_params(&device, &queue, frame.params);
}

fn simulate(mut context: RenderContext, frame: Res<Frame>, gpu: Option<ResMut<Gpu>>) {
    let Some(mut gpu) = gpu else {
        return;
    };
    let gpu = &mut gpu.0;
    if !frame.active || gpu.version == 0 {
        return;
    }
    let encoder = context.command_encoder();
    let restarted = std::mem::take(&mut gpu.needs_reset);
    if restarted {
        gpu.solver.reset(encoder);
    }
    // The views show what the last step saw, so take one after a restart even when paused.
    gpu.solver.step(encoder, frame.steps.max(restarted as u32));
    gpu.solver.draw_views(encoder, &gpu.views, Grid::standard().size.x);
}
