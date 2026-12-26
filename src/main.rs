//! Educational drone simulator. Build a quadcopter, watch the air around it, then fly it.

mod builder;
mod chart;
mod energy;
mod fly;
mod mission;
mod model;
mod physics {
    pub mod drone;
    pub mod faults;
    pub mod flight;
    pub mod nav;
    pub mod parts;
    pub mod pid;
    pub mod power;
    pub mod rotor;
    pub mod swarm;
    pub mod tunnel;
}
mod tune;
mod tunnel;

use bevy::{
    input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit},
    light::CascadeShadowConfigBuilder,
    prelude::*,
};
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass, egui, input::EguiWantsInput};
use builder::{CurrentBuild, CurrentReport, Overlay};

/// Which screen the app is on. Bevy keeps exactly one value active at a time.
#[derive(States, Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
enum Mode {
    #[default]
    Build,
    Tunnel,
    Fly,
}

/// Camera position in spherical coordinates around `target`. Angles in radians, distance in metres.
#[derive(Component)]
struct Orbit {
    target: Vec3,
    yaw: f32,
    pitch: f32,
    distance: f32,
}

impl Orbit {
    fn transform(&self) -> Transform {
        // Negative pitch puts the camera above the target.
        let rotation = Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, 0.0);
        Transform::from_translation(self.target + rotation * Vec3::Z * self.distance)
            .with_rotation(rotation)
    }
}

fn main() {
    App::new()
        .add_plugins((DefaultPlugins, EguiPlugin::default(), tunnel::TunnelPlugin, fly::FlyPlugin))
        .init_state::<Mode>()
        .add_systems(Startup, setup)
        .insert_gizmo_config(Overlay, GizmoConfig { depth_bias: -1.0, ..default() })
        .init_resource::<CurrentBuild>()
        .insert_resource(CurrentReport(physics::drone::analyse(&Default::default())))
        .add_systems(Update, (
            aim_camera.run_if(state_changed::<Mode>),
            orbit_camera.after(fly::fly), // follow where the drone is now, not last frame
            draw_grid,
            builder::draw_markers.run_if(in_state(Mode::Build)),
        ))
        .add_systems(
            Update,
            (builder::analyse_build, model::rebuild_model).run_if(resource_changed::<CurrentBuild>),
        )
        .add_systems(EguiPrimaryContextPass, side_panel)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // 1 unit = 1 metre. A small quadcopter is a few tenths of a metre across.
    let orbit = Orbit {
        target: Vec3::Y * builder::DISPLAY_HEIGHT,
        yaw: 0.7,
        pitch: -0.5,
        distance: 0.8,
    };
    commands.spawn((
        Camera3d::default(),
        // A close near plane, so small parts can be inspected.
        Projection::Perspective(PerspectiveProjection { near: 0.01, ..default() }),
        orbit.transform(),
        orbit,
    ));

    commands.spawn((
        DirectionalLight {
            shadow_maps_enabled: true,
            ..default()
        },
        // Sharp shadows at drone scale: the default range is meant for a large game world.
        CascadeShadowConfigBuilder {
            first_cascade_far_bound: 0.8,
            maximum_distance: 30.0,
            ..default()
        }
        .build(),
        Transform::from_xyz(2.0, 4.0, 1.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    // A weaker light from the other side, so shaded faces are not black.
    commands.spawn((
        DirectionalLight { illuminance: 3000.0, ..default() },
        Transform::from_xyz(-3.0, 1.5, -2.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    commands.spawn((
        Ground,
        Visibility::default(),
        Mesh3d(meshes.add(Plane3d::default().mesh().size(240.0, 240.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.18, 0.2, 0.22),
            perceptual_roughness: 1.0,
            reflectance: 0.1,
            ..default()
        })),
    ));
}

#[derive(Component)]
struct Ground;

/// Gizmos are redrawn every frame, so this runs in `Update`, not `Startup`.
fn draw_grid(
    mode: Res<State<Mode>>,
    settings: Res<tunnel::Settings>,
    mut ground: Single<&mut Visibility, With<Ground>>,
    mut gizmos: Gizmos,
) {
    // The tunnel can run without a floor; then none is drawn.
    let floor = *mode.get() != Mode::Tunnel || settings.ground;
    **ground = if floor { Visibility::Inherited } else { Visibility::Hidden };
    if !floor {
        return;
    }
    // Bigger squares to judge distance by when flying.
    let (count, size) = if *mode.get() == Mode::Fly { (120, 2.0) } else { (20, 0.5) };
    gizmos.grid(
        Isometry3d::new(
            Vec3::Y * 0.001, // just above the ground to avoid flicker
            Quat::from_rotation_x(std::f32::consts::FRAC_PI_2),
        ),
        UVec2::splat(count),
        Vec2::splat(size),
        Color::srgb(0.65, 0.68, 0.72),
    );
}

/// Each mode starts from a sensible viewpoint.
fn aim_camera(mode: Res<State<Mode>>, mut orbit: Single<&mut Orbit>) {
    (orbit.yaw, orbit.pitch, orbit.distance) = match mode.get() {
        Mode::Tunnel => (0.35, -0.15, 1.6),
        Mode::Fly => (0.0, -0.25, 1.2), // behind; yaw is measured from the drone's nose
        _ => (0.7, -0.5, 0.8),
    };
}

#[allow(clippy::too_many_arguments)]
fn orbit_camera(
    camera: Single<(&mut Transform, &mut Orbit)>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui_input: Res<EguiWantsInput>,
    mode: Res<State<Mode>>,
    settings: Res<tunnel::Settings>,
    flight: Res<fly::Flight>,
    flying: Res<fly::Settings>,
) {
    let (mut transform, mut orbit) = camera.into_inner();
    let height = if *mode.get() == Mode::Tunnel { settings.height - 0.15 } else { builder::DISPLAY_HEIGHT };
    orbit.target = Vec3::Y * height;
    let drone = flight.view().filter(|_| *mode.get() == Mode::Fly);
    if let Some((position, _)) = drone {
        orbit.target = position;
    }

    // Dragging a slider must not also spin the camera.
    if !egui_input.wants_pointer_input() && buttons.any_pressed([MouseButton::Left, MouseButton::Right]) {
        orbit.yaw -= motion.delta.x * 0.005;
        orbit.pitch = (orbit.pitch - motion.delta.y * 0.005).clamp(-1.5, 0.05);
    }
    // Trackpads report pixels, mouse wheels report lines.
    let lines = match scroll.unit {
        MouseScrollUnit::Line => scroll.delta.y,
        MouseScrollUnit::Pixel => scroll.delta.y / 50.0,
    };
    if !egui_input.wants_pointer_input() {
        orbit.distance = (orbit.distance * (-lines * 0.1).exp()).clamp(0.12, 20.0);
    }

    *transform = match drone {
        Some((position, _)) if flying.pilot_view => {
            Transform::from_translation(fly::PILOT).looking_at(position, Vec3::Y)
        }
        Some((_, heading)) => Orbit { yaw: orbit.yaw + heading, ..*orbit }.transform(),
        None => orbit.transform(),
    };
}

#[allow(clippy::too_many_arguments)]
fn side_panel(
    mut contexts: EguiContexts,
    mode: Res<State<Mode>>,
    mut next_mode: ResMut<NextState<Mode>>,
    mut build: ResMut<CurrentBuild>,
    report: Res<CurrentReport>,
    mut status: Local<String>,
    mut settings: ResMut<tunnel::Settings>,
    info: Res<tunnel::Info>,
    mut flying: ResMut<fly::Settings>,
    mut flight: ResMut<fly::Flight>,
    pads: Query<(&Gamepad, Option<&Name>)>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let height = ctx.viewport_rect().height() - 60.0;
    egui::Window::new("Drone simulator")
        .anchor(egui::Align2::LEFT_TOP, [8.0, 8.0])
        .resizable(false)
        .vscroll(true)
        .default_height(height)
        .max_height(height)
        .show(ctx, |ui| {
            let mut selected = *mode.get();
            ui.horizontal(|ui| {
                ui.selectable_value(&mut selected, Mode::Build, "Build");
                ui.selectable_value(&mut selected, Mode::Tunnel, "Wind tunnel");
                ui.selectable_value(&mut selected, Mode::Fly, "Fly");
            });
            if selected != *mode.get() {
                next_mode.set(selected);
            }
            ui.separator();
            match mode.get() {
                Mode::Build => {
                    // Edit a copy, so Bevy only sees a change when something really changed.
                    let mut edited = CurrentBuild(build.0.clone());
                    builder::panel(ui, &mut edited.0, &report.0, &mut status);
                    build.set_if_neq(edited);
                }
                Mode::Tunnel => {
                    let mut edited = settings.clone();
                    tunnel::panel(ui, &mut edited, &info);
                    settings.set_if_neq(edited);
                }
                Mode::Fly => {
                    let mut edited = flying.clone();
                    let pad = pads.iter().next().map(|(pad, name)| (name.map_or("Gamepad", Name::as_str), pad));
                    if fly::panel(ui, &mut edited, &flight, &report.0.missing, pad) {
                        *flight = fly::Flight::new(&build.0, flying.formation);
                    }
                    flying.set_if_neq(edited);
                }
            }
            ui.separator();
            ui.small("Drag: orbit camera. Scroll: zoom.");
        });
    Ok(())
}
