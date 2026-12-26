//! The GPU side of the fluid solver. No app or ECS in here, so `cargo test` runs the real shader.

use bevy::{
    math::{IVec3, UVec3, Vec3, Vec4},
    render::{
        render_resource::{
            binding_types::{
                sampler, storage_buffer_read_only_sized, storage_buffer_sized, texture_3d,
                texture_storage_2d, texture_storage_3d, uniform_buffer,
            },
            *,
        },
        renderer::{RenderDevice, RenderQueue},
    },
};

const SOLVER_SHADER: &str = concat!(
    include_str!("../../assets/shaders/params.wgsl"),
    include_str!("../../assets/shaders/lbm.wgsl")
);
const VIEW_SHADER: &str = concat!(
    include_str!("../../assets/shaders/params.wgsl"),
    include_str!("../../assets/shaders/views.wgsl")
);
pub const PARTICLES: u32 = 40_000;

/// Mirrors `Params` in the shader; see there for what each field means.
#[derive(ShaderType, Clone, Copy)]
pub struct Params {
    pub size: UVec3,
    pub periodic: u32,
    pub wind: Vec3,
    pub tau: f32,
    pub smagorinsky: f32,
    pub sponge: f32,
    pub floor_solid: u32,
    pub slice_axis: u32,
    pub slice_pos: u32,
    pub view_mode: u32,
    pub colour_scale: f32,
    pub advance: f32,
    pub seed: u32,
    pub rotor_count: u32,
    pub rotors: [Vec4; 4],
    pub spin: Vec4,
    pub turn: f32,
    pub blades: u32,
    pub load: f32,
    pub swirl: f32,
    pub clock: u32,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            size: UVec3::splat(1),
            periodic: 0,
            wind: Vec3::ZERO,
            tau: 0.6,
            smagorinsky: 0.16,
            sponge: 10.0,
            floor_solid: 0,
            slice_axis: 2,
            slice_pos: 0,
            view_mode: 0,
            colour_scale: 0.1,
            advance: 1.0,
            seed: 0,
            rotor_count: 0,
            rotors: [Vec4::ZERO; 4],
            spin: Vec4::ZERO,
            turn: 0.0,
            blades: 0,
            load: 0.0,
            swirl: 0.0,
            clock: 0,
        }
    }
}

struct Pipelines {
    init: ComputePipeline,
    step: ComputePipeline,
    /// Same as `step`, but also saves velocity for the views.
    step_and_record: ComputePipeline,
    /// The same two with spinning blades, and the counter that turns them.
    step_lines: ComputePipeline,
    step_lines_and_record: ComputePipeline,
    tick: ComputePipeline,
    draw_slice: ComputePipeline,
    move_particles: ComputePipeline,
}

pub struct Solver {
    size: UVec3,
    params: UniformBuffer<Params>,
    #[cfg_attr(not(test), expect(dead_code))] // read back by tests only
    f: [Buffer; 2],
    cells: Buffer,
    clock: Buffer,
    /// Whether the rotors are spinning blades.
    lines: bool,
    /// Group `i` reads `f[i]` and writes `f[1 - i]`.
    groups: [BindGroup; 2],
    view_layout: BindGroupLayout,
    velocity: TextureView,
    blend: Sampler,
    pipelines: Pipelines,
    /// Which of the two `f` buffers holds the latest state.
    latest: usize,
}

impl Solver {
    pub fn new(device: &RenderDevice, queue: &RenderQueue, size: UVec3) -> Self {
        let count = (size.x * size.y * size.z) as u64;
        let buffer = |label: &str, bytes: u64, extra: BufferUsages| {
            device.create_buffer(&BufferDescriptor {
                label: Some(label),
                size: bytes,
                usage: BufferUsages::STORAGE | extra,
                mapped_at_creation: false,
            })
        };
        let f = [0, 1].map(|_| buffer("lbm distributions", count * 19 * 4, BufferUsages::COPY_SRC));
        let cells = buffer("lbm cells", count * 16, BufferUsages::COPY_DST);
        let clock = buffer("lbm clock", 4, BufferUsages::COPY_DST);
        let mut params = UniformBuffer::from(Params { size, ..Params::default() });
        params.write_buffer(device, queue);

        // Velocity of every cell, for the slice and smoke.
        let velocity = device
            .create_texture(&TextureDescriptor {
                label: Some("lbm velocity"),
                size: Extent3d { width: size.x, height: size.y, depth_or_array_layers: size.z },
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D3,
                format: TextureFormat::Rgba16Float,
                usage: TextureUsages::STORAGE_BINDING | TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            })
            .create_view(&TextureViewDescriptor::default());
        let blend = device.create_sampler(&SamplerDescriptor {
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            ..Default::default()
        });

        let layout = device.create_bind_group_layout(
            "lbm state",
            &BindGroupLayoutEntries::sequential(
                ShaderStages::COMPUTE,
                (
                    uniform_buffer::<Params>(false),
                    storage_buffer_read_only_sized(false, None),
                    storage_buffer_sized(false, None),
                    storage_buffer_read_only_sized(false, None),
                    texture_storage_3d(TextureFormat::Rgba16Float, StorageTextureAccess::WriteOnly),
                    storage_buffer_sized(false, None),
                ),
            ),
        );
        // A separate layout: the velocity texture cannot be writable and readable at once.
        let view_layout = device.create_bind_group_layout(
            "lbm views",
            &BindGroupLayoutEntries::sequential(
                ShaderStages::COMPUTE,
                (
                    uniform_buffer::<Params>(false),
                    storage_buffer_read_only_sized(false, None),
                    storage_buffer_sized(false, None),
                    texture_storage_2d(TextureFormat::Rgba8Unorm, StorageTextureAccess::WriteOnly),
                    texture_3d(TextureSampleType::Float { filterable: true }),
                    sampler(SamplerBindingType::Filtering),
                ),
            ),
        );
        let groups = [0, 1].map(|read: usize| {
            device.create_bind_group(
                "lbm state",
                &layout,
                &BindGroupEntries::sequential((
                    params.binding().expect("params were written"),
                    f[read].as_entire_binding(),
                    f[1 - read].as_entire_binding(),
                    cells.as_entire_binding(),
                    &velocity,
                    clock.as_entire_binding(),
                )),
            )
        });

        let module = |source: &'static str| {
            device.create_and_validate_shader_module(ShaderModuleDescriptor {
                label: Some("lbm"),
                source: ShaderSource::Wgsl(source.into()),
            })
        };
        let (solver_module, view_module) = (module(SOLVER_SHADER), module(VIEW_SHADER));
        let pipeline = |module: &_, entry: &str, layout: &_, constants: &[(&str, f64)]| {
            let layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
                label: Some(entry),
                bind_group_layouts: &[Some(layout)],
                immediate_size: 0,
            });
            device.create_compute_pipeline(&RawComputePipelineDescriptor {
                label: Some(entry),
                layout: Some(&layout),
                module,
                entry_point: Some(entry),
                compilation_options: PipelineCompilationOptions { constants, ..Default::default() },
                cache: None,
            })
        };
        let pipelines = Pipelines {
            init: pipeline(&solver_module, "init", &layout, &[]),
            step: pipeline(&solver_module, "step", &layout, &[]),
            step_and_record: pipeline(&solver_module, "step", &layout, &[("record", 1.0)]),
            step_lines: pipeline(&solver_module, "step", &layout, &[("lines", 1.0)]),
            step_lines_and_record: pipeline(&solver_module, "step", &layout, &[("lines", 1.0), ("record", 1.0)]),
            tick: pipeline(&solver_module, "tick", &layout, &[]),
            draw_slice: pipeline(&view_module, "draw_slice", &view_layout, &[]),
            move_particles: pipeline(&view_module, "move_particles", &view_layout, &[]),
        };

        Solver { size, params, f, cells, clock, lines: false, groups, view_layout, velocity, blend, pipelines, latest: 0 }
    }

    /// Takes effect for every pass encoded before the next submit.
    pub fn set_params(&mut self, device: &RenderDevice, queue: &RenderQueue, params: Params) {
        self.params.set(Params { size: self.size, ..params });
        self.params.write_buffer(device, queue);
        queue.write_buffer(&self.clock, 0, &params.clock.to_le_bytes());
        self.lines = params.blades > 0;
    }

    /// One `[force.x, force.y, force.z, solid]` per cell.
    pub fn set_cells(&self, queue: &RenderQueue, cells: &[[f32; 4]]) {
        let flags = wall_flags(self.size, cells);
        let bytes: Vec<u8> = cells
            .iter()
            .zip(flags)
            .flat_map(|(c, flags)| {
                let rotor = (-c[3]).max(0.0) as u32; // see `mark_rotor_zones`
                [c[0].to_bits(), c[1].to_bits(), c[2].to_bits(), flags | rotor << 20]
            })
            .flat_map(u32::to_le_bytes)
            .collect();
        queue.write_buffer(&self.cells, 0, &bytes);
    }

    fn dispatch_grid(&self, pass: &mut ComputePass) {
        pass.dispatch_workgroups(self.size.x.div_ceil(64), self.size.y.div_ceil(4), self.size.z);
    }

    /// Restart from still air (or uniform wind).
    pub fn reset(&mut self, encoder: &mut CommandEncoder) {
        let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor::default());
        pass.set_pipeline(&self.pipelines.init);
        // Fill both buffers, so solid cells hold sane values in each.
        for group in &self.groups {
            pass.set_bind_group(0, &**group, &[]);
            self.dispatch_grid(&mut pass);
        }
        self.latest = 0;
    }

    pub fn step(&mut self, encoder: &mut CommandEncoder, steps: u32) {
        let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor::default());
        for i in 0..steps {
            let last = i + 1 == steps;
            let p = &self.pipelines;
            pass.set_bind_group(0, &*self.groups[self.latest], &[]);
            if self.lines {
                pass.set_pipeline(&p.tick);
                pass.dispatch_workgroups(1, 1, 1);
            }
            pass.set_pipeline(match (self.lines, last) {
                (false, false) => &p.step,
                (false, true) => &p.step_and_record,
                (true, false) => &p.step_lines,
                (true, true) => &p.step_lines_and_record,
            });
            self.dispatch_grid(&mut pass);
            self.latest = 1 - self.latest;
        }
    }

    /// Bind group for the slice texture and particle buffer.
    pub fn view_group(&self, device: &RenderDevice, particles: &Buffer, slice: &TextureView) -> BindGroup {
        device.create_bind_group(
            "lbm views",
            &self.view_layout,
            &BindGroupEntries::sequential((
                self.params.binding().expect("params were written"),
                self.cells.as_entire_binding(),
                particles.as_entire_binding(),
                slice,
                &self.velocity,
                &self.blend,
            )),
        )
    }

    pub fn draw_views(&self, encoder: &mut CommandEncoder, views: &BindGroup, slice_size: u32) {
        let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor::default());
        pass.set_bind_group(0, &**views, &[]);
        pass.set_pipeline(&self.pipelines.draw_slice);
        pass.dispatch_workgroups(slice_size.div_ceil(8), slice_size.div_ceil(8), 1);
        pass.set_pipeline(&self.pipelines.move_particles);
        pass.dispatch_workgroups(PARTICLES.div_ceil(64), 1, 1);
    }
}

/// For each cell, which of the cells it pulls from are solid. See `Cell` in the shader.
fn wall_flags(size: UVec3, cells: &[[f32; 4]]) -> Vec<u32> {
    let mut flags = vec![0u32; cells.len()];
    let size = size.as_ivec3();
    // Work outwards from the solid cells: there are far fewer of them than cells.
    for (n, _) in cells.iter().enumerate().filter(|(_, c)| c[3] > 0.5) {
        flags[n] |= 1;
        let n = n as i32;
        let solid = IVec3::new(n % size.x, n / size.x % size.y, n / size.x / size.y);
        for (q, c) in DIRECTIONS.iter().enumerate().skip(1) {
            let p = (solid + IVec3::from_array(*c)).rem_euclid(size);
            flags[(p.x + size.x * (p.y + size.y * p.z)) as usize] |= 1 << q;
        }
    }
    flags
}

/// The 19 directions, in the order the shader numbers them.
const DIRECTIONS: [[i32; 3]; 19] = [
    [0, 0, 0],
    [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1],
    [1, 1, 0], [-1, -1, 0], [1, -1, 0], [-1, 1, 0],
    [1, 0, 1], [-1, 0, -1], [1, 0, -1], [-1, 0, 1],
    [0, 1, 1], [0, -1, -1], [0, 1, -1], [0, -1, 1],
];

#[cfg(test)]
mod tests {
    use bevy::{
        render::{renderer::initialize_renderer, settings::*},
        tasks::block_on,
    };

    use super::*;

    fn gpu() -> (RenderDevice, RenderQueue) {
        let resources = block_on(initialize_renderer(Backends::PRIMARY, None, &WgpuSettings::default()));
        (resources.0, resources.1)
    }

    /// Runs the solver and returns velocity (xyz) and density (w) for every cell.
    fn run(params: Params, size: UVec3, cells: &[[f32; 4]], steps: u32) -> Vec<Vec4> {
        let (device, queue) = gpu();
        let mut solver = Solver::new(&device, &queue, size);
        solver.set_cells(&queue, cells);
        solver.set_params(&device, &queue, params);
        let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor::default());
        solver.reset(&mut encoder);
        queue.submit([encoder.finish()]);
        // Submit in batches so no single command buffer runs for too long.
        let mut left = steps;
        while left > 0 {
            let batch = left.min(200);
            let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor::default());
            solver.step(&mut encoder, batch);
            queue.submit([encoder.finish()]);
            device.poll(PollType::wait_indefinitely()).unwrap();
            left -= batch;
        }

        let source = &solver.f[solver.latest];
        let staging = device.create_buffer(&BufferDescriptor {
            label: None,
            size: source.size(),
            usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor::default());
        encoder.copy_buffer_to_buffer(source, 0, &staging, 0, source.size());
        queue.submit([encoder.finish()]);
        staging.slice(..).map_async(MapMode::Read, |r| r.unwrap());
        device.poll(PollType::wait_indefinitely()).unwrap();
        let data = staging.slice(..).get_mapped_range().unwrap();
        let f: Vec<f32> = data.as_chunks::<4>().0.iter().map(|b| f32::from_le_bytes(*b)).collect();

        let directions = DIRECTIONS.map(|c| IVec3::from_array(c).as_vec3());
        let count = cells.len();
        (0..count)
            .map(|n| {
                if cells[n][3] > 0.5 {
                    return Vec4::ZERO;
                }
                let (mut drho, mut momentum) = (0.0, Vec3::ZERO);
                for (q, c) in directions.iter().enumerate() {
                    drho += f[q * count + n];
                    momentum += *c * f[q * count + n];
                }
                let force = Vec3::new(cells[n][0], cells[n][1], cells[n][2]);
                ((momentum + force / 2.0) / (1.0 + drho)).extend(1.0 + drho)
            })
            .collect()
    }

    fn air(size: UVec3) -> Vec<[f32; 4]> {
        vec![[0.0; 4]; (size.x * size.y * size.z) as usize]
    }

    #[test]
    fn uniform_wind_stays_uniform() {
        let size = UVec3::splat(32);
        let wind = Vec3::new(0.08, 0.0, 0.03);
        let flow = run(Params { wind, tau: 0.51, ..Params::default() }, size, &air(size), 400);
        for cell in flow {
            assert!(cell.truncate().distance(wind) < 1e-4 && (cell.w - 1.0).abs() < 1e-4, "{cell}");
        }
    }

    /// Pressure-driven flow between two plates has an exact answer: a parabola.
    /// Run with the plates facing each axis in turn, since the shader spells out every direction.
    #[test]
    fn channel_flow_matches_the_exact_parabola() {
        const HEIGHT: u32 = 32;
        let tau = 0.8;
        let viscosity = (tau - 0.5) / 3.0;
        let peak = 0.05;
        let force = peak * 8.0 * viscosity / (HEIGHT * HEIGHT) as f32;

        // (axis across the channel, axis the air flows along)
        for (across, along) in [(1, 0), (0, 2), (2, 1)] {
            let mut size = UVec3::splat(4);
            size[across] = HEIGHT + 2;
            let position = |n: u32| UVec3::new(n % size.x, n / size.x % size.y, n / size.x / size.y);
            let mut cells = air(size);
            for (n, cell) in cells.iter_mut().enumerate() {
                let y = position(n as u32)[across];
                if y == 0 || y == HEIGHT + 1 {
                    cell[3] = 1.0; // plates
                } else {
                    cell[along] = force;
                }
            }
            let params = Params { periodic: 1, tau, smagorinsky: 0.0, sponge: 0.0, ..Params::default() };
            let flow = run(params, size, &cells, 12_000);

            let mut worst = 0.0_f32;
            for (n, cell) in flow.iter().enumerate().filter(|(_, c)| c.w > 0.0) {
                let from_wall = position(n as u32)[across] as f32 - 0.5; // half way to the solid cell
                let exact = force / (2.0 * viscosity) * from_wall * (HEIGHT as f32 - from_wall);
                let mut expected = Vec3::ZERO;
                expected[along] = exact;
                worst = worst.max(cell.truncate().distance(expected) / peak);
            }
            println!("channel {across}{along}: worst error {:.2} % of peak speed", worst * 100.0);
            assert!(worst < 0.02, "{worst}");

            let fluid = flow.iter().filter(|c| c.w > 0.0);
            let mass: f32 = fluid.clone().map(|c| c.w).sum::<f32>() / fluid.count() as f32;
            assert!((mass - 1.0).abs() < 1e-4, "mass drifted to {mass}");
        }
    }

    /// Momentum theory: air speeds up through a rotor disk and about doubles below it.
    #[test]
    fn rotor_disk_matches_momentum_theory() {
        const RADIUS: f32 = 10.0;
        let size = UVec3::new(64, 96, 64);
        let centre = Vec3::new(32.0, 64.0, 32.0);
        let ideal = 0.05; // speed through the disk, lattice units
        let area = std::f32::consts::PI * RADIUS * RADIUS;
        let thrust = 2.0 * area * ideal * ideal; // T = 2 rho A v^2

        let mut cells = air(size);
        let at = |n: usize| {
            let n = n as u32;
            UVec3::new(n % size.x, n / size.x % size.y, n / size.x / size.y).as_vec3() + 0.5
        };
        let disk: Vec<usize> = (0..cells.len())
            .filter(|&n| {
                let d = at(n) - centre;
                d.x.hypot(d.z) <= RADIUS && d.y >= -1.0 && d.y < 1.0
            })
            .collect();
        for &n in &disk {
            cells[n][1] = -thrust / disk.len() as f32;
        }
        let flow = run(Params { tau: 0.501, ..Params::default() }, size, &cells, 3000);

        // Average downward speed over a circle of the given radius at one height.
        let mean_down = |height: f32, radius: f32| {
            let picked: Vec<f32> = (0..cells.len())
                .filter(|&n| {
                    let p = at(n);
                    (p.y - height).abs() < 0.6 && (p.x - centre.x).hypot(p.z - centre.z) <= radius
                })
                .map(|n| -flow[n].y)
                .collect();
            picked.iter().sum::<f32>() / picked.len() as f32
        };
        let through = mean_down(centre.y, RADIUS) / ideal;
        // The wake narrows as it speeds up, so look in its core, 1.5 radii below.
        let below = mean_down(centre.y - 1.5 * RADIUS, 0.6 * RADIUS) / ideal;
        println!("disk: {through:.2} x ideal at the disk, {below:.2} x ideal below (theory 1.0 and ~1.8)");
        assert!((0.75..1.3).contains(&through), "{through}");
        assert!((1.4..2.3).contains(&below), "{below}");
    }

    /// Spinning blades must push down as much air as the disk that stands for them.
    #[test]
    fn spinning_blades_move_the_same_air_as_a_disk() {
        use crate::physics::tunnel::blade_load;

        const RADIUS: f32 = 10.0;
        let size = UVec3::new(64, 96, 64);
        let centre = Vec3::new(32.0, 64.0, 32.0);
        let ideal = 0.05;
        let thrust = 2.0 * std::f32::consts::PI * RADIUS * RADIUS * ideal * ideal;

        let mut cells = air(size);
        let at = |n: usize| {
            let n = n as u32;
            UVec3::new(n % size.x, n / size.x % size.y, n / size.x / size.y).as_vec3() + 0.5
        };
        for (n, cell) in cells.iter_mut().enumerate() {
            let d = at(n) - centre;
            if d.x.hypot(d.z) <= RADIUS + 3.0 && d.y.abs() <= 4.0 {
                cell[3] = -1.0; // rotor 0
            }
        }
        let params = Params {
            tau: 0.501,
            rotor_count: 1,
            rotors: [centre.extend(RADIUS), Vec4::ZERO, Vec4::ZERO, Vec4::ZERO],
            spin: Vec4::ONE,
            turn: 0.025, // tip at a quarter of a cell per step
            blades: 2,
            load: blade_load(thrust / 2.0, RADIUS),
            ..Params::default()
        };
        let flow = run(params, size, &cells, 3000);

        // The same thrust as a plain disk, to compare with.
        let mut disk_cells = air(size);
        let inside: Vec<usize> = (0..cells.len())
            .filter(|&n| {
                let d = at(n) - centre;
                d.x.hypot(d.z) <= RADIUS && d.y >= -1.0 && d.y < 1.0
            })
            .collect();
        for &n in &inside {
            disk_cells[n][1] = -thrust / inside.len() as f32;
        }
        let disk = run(Params { tau: 0.501, ..Params::default() }, size, &disk_cells, 3000);

        // All the air going down through a wide circle below the rotor.
        let flux = |flow: &[Vec4], height: f32| {
            (0..cells.len())
                .filter(|&n| {
                    let p = at(n);
                    (p.y - height).abs() < 0.6 && (p.x - centre.x).hypot(p.z - centre.z) <= 1.3 * RADIUS
                })
                .map(|n| -flow[n].y)
                .sum::<f32>()
                / (std::f32::consts::PI * RADIUS * RADIUS * ideal)
        };
        for height in [centre.y - 3.0, centre.y - 1.5 * RADIUS] {
            let (blades, disk) = (flux(&flow, height), flux(&disk, height));
            println!("at height {height}: blades move {blades:.2} x ideal, disk {disk:.2} x ideal");
            assert!((0.75..1.25).contains(&(blades / disk)), "{blades} against {disk}");
        }
    }

    /// The worst the sliders allow: full grid, strong wind, three times hover thrust, near the floor.
    #[test]
    fn harshest_slider_settings_stay_stable() {
        use crate::physics::{drone::*, tunnel};

        let (grid, build) = (tunnel::Grid::standard(), Build::example());
        let report = analyse(&build);
        let position = Vec3::Y * 0.12;
        for (wind, times_hover, blades) in [(10.0, 3.0, false), (0.0, 3.0, false), (10.0, 0.0, false), (10.0, 3.0, true), (0.0, 3.0, true)] {
            let disks = tunnel::disks(&build, position, times_hover * report.mass * GRAVITY / 4.0);
            let mut dt = grid.time_step(tunnel::expected_speed(&disks, wind));
            let spin = tunnel::spin(&build, times_hover * report.mass * GRAVITY / 4.0).filter(|_| blades);
            if let Some(spin) = &spin {
                dt = spin.time_step(&grid, dt);
            }
            let pushing = if blades { &[] } else { &disks[..] };
            let mut cells = tunnel::cells(&grid, &tunnel::solids(&build, position), pushing, dt, true);
            let mut params = Params {
                wind: Vec3::Z * wind * dt / grid.dx,
                tau: grid.relaxation_time(dt),
                floor_solid: 1,
                ..Params::default()
            };
            if let Some(spin) = &spin {
                tunnel::mark_rotor_zones(&grid, &mut cells, &disks);
                let lattice = spin.lattice(&grid, dt);
                for (slot, disk) in params.rotors.iter_mut().zip(&disks) {
                    *slot = ((disk.centre - grid.origin) / grid.dx).extend(disk.radius / grid.dx);
                }
                params.spin = Vec4::from_array(CLOCKWISE.map(|cw| if cw { 1.0 } else { -1.0 }));
                (params.blades, params.turn, params.load, params.swirl) = (spin.blades, lattice.turn, lattice.load, lattice.swirl);
            }
            let flow = run(params, grid.size, &cells, 2000);
            let fastest = flow.iter().map(|c| c.truncate().length()).fold(0.0, f32::max);
            println!("wind {wind}, thrust {times_hover}x, blades {blades}: fastest cell {fastest:.3} (limit of the method ~0.3)");
            assert!(flow.iter().all(|c| c.is_finite()), "blew up");
            assert!(fastest < 0.3, "{fastest}");
        }
    }

    #[test]
    fn measure_solver_speed() {
        let (device, queue) = gpu();
        let size = UVec3::splat(128);
        let mut solver = Solver::new(&device, &queue, size);
        solver.set_params(&device, &queue, Params::default());
        let timed = |solver: &mut Solver, steps| {
            let start = std::time::Instant::now();
            let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor::default());
            solver.step(&mut encoder, steps);
            queue.submit([encoder.finish()]);
            device.poll(PollType::wait_indefinitely()).unwrap();
            start.elapsed().as_secs_f64()
        };
        timed(&mut solver, 20); // warm up
        let per_step = timed(&mut solver, 200) / 200.0;
        let updates = (size.x * size.y * size.z) as f64 / per_step;
        println!("solver: {:.2} ms per step, {:.0} million cell updates per second", per_step * 1e3, updates / 1e6);
    }
}
