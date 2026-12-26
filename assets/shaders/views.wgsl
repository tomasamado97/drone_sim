// The slice picture and the smoke particles. Both read the velocity the solver saved.

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> cells: array<Cell>;
@group(0) @binding(2) var<storage, read_write> particles: array<vec4<f32>>; // position in cells, speed
@group(0) @binding(3) var slice: texture_storage_2d<rgba8unorm, write>;
@group(0) @binding(4) var velocity: texture_3d<f32>; // velocity xyz, density change
@group(0) @binding(5) var blend: sampler;

fn solid(p: vec3<u32>) -> bool {
    return (cells[p.x + params.size.x * (p.y + params.size.y * p.z)].flags & 1u) != 0u;
}

// Dark blue (still) through green and yellow to red (fast).
fn speed_colour(t: f32) -> vec3<f32> {
    let x = clamp(t, 0.0, 1.0);
    return clamp(vec3(
        1.5 - abs(4.0 * x - 3.0),
        1.5 - abs(4.0 * x - 2.0),
        1.5 - abs(4.0 * x - 1.0),
    ), vec3(0.0), vec3(1.0));
}

fn load_velocity(p: vec3<i32>) -> vec3<f32> {
    return textureLoad(velocity, p, 0).xyz;
}

// How fast the air is turning at a cell: the curl of the velocity.
fn swirl(p: vec3<u32>) -> f32 {
    let q = clamp(vec3<i32>(p), vec3(1), vec3<i32>(params.size) - 2);
    let x = load_velocity(q + vec3(1, 0, 0)) - load_velocity(q - vec3(1, 0, 0));
    let y = load_velocity(q + vec3(0, 1, 0)) - load_velocity(q - vec3(0, 1, 0));
    let z = load_velocity(q + vec3(0, 0, 1)) - load_velocity(q - vec3(0, 0, 1));
    return 0.5 * length(vec3(y.z - z.y, z.x - x.z, x.y - y.x));
}

@compute @workgroup_size(8, 8, 1)
fn draw_slice(@builtin(global_invocation_id) id: vec3<u32>) {
    let size = textureDimensions(slice);
    if any(id.xy >= size) { return; }
    var p: vec3<u32>;
    switch params.slice_axis {
        case 0u: { p = vec3(params.slice_pos, id.y, id.x); } // side view
        case 1u: { p = vec3(id.x, params.slice_pos, id.y); } // top view
        default: { p = vec3(id.x, id.y, params.slice_pos); } // front view
    }
    var colour = vec4(0.5, 0.5, 0.5, 0.9);
    if !solid(p) {
        let state = textureLoad(velocity, p, 0);
        if params.view_mode == 0u {
            let t = length(state.xyz) / params.colour_scale;
            colour = vec4(speed_colour(t), clamp(t * 1.8, 0.06, 0.75));
        } else if params.view_mode == 2u {
            let t = swirl(p) / (0.7 * params.colour_scale);
            colour = vec4(speed_colour(t), clamp(t * 1.5, 0.05, 0.85));
        } else {
            // Blue below ambient pressure, red above. Pressure is density / 3.
            // Full colour at an eighth of the fastest air's dynamic pressure, about a rotor's suction.
            let full = 0.125 * 0.5 * params.colour_scale * params.colour_scale;
            let t = clamp(state.w / 3.0 / full, -1.0, 1.0);
            let tint = select(vec3(0.15, 0.35, 1.0), vec3(1.0, 0.2, 0.15), t > 0.0);
            colour = vec4(mix(vec3(1.0), tint, abs(t)), clamp(abs(t) * 2.0, 0.08, 0.85));
        }
    }
    textureStore(slice, vec2<i32>(id.xy), colour);
}

// Velocity at any point. The sampler blends the eight surrounding cells in hardware.
fn velocity_at(position: vec3<f32>) -> vec3<f32> {
    return textureSampleLevel(velocity, blend, position / vec3<f32>(params.size), 0.0).xyz;
}

fn random(seed: ptr<function, u32>) -> f32 {
    // PCG hash.
    let state = *seed * 747796405u + 2891336453u;
    let word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    *seed = (word >> 22u) ^ word;
    return f32(*seed >> 8u) / 16777216.0;
}

fn spawn(seed: ptr<function, u32>) -> vec3<f32> {
    let size = vec3<f32>(params.size);
    let pick = random(seed);
    if params.rotor_count > 0u && pick < 0.4 {
        // Just above a rotor, so the smoke gets drawn through it.
        let rotor = params.rotors[u32(random(seed) * f32(params.rotor_count)) % params.rotor_count];
        let radius = rotor.w * sqrt(random(seed));
        let angle = random(seed) * 6.2831853;
        return rotor.xyz + vec3(radius * cos(angle), 2.0 + random(seed) * 8.0, radius * sin(angle));
    }
    let r = vec3(random(seed), random(seed), random(seed));
    if length(params.wind) > 0.001 && pick < 0.95 {
        // On the upwind face, in the middle of the tunnel.
        var p = size * (0.2 + 0.6 * r);
        if abs(params.wind.x) > abs(params.wind.z) {
            p.x = select(size.x - 3.0, 3.0, params.wind.x > 0.0);
        } else {
            p.z = select(size.z - 3.0, 3.0, params.wind.z > 0.0);
        }
        return p;
    }
    return 2.0 + r * (size - 4.0);
}

@compute @workgroup_size(64, 1, 1)
fn move_particles(@builtin(global_invocation_id) id: vec3<u32>) {
    if id.x >= arrayLength(&particles) || params.advance == 0.0 { return; } // paused
    var seed = id.x * 1973u + params.seed * 9277u;
    var p = particles[id.x].xyz;
    let size = vec3<f32>(params.size);
    // Midpoint method: look half a step ahead so curved paths stay curved.
    let half_way = p + velocity_at(p) * params.advance * 0.5;
    let velocity = velocity_at(half_way);
    p += velocity * params.advance;

    var speed = length(velocity);
    let outside = any(p < vec3(1.0)) || any(p > size - 2.0);
    // Never-placed particles are all zeros. A few respawn at random to keep the smoke fresh.
    if outside || solid(vec3<u32>(clamp(p, vec3(0.0), size - 1.0))) || random(&seed) < 0.012 {
        p = spawn(&seed);
        speed = 0.0;
    }
    particles[id.x] = vec4(p, speed);
}
