// Draws each smoke particle as a small square facing the camera. The particle positions stay on
// the GPU: the compute shader writes them and this shader reads the same buffer.

struct View {
    clip_from_world: mat4x4<f32>,
    right: vec4<f32>,  // camera axes, scaled to the particle size
    up: vec4<f32>,
    grid: vec4<f32>,   // world position of the grid corner, cell width
    colour_scale: vec4<f32>, // x: lattice speed shown as the hottest colour
}

@group(3) @binding(0) var<uniform> view: View;
@group(3) @binding(1) var<storage, read> particles: array<vec4<f32>>;

struct Out {
    @builtin(position) position: vec4<f32>,
    @location(0) corner: vec2<f32>,
    @location(1) speed: f32,
}

// Each mesh vertex carries (particle number, corner x, corner y) instead of a real position.
@vertex
fn vertex(@location(0) data: vec3<f32>) -> Out {
    let particle = particles[u32(data.x)];
    let centre = view.grid.xyz + particle.xyz * view.grid.w;
    let world = centre + view.right.xyz * data.y + view.up.xyz * data.z;
    var out: Out;
    out.position = view.clip_from_world * vec4(world, 1.0);
    out.corner = data.yz;
    out.speed = particle.w / view.colour_scale.x;
    return out;
}

@fragment
fn fragment(in: Out) -> @location(0) vec4<f32> {
    let distance = length(in.corner);
    if distance > 1.0 { discard; }
    // Pale when slow, warm when fast.
    let t = clamp(in.speed, 0.0, 1.0);
    let colour = mix(vec3(0.55, 0.75, 1.0), vec3(1.0, 0.55, 0.1), t);
    return vec4(colour, (1.0 - distance * distance) * (0.18 + 0.55 * t));
}
