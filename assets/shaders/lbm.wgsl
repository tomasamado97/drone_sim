// Lattice Boltzmann, D3Q19.
//
// Instead of solving for velocity and pressure directly, each cell keeps 19 numbers:
// how much air is moving towards each of its neighbours (and staying put). Each step:
//   1. stream:  take the air arriving from the 18 neighbours,
//   2. collide: relax those numbers towards equilibrium, adding any rotor force.
// Density is their sum and velocity is their weighted average direction.
//
// The numbers are stored as (value - weight), which keeps more precision in f32.
//
// The 19 directions are written out one by one, with no loops or direction tables: it lets the
// GPU compiler drop all the multiplications by 0 and 1, and it is much faster.
//    0 rest
//    1 +x      3 +y      5 +z
//    7 +x+y    9 +x-y   11 +x+z   13 +x-z   15 +y+z   17 +y-z
// Each even number is the opposite of the odd number before it.

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> f_in: array<f32>;
@group(0) @binding(2) var<storage, read_write> f_out: array<f32>;
@group(0) @binding(3) var<storage, read> cells: array<Cell>;
@group(0) @binding(4) var velocity_out: texture_storage_3d<rgba16float, write>;
// Counts the steps, so that each one finds the blades a little further round.
@group(0) @binding(5) var<storage, read_write> clock: u32;

// True for the last step of a frame, which also saves velocity for the smoke and slice.
override record: bool = false;
// True when the rotors are spinning blades.
override lines: bool = false;

@compute @workgroup_size(1)
fn tick() {
    clock += 1u;
}

// Force of one rotor's blades on the air at `p`.
fn blade_force(p: vec3<f32>, r: u32) -> vec3<f32> {
    let rotor = params.rotors[r];
    let away = p - rotor.xyz;
    let spin = params.spin[r];
    var total = vec3(0.0);
    for (var b = 0u; b < params.blades; b++) {
        // Matches the drawn blades, which start 0.4 rad round.
        let angle = spin * params.turn * f32(clock) - 0.4 - 6.2831853 * f32(b) / f32(params.blades);
        let along = vec3(cos(angle), 0.0, sin(angle));
        let s = clamp(dot(away, along), 0.0, rotor.w);
        let gap = away - along * s;
        let x = s / rotor.w;
        let amount = params.load * x * sqrt(max(1.0 - x * x, 0.0)) * exp(-dot(gap, gap) / 2.25);
        // Lift pushes the air down; blade drag drags it round.
        let motion = spin * vec3(-along.z, 0.0, along.x);
        total += amount * (vec3(0.0, -1.0, 0.0) + params.swirl * motion);
    }
    return total;
}

// Where direction q of this cell comes from. If that neighbour is solid, the air we sent
// into it last step comes straight back ("bounce back").
fn pull(q: u32, back: u32, from_cell: u32, n: u32, count: u32, flags: u32) -> f32 {
    let wall = (flags & (1u << q)) != 0u;
    return f_in[select(q * count + from_cell, back * count + n, wall)];
}

// Values that are the same for all directions of one cell.
struct Shared {
    drho: f32,
    rho: f32,
    usq: f32,    // 1.5 u.u
    uf: f32,     // 1.5 u.force
    relax: f32,  // 4.5 (1 - 1 / tau)
    trace: f32,  // trace of the stress / 3
}

// Collide a direction `c` (slot q) and its opposite (slot q + 1) together: they share
// everything that does not change sign when c does.
//   cu = c.u, cf = c.force, ccp = c.stress.c
fn pair(q: u32, n: u32, count: u32, w: f32, cu: f32, cf: f32, ccp: f32, s: Shared) {
    // Equilibrium + what is left of the stress ("regularised" collision) + Guo forcing.
    // The forcing weight is 1/2 (not BGK's 1 - 1/(2 tau)) because the stress already
    // includes the other half of the force.
    let even = w * (s.drho + s.rho * (4.5 * cu * cu - s.usq) + s.relax * (ccp - s.trace)
        + 4.5 * cu * cf - s.uf);
    let odd = w * (3.0 * s.rho * cu + 1.5 * cf);
    f_out[q * count + n] = even + odd;
    f_out[(q + 1u) * count + n] = even - odd;
}

fn cell_count() -> u32 {
    return params.size.x * params.size.y * params.size.z;
}

// Fill a cell with air moving at u, at normal density.
fn write_uniform(n: u32, u: vec3<f32>) {
    let count = cell_count();
    let none = Shared(0.0, 1.0, 1.5 * dot(u, u), 0.0, 0.0, 0.0);
    f_out[n] = -none.usq / 3.0;
    let a = 1.0 / 18.0;
    let b = 1.0 / 36.0;
    pair(1u, n, count, a, u.x, 0.0, 0.0, none);
    pair(3u, n, count, a, u.y, 0.0, 0.0, none);
    pair(5u, n, count, a, u.z, 0.0, 0.0, none);
    pair(7u, n, count, b, u.x + u.y, 0.0, 0.0, none);
    pair(9u, n, count, b, u.x - u.y, 0.0, 0.0, none);
    pair(11u, n, count, b, u.x + u.z, 0.0, 0.0, none);
    pair(13u, n, count, b, u.x - u.z, 0.0, 0.0, none);
    pair(15u, n, count, b, u.y + u.z, 0.0, 0.0, none);
    pair(17u, n, count, b, u.y - u.z, 0.0, 0.0, none);
}

@compute @workgroup_size(64, 4, 1)
fn init(@builtin(global_invocation_id) id: vec3<u32>) {
    if any(id >= params.size) { return; }
    let n = id.x + params.size.x * (id.y + params.size.y * id.z);
    write_uniform(n, select(params.wind, vec3(0.0), (cells[n].flags & 1u) != 0u));
}

@compute @workgroup_size(64, 4, 1)
fn step(@builtin(global_invocation_id) id: vec3<u32>) {
    let size = params.size;
    if any(id >= size) { return; }
    let row = size.x;
    let layer = size.x * size.y;
    let n = id.x + row * id.y + layer * id.z;
    let cell = cells[n];
    if (cell.flags & 1u) != 0u {
        if record { textureStore(velocity_out, id, vec4(0.0)); }
        return;
    }
    // Open edges are the tunnel mouth and walls: air there is just the wind.
    if params.periodic == 0u && (any(id == vec3(0u)) || any(id == size - 1u)) {
        write_uniform(n, params.wind);
        if record { textureStore(velocity_out, id, vec4(params.wind, 0.0)); }
        return;
    }

    // Parts of the neighbours' indices: m is one lower on that axis, p one higher (wrapping).
    let x = id.x;
    let xm = select(id.x - 1u, size.x - 1u, id.x == 0u);
    let xp = select(id.x + 1u, 0u, id.x == size.x - 1u);
    let y = id.y * row;
    let ym = select(id.y - 1u, size.y - 1u, id.y == 0u) * row;
    let yp = select(id.y + 1u, 0u, id.y == size.y - 1u) * row;
    let z = id.z * layer;
    let zm = select(id.z - 1u, size.z - 1u, id.z == 0u) * layer;
    let zp = select(id.z + 1u, 0u, id.z == size.z - 1u) * layer;

    // Stream. Air moving in direction +c arrives from the neighbour at -c.
    let count = cell_count();
    let k = cell.flags;
    let g0 = f_in[n];
    let g1 = pull(1u, 2u, xm + y + z, n, count, k);
    let g2 = pull(2u, 1u, xp + y + z, n, count, k);
    let g3 = pull(3u, 4u, x + ym + z, n, count, k);
    let g4 = pull(4u, 3u, x + yp + z, n, count, k);
    let g5 = pull(5u, 6u, x + y + zm, n, count, k);
    let g6 = pull(6u, 5u, x + y + zp, n, count, k);
    let g7 = pull(7u, 8u, xm + ym + z, n, count, k);
    let g8 = pull(8u, 7u, xp + yp + z, n, count, k);
    let g9 = pull(9u, 10u, xm + yp + z, n, count, k);
    let g10 = pull(10u, 9u, xp + ym + z, n, count, k);
    let g11 = pull(11u, 12u, xm + y + zm, n, count, k);
    let g12 = pull(12u, 11u, xp + y + zp, n, count, k);
    let g13 = pull(13u, 14u, xm + y + zp, n, count, k);
    let g14 = pull(14u, 13u, xp + y + zm, n, count, k);
    let g15 = pull(15u, 16u, x + ym + zm, n, count, k);
    let g16 = pull(16u, 15u, x + yp + zp, n, count, k);
    let g17 = pull(17u, 18u, x + ym + zp, n, count, k);
    let g18 = pull(18u, 17u, x + yp + zm, n, count, k);

    // Density and velocity.
    let drho = g0 + g1 + g2 + g3 + g4 + g5 + g6 + g7 + g8 + g9
        + g10 + g11 + g12 + g13 + g14 + g15 + g16 + g17 + g18;
    let rho = 1.0 + drho;
    let momentum = vec3(
        g1 - g2 + g7 - g8 + g9 - g10 + g11 - g12 + g13 - g14,
        g3 - g4 + g7 - g8 - g9 + g10 + g15 - g16 + g17 - g18,
        g5 - g6 + g11 - g12 - g13 + g14 + g15 - g16 - g17 + g18,
    );
    var force = cell.force;
    if lines {
        let rotor = cell.flags >> 20u;
        if rotor != 0u {
            force += blade_force(vec3<f32>(id) + 0.5, rotor - 1u);
        }
    }
    let u = (momentum + 0.5 * force) / rho;
    if record { textureStore(velocity_out, id, vec4(u, drho)); }

    // Stress: second moment minus its equilibrium value, plus the force correction.
    let xy = g7 + g8 + g9 + g10;
    let xz = g11 + g12 + g13 + g14;
    let yz = g15 + g16 + g17 + g18;
    let diagonal = vec3(g1 + g2 + xy + xz, g3 + g4 + xy + yz, g5 + g6 + xz + yz)
        - drho / 3.0 - rho * u * u + u * force;
    let shear = vec3(g7 + g8 - g9 - g10, g11 + g12 - g13 - g14, g15 + g16 - g17 - g18)
        - rho * vec3(u.x * u.y, u.x * u.z, u.y * u.z)
        + 0.5 * vec3(u.x * force.y + u.y * force.x, u.x * force.z + u.z * force.x, u.y * force.z + u.z * force.y);

    // Smagorinsky turbulence model: swirls too small for the grid act as extra viscosity.
    let magnitude = sqrt(dot(diagonal, diagonal) + 2.0 * dot(shear, shear));
    let cs2 = params.smagorinsky * params.smagorinsky;
    var tau = 0.5 * (params.tau + sqrt(params.tau * params.tau + 18.0 * sqrt(2.0) * cs2 * magnitude / rho));

    // Sponge layer: thicker "air" near open edges so waves die instead of reflecting.
    if params.periodic == 0u && params.sponge > 0.0 {
        var low = vec3<f32>(id);
        if params.floor_solid == 1u { low.y = params.sponge; }
        let near = min(low, vec3<f32>(size - 1u - id));
        let depth = max(0.0, 1.0 - min(near.x, min(near.y, near.z)) / params.sponge);
        tau += depth * depth;
    }

    let s = Shared(drho, rho, 1.5 * dot(u, u), 1.5 * dot(u, force), 4.5 * (1.0 - 1.0 / tau),
        (diagonal.x + diagonal.y + diagonal.z) / 3.0);

    // Collide.
    f_out[n] = (drho - rho * s.usq - s.relax * s.trace - s.uf) / 3.0;
    let a = 1.0 / 18.0;
    let b = 1.0 / 36.0;
    let d = diagonal;
    let h = 2.0 * shear; // xy, xz, yz
    let f = force;
    pair(1u, n, count, a, u.x, f.x, d.x, s);
    pair(3u, n, count, a, u.y, f.y, d.y, s);
    pair(5u, n, count, a, u.z, f.z, d.z, s);
    pair(7u, n, count, b, u.x + u.y, f.x + f.y, d.x + d.y + h.x, s);
    pair(9u, n, count, b, u.x - u.y, f.x - f.y, d.x + d.y - h.x, s);
    pair(11u, n, count, b, u.x + u.z, f.x + f.z, d.x + d.z + h.y, s);
    pair(13u, n, count, b, u.x - u.z, f.x - f.z, d.x + d.z - h.y, s);
    pair(15u, n, count, b, u.y + u.z, f.y + f.z, d.y + d.z + h.z, s);
    pair(17u, n, count, b, u.y - u.z, f.y - f.z, d.y + d.z - h.z, s);
}
