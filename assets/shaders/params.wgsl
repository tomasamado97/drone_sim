// Shared by lbm.wgsl and views.wgsl: the two are joined with this file when compiled.

struct Params {
    size: vec3<u32>,
    periodic: u32,
    wind: vec3<f32>, // lattice units
    tau: f32,        // relaxation time, sets viscosity
    smagorinsky: f32,
    sponge: f32,     // width in cells of the calming layer at open edges
    floor_solid: u32,
    slice_axis: u32,
    slice_pos: u32,
    view_mode: u32,  // 0 speed, 1 pressure, 2 swirl
    colour_scale: f32, // lattice speed shown as the hottest colour
    advance: f32,      // time steps the smoke moves per frame
    seed: u32,
    rotor_count: u32,
    rotors: array<vec4<f32>, 4>, // centre in cells, radius in cells
    // Spinning blades; `blades` is 0 when the rotors are plain disks.
    spin: vec4<f32>, // +1 clockwise seen from above, -1 the other way
    turn: f32,       // radians per step
    blades: u32,
    load: f32,       // see `blade_load` in physics/tunnel.rs
    swirl: f32,      // sideways force for each unit downward
    clock: u32,      // steps taken before this frame
}

struct Cell {
    force: vec3<f32>,
    // Bit 0: this cell is solid. Bit q: the neighbour we would pull direction q from is solid.
    // Bits 20 up: which rotor's blades reach this cell, 1 to 4, or 0.
    flags: u32,
}
