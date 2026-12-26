//! Part catalog. Generic parts with illustrative numbers, not real products.
//! All values are SI (kg, m, ohm, A) unless the name says otherwise.

pub trait Part {
    fn name(&self) -> &'static str;
}

macro_rules! named {
    ($($t:ty),*) => { $(impl Part for $t { fn name(&self) -> &'static str { self.name } })* };
}
named!(Frame, Motor, Prop, Esc, Battery, FlightController, Payload);

pub struct Frame {
    pub name: &'static str,
    /// Includes wiring, screws and standoffs.
    pub mass: f32,
    /// Motor-to-motor distance across the diagonal.
    pub wheelbase: f32,
}

pub struct Motor {
    pub name: &'static str,
    pub mass: f32,
    /// RPM per volt with no load.
    pub kv: f32,
    pub resistance: f32,
    /// Current needed just to keep the unloaded motor spinning.
    pub idle_current: f32,
    pub max_current: f32,
    pub max_cells: u32,
    pub radius: f32,
}

pub struct Prop {
    pub name: &'static str,
    pub mass: f32,
    pub diameter: f32,
    /// How far the blade would screw forward in one turn.
    pub pitch: f32,
    /// Average blade width.
    pub chord: f32,
    pub blades: u32,
}

pub struct Esc {
    pub name: &'static str,
    /// Per motor.
    pub mass: f32,
    pub max_current: f32,
    pub max_cells: u32,
}

pub struct Battery {
    pub name: &'static str,
    pub mass: f32,
    /// Cells in series.
    pub cells: u32,
    pub capacity_ah: f32,
    pub resistance: f32,
    /// Max safe current is `c_rating * capacity_ah`.
    pub c_rating: f32,
    /// Lithium-ion holds more for its weight than lithium polymer, but gives less current.
    pub li_ion: bool,
    /// Width (x), height (y), length (z).
    pub size: [f32; 3],
}

pub struct FlightController {
    pub name: &'static str,
    pub mass: f32,
}

pub struct Payload {
    pub name: &'static str,
    pub mass: f32,
    pub size: [f32; 3],
}

pub const FRAMES: &[Frame] = &[
    Frame { name: "3 inch compact", mass: 0.065, wheelbase: 0.14 },
    Frame { name: "5 inch freestyle", mass: 0.170, wheelbase: 0.22 },
    Frame { name: "7 inch long range", mass: 0.240, wheelbase: 0.30 },
];

pub const MOTORS: &[Motor] = &[
    Motor { name: "1404 3800KV", mass: 0.009, kv: 3800.0, resistance: 0.15, idle_current: 0.5, max_current: 16.0, max_cells: 4, radius: 0.009 },
    Motor { name: "2207 2550KV", mass: 0.032, kv: 2550.0, resistance: 0.035, idle_current: 1.6, max_current: 45.0, max_cells: 4, radius: 0.014 },
    Motor { name: "2207 1950KV", mass: 0.033, kv: 1950.0, resistance: 0.048, idle_current: 1.1, max_current: 40.0, max_cells: 6, radius: 0.014 },
    Motor { name: "2807 1300KV", mass: 0.056, kv: 1300.0, resistance: 0.055, idle_current: 1.0, max_current: 45.0, max_cells: 6, radius: 0.0175 },
];

pub const PROPS: &[Prop] = &[
    Prop { name: "3x3 three-blade", mass: 0.0015, diameter: 0.0762, pitch: 0.0762, chord: 0.008, blades: 3 },
    Prop { name: "5x4.3 three-blade", mass: 0.0045, diameter: 0.127, pitch: 0.109, chord: 0.012, blades: 3 },
    Prop { name: "7x3.5 two-blade", mass: 0.007, diameter: 0.178, pitch: 0.089, chord: 0.016, blades: 2 },
];

pub const ESCS: &[Esc] = &[
    Esc { name: "20 A", mass: 0.003, max_current: 20.0, max_cells: 4 },
    Esc { name: "35 A", mass: 0.005, max_current: 35.0, max_cells: 6 },
    Esc { name: "50 A", mass: 0.008, max_current: 50.0, max_cells: 6 },
];

pub const BATTERIES: &[Battery] = &[
    Battery { name: "4S 850 mAh", mass: 0.095, cells: 4, capacity_ah: 0.85, resistance: 0.022, c_rating: 95.0, li_ion: false, size: [0.030, 0.028, 0.060] },
    Battery { name: "4S 1500 mAh", mass: 0.180, cells: 4, capacity_ah: 1.5, resistance: 0.014, c_rating: 100.0, li_ion: false, size: [0.035, 0.035, 0.075] },
    Battery { name: "6S 1100 mAh", mass: 0.190, cells: 6, capacity_ah: 1.1, resistance: 0.021, c_rating: 100.0, li_ion: false, size: [0.035, 0.040, 0.072] },
    Battery { name: "6S 3000 mAh Li-ion", mass: 0.310, cells: 6, capacity_ah: 3.0, resistance: 0.090, c_rating: 12.0, li_ion: true, size: [0.040, 0.043, 0.070] },
];

pub const FLIGHT_CONTROLLERS: &[FlightController] = &[
    FlightController { name: "Mini", mass: 0.005 },
    FlightController { name: "Standard", mass: 0.009 },
];

pub const PAYLOADS: &[Payload] = &[
    Payload { name: "Action camera", mass: 0.130, size: [0.062, 0.045, 0.033] },
    Payload { name: "Sensor box", mass: 0.300, size: [0.080, 0.050, 0.080] },
];
