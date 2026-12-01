/*
 * Reduced-order propellant tank thermodynamics (illustrative constants, not measured vehicle data).
 *
 * Ports the chilldown / fill / boil-off model from load() in dist/flight.js to individual tanks:
 *  - the wall (tank structure) temperature relaxes against an ambient heat leak and, while propellant
 *    flows (full strength) or afterwards wets the wall (scaled by wetted fraction), against the coolant;
 *    wall terms are not scaled with capacity, so every tank follows load()'s wall temperature history;
 *  - propellant only enters once the wall is below the chilldown gate (108 K for LOX);
 *  - heat reaching the liquid warms it to its boiling point, then boils it off. load() works on the
 *    whole vehicle (435 t), so liquid heat terms (and nominalFillRate) scale by capacity / 435 t.
 *
 * Added on top of load():
 *  - ullage gas as an ideal-gas mixture of propellant vapour / purge gas (`gasMass`) and helium
 *    pressurant (`pressurantMass`); boil-off joins the vapour (autogenous);
 *  - `pressurize` (boolean, or map id -> boolean) runs a helium regulator towards nominalPressure;
 *    an unpressurized tank with `ventOpen` (default) breathes through its open vent at ambient
 *    pressure, as during loading; set `ventOpen = false` for a locked-up, unregulated tank;
 *  - a relief valve that vents above ventPressure unless `reliefFailed`; all venting is reported as
 *    `ventMassFlow` (kg/s);
 *  - a leak through `leakArea` (m^2) at body height `leakY` (default: tank bottom): orifice flow from
 *    ullage pressure plus liquid head below the fill line, gas above it (`leakMassFlow`, kg/s);
 *  - engine draw (kg/s) that never takes mass below zero (`starved`);
 *  - fillFraction, fillHeight (liquid height above bottomY, metres, for frost bands) and
 *    wallTemperature (frost and structural-failure input);
 *  - `overpressure` when ullage pressure exceeds burstPressure at any substep (structural failure input).
 * All pressures are absolute, in Pa.
 */

const REFERENCE_CAPACITY = 435000; /* kg, the whole-vehicle capacity load() was tuned for */
const AMBIENT_PRESSURE = 101325;
const STANDARD_G = 9.80665;
const MAX_SUBSTEP = 1; /* s, same as load() */
const R_HELIUM = 2077;

/* Per-propellant properties (illustrative). gasR is the vapour / purge gas in the ullage. */
export const PROPELLANTS = {
  LOX: {boilK: 90.2, supplyK: 90.2, chillGateK: 108, latent: 213000, cp: 1700, gasR: 259.8, cryogenic: true},
  'RP-1': {boilK: 490, supplyK: 266, chillGateK: Infinity, latent: 250000, cp: 2000, gasR: 287, cryogenic: false}
};

/* Illustrative transfer coefficients, from load(). */
const WALL_AMBIENT = 600; /* W/K */
const WALL_SOLAR = 18000; /* W */
const WALL_COOLANT = 80000; /* W/K */
const WALL_HEAT_CAPACITY = 6000 * 900; /* J/K */
const LIQUID_AMBIENT = 180; /* W/K at reference capacity */
const LIQUID_SOLAR = 12000; /* W at reference capacity */
const DISCHARGE = 0.62;
const REGULATOR_TAU = 0.25; /* s */
const REGULATOR_CAPACITY = 1.5e-5; /* kg/s of helium per kg of capacity */

function propellantOf(spec) {
  const p = PROPELLANTS[spec.propellant];
  if (!p) throw new Error(`unknown propellant ${spec.propellant}`);
  return spec.chillGate === undefined ? p : {...p, chillGateK: spec.chillGate};
}

export function tankVolume(spec) {
  return Math.PI * spec.radius * spec.radius * Math.max(0, spec.topY - spec.bottomY);
}

function ullageVolume(state, spec) {
  const total = tankVolume(spec);
  return Math.max(total * 0.005, total - state.mass / spec.density);
}

function gasTemperature(state) {
  return 0.5 * (state.temperature + state.wallTemperature);
}

/* Pressure per kg of vapour and of helium at the current ullage volume and temperature. */
function pressurePerKg(state, spec, p) {
  const k = gasTemperature(state) / state.ullageVolume;
  return {vapour: p.gasR * k, helium: R_HELIUM * k};
}

function refresh(state, spec) {
  const p = propellantOf(spec);
  state.ullageVolume = ullageVolume(state, spec);
  const per = pressurePerKg(state, spec, p);
  state.ullagePressure = state.gasMass * per.vapour + state.pressurantMass * per.helium;
  state.fillFraction = Math.min(1, state.mass / spec.capacity);
  const length = spec.topY - spec.bottomY;
  state.fillHeight = Math.min(length, state.mass / spec.density / (Math.PI * spec.radius * spec.radius));
}

/* Remove a fraction of the ullage gas mixture; returns the mass removed. */
function removeGasFraction(state, f) {
  const removed = f * (state.gasMass + state.pressurantMass);
  state.gasMass *= 1 - f;
  state.pressurantMass *= 1 - f;
  return removed;
}

export function createTankStates(specs, ambientK, {ambientPressure = AMBIENT_PRESSURE} = {}) {
  return specs.map(spec => {
    if (!(tankVolume(spec) > 0) || !(spec.capacity > 0) || !(spec.density > 0)) throw new Error(`tank ${spec.id} has no volume or capacity`);
    const p = propellantOf(spec);
    const state = {
      id: spec.id,
      mass: 0,
      temperature: ambientK,
      ullagePressure: ambientPressure,
      wallTemperature: ambientK,
      fillFraction: 0,
      fillHeight: 0,
      ventMassFlow: 0,
      leakArea: 0,
      leakY: null,
      leakMassFlow: 0,
      ventOpen: true,
      reliefFailed: false,
      overpressure: false,
      starved: false,
      gasMass: 0,
      pressurantMass: 0,
      ullageVolume: tankVolume(spec),
      boiloff: 0,
      vented: 0,
      leaked: 0,
      pressurant: 0,
      breathed: 0
    };
    state.gasMass = ambientPressure * tankVolume(spec) / (p.gasR * gasTemperature(state));
    refresh(state, spec);
    return state;
  });
}

function substep(state, spec, h, {draw, fill, ambientK, ambientPressure, pressurize, accel}) {
  const p = propellantOf(spec);
  const k = spec.capacity / REFERENCE_CAPACITY;
  const wet = Math.min(1, state.mass / spec.capacity);
  const filling = fill > 0;

  /* Wall: ambient heat leak against coolant (load(): chilldown flow while loading, wetted wall otherwise). */
  const coolantK = state.mass > 0 ? state.temperature : p.supplyK;
  const ambientHeat = WALL_AMBIENT * (ambientK - state.wallTemperature) + WALL_SOLAR;
  const coolantContact = p.cryogenic ? (filling ? 1 : wet) : 0;
  const coolantHeat = Math.max(0, WALL_COOLANT * (state.wallTemperature - coolantK)) * coolantContact;
  state.wallTemperature += (ambientHeat - coolantHeat) / WALL_HEAT_CAPACITY * h;

  /* Liquid: heat warms it to its boiling point, then boils it off (load(): heatToLiquid/latent). */
  if (state.mass > 0) {
    const energy = (LIQUID_AMBIENT * (ambientK - state.temperature) + LIQUID_SOLAR) * wet * k * h;
    let boil = 0;
    if (state.temperature >= p.boilK - 1e-9 && energy > 0) {
      boil = energy / p.latent;
      state.temperature = p.boilK;
    } else {
      const next = state.temperature + energy / (p.cp * state.mass);
      if (next > p.boilK) {
        boil = (next - p.boilK) * p.cp * state.mass / p.latent;
        state.temperature = p.boilK;
      } else state.temperature = next;
    }
    boil = Math.min(state.mass, boil);
    state.mass -= boil;
    state.boiloff += boil;
    state.gasMass += boil;
  }

  /* Fill only below the chilldown gate; incoming propellant mixes at its supply temperature. */
  if (filling && state.wallTemperature < p.chillGateK && state.mass < spec.capacity) {
    const add = Math.min(spec.capacity - state.mass, fill * h);
    state.temperature = state.mass > 0 ? (state.temperature * state.mass + p.supplyK * add) / (state.mass + add) : p.supplyK;
    state.mass += add;
  }

  /* Engine draw, never below zero. */
  let starved = false;
  if (draw > 0) {
    const want = draw * h;
    if (want > state.mass + 1e-9) starved = true;
    state.mass -= Math.min(want, state.mass);
  }
  if (state.mass <= 0) {
    state.mass = 0;
    state.temperature = state.wallTemperature;
  }

  /* Leak: liquid below the fill line (ullage pressure + head), gas above it. Incompressible orifice flow, illustrative. */
  let leak = 0;
  refresh(state, spec);
  if (state.leakArea > 0) {
    const leakY = state.leakY ?? spec.bottomY;
    const surfaceY = spec.bottomY + state.fillHeight;
    const liquid = state.mass > 0 && leakY < surfaceY;
    if (liquid) {
      const dp = state.ullagePressure + spec.density * accel * (surfaceY - leakY) - ambientPressure;
      if (dp > 0) leak = Math.min(state.mass, DISCHARGE * state.leakArea * Math.sqrt(2 * spec.density * dp) * h);
      state.mass -= leak;
    } else {
      const dp = state.ullagePressure - ambientPressure;
      const total = state.gasMass + state.pressurantMass;
      if (dp > 0 && total > 0) {
        const flow = DISCHARGE * state.leakArea * Math.sqrt(2 * (total / state.ullageVolume) * dp) * h;
        const fMax = dp / state.ullagePressure; /* no further than ambient */
        leak = removeGasFraction(state, Math.min(fMax, flow / total));
      }
    }
    state.leaked += leak;
    refresh(state, spec);
  }

  /* Helium regulator towards nominalPressure. */
  if (pressurize && state.ullagePressure < spec.nominalPressure) {
    const deficit = (spec.nominalPressure - state.ullagePressure) / pressurePerKg(state, spec, p).helium;
    const add = Math.min(deficit * Math.min(1, h / REGULATOR_TAU), REGULATOR_CAPACITY * spec.capacity * h);
    state.pressurantMass += add;
    state.pressurant += add;
    refresh(state, spec);
  }

  let vent = 0;
  /* Open vent (unpressurized, loading): the ullage breathes at ambient pressure. */
  if (!pressurize && state.ventOpen) {
    if (state.ullagePressure > ambientPressure) vent += removeGasFraction(state, 1 - ambientPressure / state.ullagePressure);
    else if (state.ullagePressure < ambientPressure) {
      const add = (ambientPressure - state.ullagePressure) / pressurePerKg(state, spec, p).vapour;
      state.gasMass += add;
      state.breathed += add;
    }
    refresh(state, spec);
  }
  /* Relief valve: vents the gas above ventPressure. */
  if (!state.reliefFailed && state.ullagePressure > spec.ventPressure) {
    vent += removeGasFraction(state, 1 - spec.ventPressure / state.ullagePressure);
    refresh(state, spec);
  }
  state.vented += vent;
  return {vent, leak, starved, overpressure: state.ullagePressure > spec.burstPressure};
}

/*
 * Advance every tank by dt (s). draw and fill map tank id -> kg/s; pressurize is a boolean or a map
 * id -> boolean; accel is the axial acceleration (m/s^2) setting liquid head at a leak.
 * Returns ids that starved (draw exceeded the remaining propellant) and ids above burstPressure
 * at any substep this step.
 */
export function stepTanks(states, specs, {dt, draw = {}, fill = {}, ambientK, ambientPressure = AMBIENT_PRESSURE, pressurize = false, accel = STANDARD_G}) {
  const starved = [];
  const overpressure = [];
  if (!(dt > 0)) return {starved, overpressure};
  const byId = new Map(specs.map(s => [s.id, s]));
  const n = Math.max(1, Math.ceil(dt / MAX_SUBSTEP - 1e-9));
  const h = dt / n;
  for (const state of states) {
    const spec = byId.get(state.id);
    if (!spec) continue;
    const press = typeof pressurize === 'object' && pressurize !== null ? !!pressurize[state.id] : !!pressurize;
    let vent = 0, leak = 0, dry = false, over = false;
    for (let i = 0; i < n; i++) {
      const r = substep(state, spec, h, {draw: draw[state.id] || 0, fill: fill[state.id] || 0, ambientK, ambientPressure, pressurize: press, accel});
      vent += r.vent;
      leak += r.leak;
      dry = dry || r.starved;
      over = over || r.overpressure;
    }
    state.ventMassFlow = vent / dt;
    state.leakMassFlow = leak / dt;
    state.starved = dry;
    state.overpressure = over;
    if (dry) starved.push(state.id);
    if (over) overpressure.push(state.id);
  }
  return {starved, overpressure};
}

/* The legacy load() fill rate for a tank: 165 kg/s per 435 t of capacity. */
export function nominalFillRate(spec) {
  return 165 * spec.capacity / REFERENCE_CAPACITY;
}
