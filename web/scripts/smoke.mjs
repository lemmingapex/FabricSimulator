// Headless smoke test of the WebAssembly module: every scenario and variant runs,
// display buffers are readable and finite, picking/grabbing and OBJ export work.
// Usage: npm run wasm && npm run smoke
import createFabric from '../src/generated/fabric.mjs';

const fabric = await createFabric();
let failures = 0;
const fail = (msg) => {
  failures++;
  console.error('FAIL', msg);
};

const view = (Type, ptr, count) => new Type(Type === Uint32Array ? fabric.HEAPU32.buffer : fabric.HEAPF32.buffer, ptr, count);
const allFinite = (a) => a.every(Number.isFinite);

const scenarios = fabric.scenarios();
const integrators = fabric.integrators();
if (scenarios.length !== 11) fail(`expected 11 scenarios, got ${scenarios.length}`);
if (integrators.length !== 7) fail(`expected 7 integrators, got ${integrators.length}`);

const sim = new fabric.Sim();
if (sim.load('nope', 0, 0, 1, 'RungeKutta4')) fail('unknown scenario accepted');
if (!sim.error().includes('nope')) fail('missing error message');

for (const s of scenarios) {
  for (let v = 0; v < s.variants.length; v++) {
    const label = `${s.key}[${s.variants[v]}]`;
    if (!sim.load(s.key, v, 0, 1, 'RungeKutta4')) {
      fail(`${label}: ${sim.error()}`);
      continue;
    }
    if (sim.pinCount() !== 0) fail(`${label}: stale pin markers from the previous scene before updateDisplay`);
    sim.advance(1.0, 100000); // one simulated second
    if (sim.exploded()) fail(`${label}: exploded`);
    sim.updateDisplay(2, true, sim.triangleCount() > 0 ? 1 : 2, true);

    const particles = view(Float32Array, sim.particlePositionsPtr(), 3 * sim.particleCount());
    if (!allFinite(particles)) fail(`${label}: non-finite particle positions`);
    // Every pin marker must sit exactly on a particle.
    const pins = view(Float32Array, sim.pinPositionsPtr(), 3 * sim.pinCount());
    const onParticle = new Set();
    for (let i = 0; i < sim.particleCount(); i++) onParticle.add(`${particles[3 * i]},${particles[3 * i + 1]},${particles[3 * i + 2]}`);
    for (let i = 0; i < sim.pinCount(); i++) {
      if (!onParticle.has(`${pins[3 * i]},${pins[3 * i + 1]},${pins[3 * i + 2]}`)) {
        fail(`${label}: pin marker ${i} is not on a particle`);
        break;
      }
    }
    if (sim.triangleCount() > 0) {
      const vertices = sim.surfaceVertexCount();
      const positions = view(Float32Array, sim.surfacePositionsPtr(), 3 * vertices);
      const indices = view(Uint32Array, sim.surfaceIndicesPtr(), sim.surfaceIndexCount());
      if (!allFinite(positions)) fail(`${label}: non-finite surface`);
      if (indices.some((i) => i >= vertices)) fail(`${label}: index out of range`);
      if (!sim.hasSurfaceColors()) fail(`${label}: strain colours missing`);
    } else if (sim.lineVertexCount() === 0) {
      fail(`${label}: no lines for a surface-less system`);
    }
    if (!sim.exportObj().startsWith('# FabricSimulator')) fail(`${label}: bad OBJ export`);
    const colliders = sim.colliders();
    if (!colliders.some((c) => c.type === 'plane')) fail(`${label}: no floor`);
    console.log(`ok   ${label.padEnd(36)} ${String(sim.particleCount()).padStart(5)} particles  ${sim.lastAdvanceMs().toFixed(1).padStart(7)} ms/simulated s`);
  }
}

// Resolution is clamped to each scene's range and reported as built (links can ask for anything).
for (const s of scenarios) {
  if (!(s.minResolution <= s.defaultResolution && s.defaultResolution <= s.maxResolution)) fail(`${s.key}: bad resolution range`);
  sim.load(s.key, 0, 100000, 1, 'RungeKutta4');
  if (sim.resolution() !== s.maxResolution) fail(`${s.key}: resolution ${sim.resolution()}, expected ${s.maxResolution}`);
  sim.load(s.key, 0, 0, 1, 'RungeKutta4');
  if (sim.resolution() !== s.defaultResolution) fail(`${s.key}: default resolution ${sim.resolution()}`);
}
// Aliases and menu numbers resolve to the canonical key, which the app adopts.
for (const [alias, key] of [['3', 'flag'], ['Flag', 'flag'], ['cloth', 'classic']]) {
  if (!sim.load(alias, 0, 0, 1, 'RungeKutta4') || sim.scenario() !== key) fail(`alias ${alias} should load ${key}, got ${sim.scenario()}`);
}
// A hidden surface is not rebuilt: lines still update, the surface buffers stay empty for a fresh scene.
sim.load('classic', 0, 0, 1, 'RungeKutta4');
sim.updateDisplay(2, false, 1, false);
if (sim.surfaceVertexCount() !== 0 || sim.lineVertexCount() === 0) fail('hidden surface should skip subdivision but keep lines');

// Pin counts for the classic pin styles at resolution 25, read the way the viewer reads them.
const classicPins = [2, 4 * 25 - 4, 2 * 25 - 1, 4, 1];
for (const order of [[0, 1, 2, 3, 4], [4, 3, 2, 1, 0]]) {
  for (const v of order) {
    sim.load('classic', v, 25, 1, 'RungeKutta4');
    sim.updateDisplay(2, false, 0, true);
    if (sim.pinCount() !== classicPins[v]) fail(`classic[${v}]: ${sim.pinCount()} pin markers, expected ${classicPins[v]}`);
  }
}

// Spring stiffness: scaling shrinks the step when stiffer, and every scene stays stable at both ends.
sim.load('classic', 0, 0, 1, 'RungeKutta4');
const dt0 = sim.timeStep();
sim.setStiffnessScale(4);
if (Math.abs(sim.timeStep() - dt0 / 2) > 1e-12 || sim.stiffnessScale() !== 4) fail('stiffness ×4 should halve the time step');
for (const s of scenarios) {
  for (const k of [0.25, 4]) {
    sim.load(s.key, 0, 0, 1, 'RungeKutta4');
    sim.setStiffnessScale(k);
    sim.advance(1.0, 100000);
    if (sim.exploded()) fail(`${s.key}: exploded at stiffness ×${k}`);
  }
}

// Picking and grabbing: aim a ray straight down at a particle of the classic cloth.
sim.load('classic', 0, 0, 1, 'RungeKutta4');
const target = 300;
const [x, y, z] = sim.particlePosition(target);
const picked = sim.pick(x, y + 5, z, 0, -1, 0, 0.03);
if (picked !== target) fail(`pick returned ${picked}, expected ${target}`);
sim.grab(picked, x + 0.5, y, z);
sim.step();
const moved = sim.particlePosition(picked);
if (Math.abs(moved[0] - (x + 0.5)) > 1e-9 || sim.grabbed() !== picked) fail('grab did not move the particle');
sim.release();
if (sim.grabbed() !== -1) fail('release failed');

// Settings round-trip.
sim.setWind(true);
sim.setTearing(true);
sim.setSelfCollision(true);
sim.setDriver(true);
sim.setTimeStep(0.001);
if (!(sim.wind() && sim.tearing() && sim.selfCollision() && sim.driver() && sim.timeStep() === 0.001)) fail('settings round-trip');
if (!sim.setIntegrator('implicit') || sim.integrator() !== 'Implicit') fail('integrator switch');
if (sim.setIntegrator('warp-drive')) fail('unknown integrator accepted');

sim.delete();
console.log(failures ? `\n${failures} failure(s)` : '\nall smoke checks passed');
process.exit(failures ? 1 : 0);
