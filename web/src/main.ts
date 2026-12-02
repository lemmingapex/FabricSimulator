/**
 * Fabric Simulator web app: wires the WebAssembly physics core, the three.js
 * viewer, the control panel and shareable URLs together.
 */
import './style.css';

import { Fabric, type IntegratorInfo, type ScenarioInfo, type Sim } from './fabric';
import { GrabController } from './interaction';
import { Viewer, type ViewMode, type ViewOptions } from './viewer';

interface AppState {
  scenario: string;
  variant: number;
  resolution: number; // 0 = scenario default
  integrator: string;
  seed: number;
  stiffness: number; // spring stiffness relative to the scene's own
  speed: number;
  paused: boolean;
  view: ViewOptions;
}

const VIEW_MODES: ViewMode[] = ['shaded', 'springs', 'particles'];

const el = <T extends HTMLElement = HTMLElement>(id: string): T => {
  const e = document.getElementById(id);
  if (!e) throw new Error(`missing #${id}`);
  return e as T;
};

/** Stiffness multipliers are powers of two between ×¼ and ×4, matching the slider. */
function clampStiffness(k: number): number {
  return k > 0 ? 2 ** Math.max(-2, Math.min(2, Math.round(4 * Math.log2(k)) / 4)) : 1;
}

// ---- URL hash <-> state (shareable links) ----------------------------------------------------

function readHash(defaults: AppState): AppState {
  const p = new URLSearchParams(location.hash.slice(1));
  /** An integer from the link, clamped to [min, max]; anything unreadable gives the fallback. */
  const int = (key: string, fallback: number, min: number, max: number) => {
    const v = Number(p.get(key));
    return p.has(key) && Number.isFinite(v) ? Math.max(min, Math.min(max, Math.trunc(v))) : fallback;
  };
  const stiffness = Number(p.get('k'));
  const mode = p.get('view') as ViewMode | null;
  return {
    ...defaults,
    scenario: p.get('s') ?? defaults.scenario,
    // Variant and resolution are normalised per scene by the core after loading; these bounds only keep them sane.
    variant: int('v', defaults.variant, -1000, 1000),
    resolution: int('n', defaults.resolution, 0, 10000),
    integrator: p.get('i') ?? defaults.integrator,
    seed: int('seed', defaults.seed, 0, 2 ** 32 - 1),
    stiffness: p.has('k') && Number.isFinite(stiffness) ? clampStiffness(stiffness) : defaults.stiffness,
    view: {
      ...defaults.view,
      mode: mode && VIEW_MODES.includes(mode) ? mode : defaults.view.mode,
      strain: p.get('strain') === '1',
      smoothing: int('smooth', defaults.view.smoothing, 0, 3),
    },
  };
}

function writeHash(state: AppState): void {
  const p = new URLSearchParams({ s: state.scenario, v: String(state.variant), i: state.integrator });
  if (state.resolution > 0) p.set('n', String(state.resolution));
  if (state.seed !== 1) p.set('seed', String(state.seed));
  if (state.stiffness !== 1) p.set('k', String(state.stiffness));
  if (state.view.mode !== 'shaded') p.set('view', state.view.mode);
  if (state.view.strain) p.set('strain', '1');
  if (state.view.smoothing !== 2) p.set('smooth', String(state.view.smoothing));
  history.replaceState(null, '', `#${p.toString()}`);
}

// ---- App -------------------------------------------------------------------------------------

async function main(): Promise<void> {
  const fabric = await Fabric.load();
  const scenarios: ScenarioInfo[] = fabric.scenarios();
  const integrators: IntegratorInfo[] = fabric.integrators();
  const sim: Sim = fabric.createSim();
  const viewer = new Viewer(el('viewport'));
  const grab = new GrabController(viewer, () => sim);

  const defaults: AppState = {
    scenario: 'classic',
    variant: 0,
    resolution: 0,
    integrator: 'RungeKutta4',
    seed: 1,
    stiffness: 1,
    speed: 1,
    paused: false,
    view: { mode: 'shaded', strain: false, smoothing: 2, shadows: true },
  };
  const state = readHash(defaults);
  const scenarioInfo = () => scenarios.find((s) => s.key === state.scenario) ?? scenarios[0];

  // ---- Feedback ----
  const toast = el('toast');
  let toastTimer = 0;
  const say = (message: string) => {
    toast.textContent = message;
    toast.classList.add('visible');
    clearTimeout(toastTimer);
    toastTimer = window.setTimeout(() => toast.classList.remove('visible'), 2200);
  };

  // ---- Loading scenes ----
  /** Builds the current scenario. keepToggles carries wind/tearing/etc. across rebuilds of the same scene. */
  const load = (options: { resetCamera: boolean; keepToggles: boolean }) => {
    const keep = options.keepToggles && {
      wind: sim.wind(),
      windStrength: sim.windStrength(),
      tearing: sim.tearing(),
      tearStrain: sim.tearStrain(),
      selfCollision: sim.selfCollision(),
      driver: sim.driver(),
    };
    if (!sim.load(state.scenario, state.variant, state.resolution, state.seed, state.integrator)) {
      say(sim.error());
      // A bad integrator name should not cost the scene; an unknown scene falls back to the classic cloth.
      if (!sim.load(state.scenario, state.variant, state.resolution, state.seed, defaults.integrator)) {
        state.variant = 0;
        state.resolution = 0;
        if (!sim.load(defaults.scenario, 0, 0, state.seed, state.integrator)) {
          sim.load(defaults.scenario, 0, 0, state.seed, defaults.integrator);
        }
      }
    }
    // Adopt what the core actually built: canonical scene key (links may say "3" or "Flag"), integrator name,
    // wrapped variant and clamped resolution, so the panel and the link always describe the running scene.
    state.scenario = sim.scenario();
    state.integrator = sim.integrator();
    const variants = scenarioInfo().variants.length;
    state.variant = ((state.variant % variants) + variants) % variants;
    if (state.resolution > 0) state.resolution = sim.resolution() === scenarioInfo().defaultResolution ? 0 : sim.resolution();
    sim.setStiffnessScale(state.stiffness);
    if (keep) {
      sim.setWind(keep.wind);
      sim.setWindStrength(keep.windStrength);
      sim.setTearing(keep.tearing);
      sim.setTearStrain(keep.tearStrain);
      sim.setSelfCollision(keep.selfCollision);
      sim.setDriver(keep.driver);
    }
    viewer.onScenarioLoaded(sim, options.resetCamera);
    writeHash(state);
    refreshControls();
  };

  const switchScenario = (key: string) => {
    if (!scenarios.some((s) => s.key === key)) return;
    state.scenario = key;
    state.variant = 0;
    state.resolution = 0;
    state.stiffness = 1;
    load({ resetCamera: true, keepToggles: false });
    say(`${scenarioInfo().title}: ${scenarioInfo().description}`);
  };

  const setIntegrator = (name: string) => {
    if (sim.setIntegrator(name)) {
      state.integrator = sim.integrator();
      writeHash(state);
      refreshControls();
      say(`Integrator: ${state.integrator}`);
    }
  };

  const setResolution = (n: number) => {
    const info = scenarioInfo();
    state.resolution = Math.max(info.minResolution, Math.min(info.maxResolution, Math.round(n)));
    load({ resetCamera: false, keepToggles: true });
    say(`Resolution ${sim.resolution()} (dt ${formatTime(sim.timeStep())})`);
  };

  const scaleTimeStep = (factor: number) => {
    sim.setTimeStep(Math.min(0.2, Math.max(1e-5, sim.timeStep() * factor)));
    refreshControls();
    say(`Time step ${formatTime(sim.timeStep())}`);
  };

  const setSpeed = (speed: number) => {
    state.speed = Math.min(4, Math.max(0.125, speed));
    refreshControls();
  };

  const togglePause = () => {
    state.paused = !state.paused;
    refreshControls();
    say(state.paused ? 'Paused' : 'Running');
  };

  const download = (blob: Blob, name: string) => {
    const url = URL.createObjectURL(blob);
    const a = Object.assign(document.createElement('a'), { href: url, download: name });
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  };
  const exportObj = () => {
    download(new Blob([sim.exportObj()], { type: 'model/obj' }), `${state.scenario}_${sim.stepCount()}.obj`);
    say('OBJ downloaded');
  };
  const exportPng = async () => {
    const blob = await viewer.screenshot();
    if (blob) download(blob, `${state.scenario}.png`);
  };

  // ---- Control panel ----
  const scenarioSelect = el<HTMLSelectElement>('scenario');
  const variantSelect = el<HTMLSelectElement>('variant');
  const integratorSelect = el<HTMLSelectElement>('integrator');
  const resolution = el<HTMLInputElement>('resolution');
  const speed = el<HTMLInputElement>('speed');
  const windStrength = el<HTMLInputElement>('wind-strength');
  const stiffness = el<HTMLInputElement>('stiffness');
  const tearStrain = el<HTMLInputElement>('tear-strain');
  const smoothing = el<HTMLInputElement>('smoothing');
  const checkbox = (id: string) => el<HTMLInputElement>(id);

  scenarios.forEach((s, i) => scenarioSelect.add(new Option(`${i + 1}. ${s.title}`, s.key)));
  integrators.forEach((x) => integratorSelect.add(new Option(x.name, x.name)));

  function refreshControls(): void {
    const info = scenarioInfo();
    scenarioSelect.value = info.key;
    el('scenario-description').textContent = info.description;
    variantSelect.replaceChildren(...info.variants.map((v, i) => new Option(v, String(i))));
    variantSelect.value = String(state.variant % info.variants.length);
    resolution.min = String(info.minResolution);
    resolution.max = String(info.maxResolution);
    resolution.disabled = info.minResolution === info.maxResolution; // e.g. the pendulum has a fixed size
    resolution.value = String(sim.resolution());
    el('resolution-value').textContent = String(sim.resolution());
    integratorSelect.value = sim.integrator();
    el('integrator-description').textContent = integrators.find((x) => x.name === sim.integrator())?.description ?? '';
    el('dt-value').textContent = formatTime(sim.timeStep());
    speed.value = String(Math.log2(state.speed));
    el('speed-value').textContent = `${formatNumber(state.speed)}×`;
    el('pause').textContent = state.paused ? 'Resume' : 'Pause';
    checkbox('wind').checked = sim.wind();
    stiffness.value = String(Math.log2(sim.stiffnessScale()));
    el('stiffness-value').textContent = `${formatNumber(sim.stiffnessScale())}×`;
    windStrength.value = String(sim.windStrength());
    el('wind-strength-value').textContent = `${formatNumber(sim.windStrength())} m/s`;
    checkbox('driver').checked = sim.driver();
    checkbox('tear').checked = sim.tearing();
    tearStrain.value = String(sim.tearStrain());
    el('tear-strain-value').textContent = `${Math.round(sim.tearStrain() * 100)}%`;
    checkbox('self-collision').checked = sim.selfCollision();
    el<HTMLSelectElement>('view-mode').value = state.view.mode;
    checkbox('strain').checked = state.view.strain;
    checkbox('shadows').checked = state.view.shadows;
    smoothing.value = String(state.view.smoothing);
    el('smoothing-value').textContent = String(state.view.smoothing);
  }

  scenarioSelect.addEventListener('change', () => switchScenario(scenarioSelect.value));
  variantSelect.addEventListener('change', () => {
    state.variant = Number(variantSelect.value);
    load({ resetCamera: false, keepToggles: true });
  });
  resolution.addEventListener('input', () => (el('resolution-value').textContent = resolution.value));
  resolution.addEventListener('change', () => setResolution(Number(resolution.value)));
  el('reset').addEventListener('click', () => load({ resetCamera: false, keepToggles: true }));
  el('reseed').addEventListener('click', () => {
    state.seed = 1 + Math.floor(Math.random() * 1e6);
    load({ resetCamera: false, keepToggles: true });
    say(`Seed ${state.seed}`);
  });
  integratorSelect.addEventListener('change', () => setIntegrator(integratorSelect.value));
  el('dt-down').addEventListener('click', () => scaleTimeStep(0.5));
  el('dt-up').addEventListener('click', () => scaleTimeStep(2));
  speed.addEventListener('input', () => setSpeed(2 ** Number(speed.value)));
  el('pause').addEventListener('click', togglePause);
  el('step').addEventListener('click', () => {
    if (!state.paused) togglePause();
    sim.step();
  });
  stiffness.addEventListener('input', () => {
    state.stiffness = clampStiffness(2 ** Number(stiffness.value));
    sim.setStiffnessScale(state.stiffness);
    writeHash(state);
    refreshControls();
  });
  stiffness.addEventListener('change', () => say(`Spring stiffness ${formatNumber(state.stiffness)}× (dt ${formatTime(sim.timeStep())})`));
  checkbox('wind').addEventListener('change', (e) => sim.setWind((e.target as HTMLInputElement).checked));
  windStrength.addEventListener('input', () => {
    sim.setWindStrength(Number(windStrength.value));
    refreshControls();
  });
  checkbox('driver').addEventListener('change', (e) => sim.setDriver((e.target as HTMLInputElement).checked));
  checkbox('tear').addEventListener('change', (e) => sim.setTearing((e.target as HTMLInputElement).checked));
  tearStrain.addEventListener('input', () => {
    sim.setTearStrain(Number(tearStrain.value));
    refreshControls();
  });
  checkbox('self-collision').addEventListener('change', (e) => sim.setSelfCollision((e.target as HTMLInputElement).checked));
  el<HTMLSelectElement>('view-mode').addEventListener('change', (e) => {
    state.view.mode = (e.target as HTMLSelectElement).value as ViewMode;
    writeHash(state);
  });
  checkbox('strain').addEventListener('change', (e) => {
    state.view.strain = (e.target as HTMLInputElement).checked;
    writeHash(state);
  });
  checkbox('shadows').addEventListener('change', (e) => (state.view.shadows = (e.target as HTMLInputElement).checked));
  smoothing.addEventListener('input', () => {
    state.view.smoothing = Number(smoothing.value);
    writeHash(state);
    refreshControls();
  });
  el('camera').addEventListener('click', () => viewer.resetCamera(sim));
  el('copy-link').addEventListener('click', async () => {
    writeHash(state);
    try {
      await navigator.clipboard.writeText(location.href);
      say('Link copied');
    } catch {
      say('Copy the address bar to share this scene');
    }
  });
  el('export-png').addEventListener('click', exportPng);
  el('export-obj').addEventListener('click', exportObj);

  const panel = el('panel');
  const panelToggle = el('panel-toggle');
  const narrow = window.matchMedia('(max-width: 700px)');
  const updateInset = () => {
    const open = !panel.classList.contains('collapsed');
    viewer.setRightInset(open && !narrow.matches ? panel.offsetWidth + 24 : 0);
  };
  const setPanel = (open: boolean) => {
    panel.classList.toggle('collapsed', !open);
    panelToggle.classList.toggle('panel-hidden', !open);
    panelToggle.setAttribute('aria-expanded', String(open));
    updateInset();
  };
  narrow.addEventListener('change', updateInset);
  panelToggle.addEventListener('click', () => setPanel(panel.classList.contains('collapsed')));
  setPanel(!narrow.matches);

  // ---- Keyboard: space pauses; everything else lives in the panel ----
  window.addEventListener('keydown', (e) => {
    const target = e.target as HTMLElement;
    if (e.key !== ' ' || e.metaKey || e.ctrlKey || e.altKey) return;
    if (['INPUT', 'SELECT', 'TEXTAREA', 'BUTTON'].includes(target.tagName)) return;
    e.preventDefault();
    togglePause();
  });

  // ---- Animation loop ----
  const hud = el('hud');
  const banner = el('banner');
  let last = performance.now();
  let fps = 60, physicsMs = 0, realtime = 1, stepsPerFrame = 0, hudTimer = 0;

  const frame = (now: number) => {
    const elapsed = Math.min((now - last) / 1000, 0.1);
    last = now;
    if (elapsed > 0) fps += (1 / elapsed - fps) * 0.1;

    if (!state.paused && !sim.exploded()) {
      const requested = elapsed * state.speed;
      const before = sim.time();
      stepsPerFrame = sim.advance(requested, 64);
      physicsMs += (sim.lastAdvanceMs() - physicsMs) * 0.1;
      if (requested > 0) realtime += (Math.min(1, (sim.time() - before) / requested) - realtime) * 0.05;
    } else {
      stepsPerFrame = 0;
    }

    viewer.sync(fabric, sim, state.view);
    viewer.render();

    banner.hidden = !sim.exploded();
    if (sim.exploded()) banner.textContent = 'Unstable: the integrator blew up. Press Reset, or pick Implicit / a smaller time step.';

    if (now - hudTimer > 200) {
      hudTimer = now;
      hud.textContent = [
        `${scenarioInfo().title} · ${sim.variantName()}`,
        `${sim.integrator()}  dt ${formatTime(sim.timeStep())}  ${formatNumber(state.speed)}×  t ${sim.time().toFixed(1)} s${state.paused ? '  PAUSED' : ''}`,
        `${sim.particleCount()} particles  ${sim.springCount()} springs  ${sim.triangleCount()} triangles`,
        `${Math.round(fps)} fps  ${stepsPerFrame} steps/frame  physics ${physicsMs.toFixed(2)} ms  ${Math.round(realtime * 100)}% real-time`,
        `max strain ${Math.round(sim.maxStrain() * 100)}%  broken ${sim.brokenSprings()}${grab.active ? '  grabbing' : ''}`,
      ].join('\n');
    }
    requestAnimationFrame(frame);
  };

  load({ resetCamera: true, keepToggles: false });
  el('loading').hidden = true;
  requestAnimationFrame((t) => {
    last = t;
    frame(t);
  });
}

function formatTime(seconds: number): string {
  return seconds >= 0.01 ? `${(seconds * 1000).toFixed(0)} ms` : `${(seconds * 1000).toPrecision(2)} ms`;
}

function formatNumber(x: number): string {
  return Number(x.toPrecision(3)).toString();
}

main().catch((error: unknown) => {
  console.error(error);
  const loading = document.getElementById('loading');
  if (loading) loading.textContent = `Could not start: ${error instanceof Error ? error.message : String(error)}`;
});
