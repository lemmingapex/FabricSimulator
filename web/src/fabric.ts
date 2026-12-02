/**
 * Typed access to the WebAssembly physics core (built from ../src by `npm run wasm`).
 */
import createFabric, { type MainModule, type Sim } from './generated/fabric.mjs';

export type { Sim };

export interface ScenarioInfo {
  key: string;
  title: string;
  description: string;
  variants: string[];
  defaultResolution: number;
  minResolution: number;
  maxResolution: number; // equal to minResolution: the size is fixed
}

export interface IntegratorInfo {
  name: string;
  description: string;
}

export type ColliderInfo =
  | { type: 'sphere'; center: [number, number, number]; radius: number }
  | { type: 'plane'; normal: [number, number, number]; offset: number }
  | { type: 'box'; min: [number, number, number]; max: [number, number, number] };

export class Fabric {
  private constructor(private readonly module: MainModule) {}

  static async load(): Promise<Fabric> {
    return new Fabric(await createFabric());
  }

  createSim(): Sim {
    return new this.module.Sim();
  }

  scenarios(): ScenarioInfo[] {
    return this.module.scenarios() as ScenarioInfo[];
  }

  integrators(): IntegratorInfo[] {
    return this.module.integrators() as IntegratorInfo[];
  }

  /**
   * A view into WebAssembly memory (no copy). Views are only valid until the next call
   * into the simulation, which may grow memory, so copy them into GPU buffers right away.
   */
  floats(ptr: number, count: number): Float32Array {
    return new Float32Array(this.module.HEAPF32.buffer, ptr, count);
  }

  uints(ptr: number, count: number): Uint32Array {
    return new Uint32Array(this.module.HEAPU32.buffer, ptr, count);
  }
}
