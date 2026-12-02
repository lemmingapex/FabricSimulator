/**
 * three.js rendering of a simulation. All geometry processing (subdivision,
 * normals, strain colours) happens in the WebAssembly core; this file uploads
 * the resulting buffers and draws them.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

import type { ColliderInfo, Fabric, Sim } from './fabric';

export type ViewMode = 'shaded' | 'springs' | 'particles';

export interface ViewOptions {
  mode: ViewMode;
  strain: boolean;
  smoothing: number;
  shadows: boolean;
}

const FRONT = new THREE.Color().setRGB(0.51, 0.48, 0.71, THREE.SRGBColorSpace);
const BACK = new THREE.Color().setRGB(0.86, 0.74, 0.46, THREE.SRGBColorSpace);
const BEAD = new THREE.Color().setRGB(0.6, 0.57, 0.82, THREE.SRGBColorSpace);
const LINK = new THREE.Color().setRGB(0.82, 0.82, 0.88, THREE.SRGBColorSpace);
const BACKGROUND = 0x1a1c24;

/** Line-mode argument for Sim.updateDisplay. */
const LINES_NONE = 0;
const LINES_ALL = 1;
const LINES_STRUCTURAL = 2;

export class Viewer {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(50, 1, 0.05, 200);
  readonly controls: OrbitControls;

  private readonly sun = new THREE.DirectionalLight(0xffffff, 2.4);
  private readonly floor: THREE.Mesh;

  // Cloth surface: one geometry drawn twice so front and back can differ in colour.
  private readonly surfaceGeometry = new THREE.BufferGeometry();
  private readonly frontMaterial: THREE.MeshPhysicalMaterial;
  private readonly backMaterial: THREE.MeshPhysicalMaterial;
  private readonly front: THREE.Mesh;
  private readonly back: THREE.Mesh;
  private surfaceVersion = -1;
  private surfaceVertices = -1;
  private surfaceHasColors = false;

  private readonly lines: THREE.LineSegments;
  private readonly points: THREE.Points;
  private readonly grabMarker: THREE.Mesh;
  private beads: THREE.InstancedMesh | null = null;
  private links: THREE.InstancedMesh | null = null;
  private pins: THREE.InstancedMesh | null = null;
  private colliderMeshes: Array<{ info: ColliderInfo; mesh: THREE.Object3D }> = [];
  private particleRadius = 0.05;
  private rightInset = 0;

  private readonly tmpMatrix = new THREE.Matrix4();
  private readonly tmpQuat = new THREE.Quaternion();
  private readonly tmpVecA = new THREE.Vector3();
  private readonly tmpVecB = new THREE.Vector3();
  private readonly tmpScale = new THREE.Vector3();
  private readonly tmpColor = new THREE.Color();
  private readonly up = new THREE.Vector3(0, 1, 0);

  constructor(private readonly container: HTMLElement) {
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    container.appendChild(this.renderer.domElement);

    this.scene.background = new THREE.Color(BACKGROUND);
    this.scene.fog = new THREE.Fog(BACKGROUND, 14, 30);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 40;
    this.controls.maxPolarAngle = Math.PI * 0.495; // stay above the floor

    // Lighting: soft sky fill plus a shadow-casting sun.
    this.scene.add(new THREE.HemisphereLight(0xdfe6ff, 0x3b3a40, 1.1));
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.radius = 4;
    this.sun.shadow.bias = -0.0004;
    this.sun.shadow.normalBias = 0.02;
    const shadowCamera = this.sun.shadow.camera;
    shadowCamera.left = shadowCamera.bottom = -6;
    shadowCamera.right = shadowCamera.top = 6;
    shadowCamera.near = 1;
    shadowCamera.far = 30;
    this.scene.add(this.sun, this.sun.target);

    this.floor = new THREE.Mesh(
      new THREE.PlaneGeometry(60, 60).rotateX(-Math.PI / 2),
      new THREE.MeshStandardMaterial({ map: checkerTexture(this.renderer), roughness: 0.92 }),
    );
    this.floor.receiveShadow = true;
    this.scene.add(this.floor);

    // Cloth: physically based fabric with sheen, two sides.
    const fabric = (color: THREE.Color, side: THREE.Side) =>
      new THREE.MeshPhysicalMaterial({
        color,
        side,
        roughness: 0.82,
        sheen: 1,
        sheenRoughness: 0.45,
        sheenColor: new THREE.Color(0xffffff).multiplyScalar(0.35),
      });
    this.frontMaterial = fabric(FRONT, THREE.FrontSide);
    this.backMaterial = fabric(BACK, THREE.BackSide);
    this.front = new THREE.Mesh(this.surfaceGeometry, this.frontMaterial);
    this.back = new THREE.Mesh(this.surfaceGeometry, this.backMaterial);
    this.front.castShadow = true;
    this.front.receiveShadow = this.back.receiveShadow = true;
    this.frontMaterial.shadowSide = THREE.DoubleSide; // thin cloth casts from both sides
    this.front.frustumCulled = this.back.frustumCulled = false;
    this.scene.add(this.front, this.back);

    this.lines = new THREE.LineSegments(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.9 }),
    );
    this.lines.frustumCulled = false;
    this.points = new THREE.Points(
      new THREE.BufferGeometry(),
      new THREE.PointsMaterial({ color: 0xd9d4ff, size: 4, sizeAttenuation: false }),
    );
    this.points.frustumCulled = false;
    this.grabMarker = new THREE.Mesh(
      new THREE.SphereGeometry(1, 20, 14),
      new THREE.MeshStandardMaterial({ color: 0xf04a3a, emissive: 0x501008, roughness: 0.4 }),
    );
    this.scene.add(this.lines, this.points, this.grabMarker);

    this.resize();
    new ResizeObserver(() => this.resize()).observe(container);
  }

  resize(): void {
    const { clientWidth: w, clientHeight: h } = this.container;
    if (w === 0 || h === 0) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    // Centre the scene in the area not covered by a side panel (picking accounts for the offset).
    if (this.rightInset > 0 && this.rightInset < w / 2) this.camera.setViewOffset(w, h, this.rightInset / 2, 0, w, h);
    else this.camera.clearViewOffset();
    this.camera.updateProjectionMatrix();
  }

  /** Pixels on the right covered by UI; the view is re-centred in the remaining space. */
  setRightInset(pixels: number): void {
    this.rightInset = pixels;
    this.resize();
  }

  /** Rebuilds per-scenario objects (colliders, instanced meshes) after Sim.load(). */
  onScenarioLoaded(sim: Sim, resetCamera: boolean): void {
    this.particleRadius = sim.particleRadius();
    this.surfaceVersion = -1;

    for (const { mesh } of this.colliderMeshes) this.scene.remove(mesh);
    this.colliderMeshes = [];
    this.floor.visible = false;
    for (const info of sim.colliders() as ColliderInfo[]) {
      if (info.type === 'plane') {
        this.floor.visible = true;
        this.floor.position.y = info.offset / Math.max(info.normal[1], 1e-6);
        continue;
      }
      const mesh = colliderMesh(info);
      mesh.castShadow = mesh.receiveShadow = true;
      this.scene.add(mesh);
      this.colliderMeshes.push({ info, mesh });
    }

    // Systems without a surface (ropes, chains, pendulums) are drawn as beads and links.
    this.disposeInstanced();
    if (sim.triangleCount() === 0) {
      const beadGeometry = new THREE.SphereGeometry(1, 20, 14);
      this.beads = new THREE.InstancedMesh(beadGeometry, new THREE.MeshStandardMaterial({ color: BEAD, roughness: 0.5 }), sim.particleCount());
      this.links = new THREE.InstancedMesh(
        new THREE.CylinderGeometry(1, 1, 1, 12, 1),
        new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.6 }),
        Math.max(1, sim.springCount()),
      );
      for (const m of [this.beads, this.links]) {
        m.castShadow = true;
        m.frustumCulled = false;
        this.scene.add(m);
      }
    }
    // Pin markers are created on the first sync, once the display buffers describe this scene.

    // Aim the sun's shadow camera at the scene.
    const [cx, cy, cz] = sim.cameraCenter() as number[];
    this.sun.position.set(cx + 4, cy + 9, cz + 6);
    this.sun.target.position.set(cx, cy, cz);

    if (resetCamera) this.resetCamera(sim);
  }

  /** Same framing as every scene's camera hint: 45 degrees around, 15 degrees above. */
  resetCamera(sim: Sim): void {
    const [cx, cy, cz] = sim.cameraCenter() as number[];
    const d = sim.cameraDistance();
    const pitch = Math.PI / 12, yaw = Math.PI / 4;
    this.controls.target.set(cx, cy, cz);
    this.camera.position.set(
      cx + d * Math.cos(pitch) * Math.sin(yaw),
      cy + d * Math.sin(pitch),
      cz + d * Math.cos(pitch) * Math.cos(yaw),
    );
    this.controls.update();
  }

  /** Copies the current simulation state into GPU buffers. */
  sync(fabric: Fabric, sim: Sim, options: ViewOptions): void {
    const hasSurface = sim.triangleCount() > 0;
    const lineMode = options.mode === 'springs' ? LINES_ALL : !hasSurface ? LINES_STRUCTURAL : LINES_NONE;
    const showSurface = hasSurface && options.mode === 'shaded';
    sim.updateDisplay(options.smoothing, options.strain, lineMode, showSurface); // no subdivision when hidden

    this.sun.castShadow = options.shadows;
    this.front.visible = this.back.visible = showSurface;
    if (showSurface) this.syncSurface(fabric, sim, options.strain);

    this.lines.visible = options.mode === 'springs';
    if (this.lines.visible) this.syncLines(fabric, sim);

    this.points.visible = options.mode === 'particles';
    if (this.points.visible) this.syncPoints(fabric, sim);

    const beadsVisible = !hasSurface && options.mode === 'shaded';
    if (this.beads && this.links) {
      this.beads.visible = this.links.visible = beadsVisible;
      if (beadsVisible) this.syncBeads(fabric, sim, options.strain);
    }

    this.syncPins(fabric, sim);
    this.syncColliders(sim);

    const grabbed = sim.grabbed();
    this.grabMarker.visible = grabbed >= 0;
    if (grabbed >= 0) {
      const [x, y, z] = sim.particlePosition(grabbed) as number[];
      this.grabMarker.position.set(x, y, z);
      this.grabMarker.scale.setScalar(Math.max(this.particleRadius * 1.4, 0.03));
    }
  }

  render(): void {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  screenshot(): Promise<Blob | null> {
    this.render(); // the drawing buffer is only valid right after rendering
    return new Promise((resolve) => this.renderer.domElement.toBlob(resolve, 'image/png'));
  }

  // ---- Per-frame buffer updates ------------------------------------------------------------

  private syncSurface(fabric: Fabric, sim: Sim, strain: boolean): void {
    const vertices = sim.surfaceVertexCount();
    const g = this.surfaceGeometry;
    if (sim.surfaceVersion() !== this.surfaceVersion || vertices !== this.surfaceVertices) {
      g.setAttribute('position', dynamicAttribute(vertices));
      g.setAttribute('normal', dynamicAttribute(vertices));
      g.setAttribute('color', dynamicAttribute(vertices));
      g.setIndex(new THREE.BufferAttribute(fabric.uints(sim.surfaceIndicesPtr(), sim.surfaceIndexCount()).slice(), 1));
      this.surfaceVersion = sim.surfaceVersion();
      this.surfaceVertices = vertices;
    }
    copyInto(g.getAttribute('position'), fabric.floats(sim.surfacePositionsPtr(), 3 * vertices));
    copyInto(g.getAttribute('normal'), fabric.floats(sim.surfaceNormalsPtr(), 3 * vertices));
    const colors = strain && sim.hasSurfaceColors();
    if (colors) copyInto(g.getAttribute('color'), fabric.floats(sim.surfaceColorsPtr(), 3 * vertices));
    if (colors !== this.surfaceHasColors) {
      for (const [material, base] of [[this.frontMaterial, FRONT], [this.backMaterial, BACK]] as const) {
        material.vertexColors = colors;
        material.color.copy(colors ? new THREE.Color(0xffffff) : base);
        material.needsUpdate = true;
      }
      this.surfaceHasColors = colors;
    }
  }

  private syncLines(fabric: Fabric, sim: Sim): void {
    const count = sim.lineVertexCount();
    const g = this.lines.geometry;
    const position = g.getAttribute('position') as THREE.BufferAttribute | undefined;
    if (!position || position.count < count) {
      const capacity = Math.max(count, 2);
      g.setAttribute('position', dynamicAttribute(capacity));
      g.setAttribute('color', dynamicAttribute(capacity));
    }
    copyInto(g.getAttribute('position'), fabric.floats(sim.linePositionsPtr(), 3 * count));
    copyInto(g.getAttribute('color'), fabric.floats(sim.lineColorsPtr(), 3 * count));
    g.setDrawRange(0, count);
  }

  private syncPoints(fabric: Fabric, sim: Sim): void {
    const count = sim.particleCount();
    const g = this.points.geometry;
    const position = g.getAttribute('position') as THREE.BufferAttribute | undefined;
    if (!position || position.count < count) g.setAttribute('position', dynamicAttribute(count));
    copyInto(g.getAttribute('position'), fabric.floats(sim.particlePositionsPtr(), 3 * count));
    g.setDrawRange(0, count);
  }

  private syncBeads(fabric: Fabric, sim: Sim, strain: boolean): void {
    const beads = this.beads!, links = this.links!;
    const n = sim.particleCount();
    const p = fabric.floats(sim.particlePositionsPtr(), 3 * n);
    const r = this.particleRadius;
    for (let i = 0; i < n; i++) {
      this.tmpMatrix.makeScale(r, r, r).setPosition(p[3 * i], p[3 * i + 1], p[3 * i + 2]);
      beads.setMatrixAt(i, this.tmpMatrix);
    }
    beads.count = n;
    beads.instanceMatrix.needsUpdate = true;

    const segments = Math.min(sim.lineVertexCount() / 2, links.instanceMatrix.count);
    const lp = fabric.floats(sim.linePositionsPtr(), 6 * segments);
    const lc = fabric.floats(sim.lineColorsPtr(), 6 * segments);
    const linkRadius = r * 0.42;
    for (let s = 0; s < segments; s++) {
      const a = this.tmpVecA.set(lp[6 * s], lp[6 * s + 1], lp[6 * s + 2]);
      const b = this.tmpVecB.set(lp[6 * s + 3], lp[6 * s + 4], lp[6 * s + 5]);
      const dir = b.sub(a);
      const length = dir.length();
      this.tmpQuat.setFromUnitVectors(this.up, length > 1e-9 ? dir.divideScalar(length) : this.up);
      a.addScaledVector(dir, length / 2); // midpoint
      this.tmpMatrix.compose(a, this.tmpQuat, this.tmpScale.set(linkRadius, length, linkRadius));
      links.setMatrixAt(s, this.tmpMatrix);
      links.setColorAt(s, strain ? this.tmpColor.setRGB(lc[6 * s], lc[6 * s + 1], lc[6 * s + 2]) : LINK);
    }
    links.count = segments;
    links.instanceMatrix.needsUpdate = true;
    if (links.instanceColor) links.instanceColor.needsUpdate = true;
  }

  private syncPins(fabric: Fabric, sim: Sim): void {
    const n = sim.pinCount();
    if (!this.pins || this.pins.instanceMatrix.count < n) {
      if (this.pins) {
        this.scene.remove(this.pins);
        this.pins.geometry.dispose();
        (this.pins.material as THREE.Material).dispose();
        this.pins.dispose();
      }
      this.pins = new THREE.InstancedMesh(
        new THREE.SphereGeometry(1, 12, 8),
        new THREE.MeshStandardMaterial({ color: 0x3c3c44, roughness: 0.35, metalness: 0.4 }),
        Math.max(1, n),
      );
      this.pins.frustumCulled = false;
      this.scene.add(this.pins);
    }
    const pins = this.pins;
    const p = fabric.floats(sim.pinPositionsPtr(), 3 * n);
    const r = sim.triangleCount() > 0 ? this.particleRadius * 0.7 : this.particleRadius * 1.25;
    for (let i = 0; i < n; i++) {
      this.tmpMatrix.makeScale(r, r, r).setPosition(p[3 * i], p[3 * i + 1], p[3 * i + 2]);
      pins.setMatrixAt(i, this.tmpMatrix);
    }
    pins.count = n;
    pins.instanceMatrix.needsUpdate = true;
  }

  private syncColliders(sim: Sim): void {
    if (!this.colliderMeshes.some(({ info }) => info.type === 'sphere')) return;
    const spheres = (sim.colliders() as ColliderInfo[]).filter((c) => c.type !== 'plane');
    spheres.forEach((info, i) => {
      if (info.type === 'sphere') this.colliderMeshes[i]?.mesh.position.set(...info.center);
    });
  }

  private disposeInstanced(): void {
    for (const m of [this.beads, this.links, this.pins]) {
      if (!m) continue;
      this.scene.remove(m);
      m.geometry.dispose();
      (m.material as THREE.Material).dispose();
      m.dispose();
    }
    this.beads = this.links = this.pins = null;
  }
}

// ---- Helpers ---------------------------------------------------------------------------------

function dynamicAttribute(vertices: number): THREE.BufferAttribute {
  return new THREE.BufferAttribute(new Float32Array(3 * vertices), 3).setUsage(THREE.DynamicDrawUsage);
}

function copyInto(attribute: THREE.BufferAttribute | THREE.InterleavedBufferAttribute, data: Float32Array): void {
  const target = attribute as THREE.BufferAttribute;
  (target.array as Float32Array).set(data);
  target.needsUpdate = true;
}

function colliderMesh(info: ColliderInfo): THREE.Mesh {
  if (info.type === 'sphere') {
    const mesh = new THREE.Mesh(
      new THREE.SphereGeometry(info.radius, 64, 40),
      new THREE.MeshStandardMaterial({ color: 0xd2a24c, metalness: 0.55, roughness: 0.3 }),
    );
    mesh.position.set(...info.center);
    return mesh;
  }
  if (info.type === 'box') {
    const size = info.max.map((v, i) => v - info.min[i]) as [number, number, number];
    const mesh = new THREE.Mesh(
      new THREE.BoxGeometry(...size),
      new THREE.MeshStandardMaterial({ color: 0x8a5e3b, roughness: 0.7 }),
    );
    mesh.position.set(...(info.max.map((v, i) => (v + info.min[i]) / 2) as [number, number, number]));
    return mesh;
  }
  throw new Error('planes are drawn as the floor');
}

/** 1 m checker tiles (the texture holds 2x2 tiles and repeats every 2 m). */
function checkerTexture(renderer: THREE.WebGLRenderer): THREE.Texture {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 256;
  const ctx = canvas.getContext('2d')!;
  const light = '#636672', dark = '#4c4f5a';
  for (let i = 0; i < 2; i++)
    for (let j = 0; j < 2; j++) {
      ctx.fillStyle = (i + j) % 2 ? dark : light;
      ctx.fillRect(i * 128, j * 128, 128, 128);
    }
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(30, 30);
  texture.anisotropy = renderer.capabilities.getMaxAnisotropy();
  return texture;
}
