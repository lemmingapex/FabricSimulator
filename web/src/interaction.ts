/**
 * Pointer interaction: press on the cloth to grab a particle and drag it around
 * (mouse or touch). Presses that miss the cloth fall through to OrbitControls.
 */
import * as THREE from 'three';

import type { Sim } from './fabric';
import type { Viewer } from './viewer';

export class GrabController {
  private grabbing = false;
  private pointerId = -1;
  private readonly plane = new THREE.Plane();
  private readonly raycaster = new THREE.Raycaster();
  private readonly ndc = new THREE.Vector2();
  private readonly hit = new THREE.Vector3();

  constructor(
    private readonly viewer: Viewer,
    private readonly sim: () => Sim,
  ) {
    const canvas = viewer.renderer.domElement;
    // Capture phase: decide before OrbitControls sees the event.
    canvas.addEventListener('pointerdown', (e) => this.onDown(e), { capture: true });
    canvas.addEventListener('pointermove', (e) => this.onMove(e));
    canvas.addEventListener('pointerup', (e) => this.onUp(e));
    canvas.addEventListener('pointercancel', (e) => this.onUp(e));
  }

  get active(): boolean {
    return this.grabbing;
  }

  private setRay(e: PointerEvent): THREE.Ray {
    const rect = this.viewer.renderer.domElement.getBoundingClientRect();
    this.ndc.set(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(this.ndc, this.viewer.camera);
    return this.raycaster.ray;
  }

  private onDown(e: PointerEvent): void {
    // Left button / single touch without modifiers; modifiers keep their camera meaning (pan).
    if (this.grabbing || e.button !== 0 || e.shiftKey || e.ctrlKey || e.metaKey || e.altKey) return;
    const sim = this.sim();
    const ray = this.setRay(e);
    const o = ray.origin, d = ray.direction;
    const particle = sim.pick(o.x, o.y, o.z, d.x, d.y, d.z, 0.03);
    if (particle < 0) return;

    e.stopImmediatePropagation();
    e.preventDefault();
    const [x, y, z] = sim.particlePosition(particle) as number[];
    const point = new THREE.Vector3(x, y, z);
    // Drag in the plane through the particle facing the camera.
    this.plane.setFromNormalAndCoplanarPoint(this.viewer.camera.getWorldDirection(new THREE.Vector3()), point);
    sim.grab(particle, x, y, z);
    this.grabbing = true;
    this.pointerId = e.pointerId;
    this.viewer.controls.enabled = false;
    this.viewer.renderer.domElement.setPointerCapture(e.pointerId);
  }

  private onMove(e: PointerEvent): void {
    if (!this.grabbing || e.pointerId !== this.pointerId) return;
    if (this.setRay(e).intersectPlane(this.plane, this.hit)) this.sim().moveGrab(this.hit.x, this.hit.y, this.hit.z);
  }

  private onUp(e: PointerEvent): void {
    if (!this.grabbing || e.pointerId !== this.pointerId) return;
    this.sim().release();
    this.grabbing = false;
    this.pointerId = -1;
    this.viewer.controls.enabled = true;
  }
}
