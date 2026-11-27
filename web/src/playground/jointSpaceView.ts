/** A 2D canvas of joint space where the viewer drags, adds, and removes waypoints. */

import type { Theme } from '../view/theme';
import { at, type Matrix, type Vector } from '../timeparam/vector';
import { findNearestWaypoint, sampleRun, type PlaygroundRun } from './model';

/** Both joints are drawn over [-EXTENT, EXTENT] rad. */
export const EXTENT = 2.5;
const POINT_RADIUS = 7;
/** Pointer slop (px) for grabbing a waypoint, larger than the dot for touch screens. */
const GRAB_RADIUS = 14;
const MARGIN = { left: 44, right: 12, top: 12, bottom: 36 };

export interface PathLayer {
  readonly run: PlaygroundRun;
  readonly color: string;
  readonly visible: boolean;
}

export interface JointSpaceScene {
  readonly waypoints: Matrix;
  readonly layers: readonly PathLayer[];
  /** Playback time (s) of the moving dots. */
  readonly time: number;
  /** Spacing (s) of the time marks along each path; none when undefined. */
  readonly markInterval?: number;
  readonly theme: Theme;
}

export interface WaypointEditor {
  /** Returns the edited waypoints; `final` is true once the pointer is released. */
  onChange: (waypoints: Matrix, final: boolean) => void;
  insert: (waypoints: Matrix, point: Vector) => Matrix;
  move: (waypoints: Matrix, index: number, point: Vector) => Matrix;
  remove: (waypoints: Matrix, index: number) => Matrix;
}

export class JointSpaceView {
  private scene: JointSpaceScene | undefined;
  private dragIndex: number | undefined;

  constructor(
    private readonly canvas: HTMLCanvasElement,
    private readonly editor: WaypointEditor,
  ) {
    canvas.addEventListener('pointerdown', (event) => this.startDrag(event));
    canvas.addEventListener('pointermove', (event) => this.continueDrag(event));
    canvas.addEventListener('pointerup', (event) => this.endDrag(event));
    canvas.addEventListener('pointercancel', (event) => this.endDrag(event));
    canvas.addEventListener('contextmenu', (event) => this.removeAt(event));
    canvas.addEventListener('dblclick', (event) => this.removeAt(event));
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  setScene(scene: JointSpaceScene): void {
    this.scene = scene;
    this.draw();
  }

  private computeScale(): number {
    const width = this.canvas.clientWidth - MARGIN.left - MARGIN.right;
    const height = this.canvas.clientHeight - MARGIN.top - MARGIN.bottom;
    return Math.min(width, height) / (2 * EXTENT);
  }

  private toPixel(point: Vector): [number, number] {
    const scale = this.computeScale();
    const centerX = MARGIN.left + (this.canvas.clientWidth - MARGIN.left - MARGIN.right) / 2;
    const centerY = MARGIN.top + (this.canvas.clientHeight - MARGIN.top - MARGIN.bottom) / 2;
    return [centerX + at(point, 0) * scale, centerY - at(point, 1) * scale];
  }

  private toJoint(event: PointerEvent | MouseEvent): Vector {
    const scale = this.computeScale();
    const [originX, originY] = this.toPixel([0, 0]);
    const bounds = this.canvas.getBoundingClientRect();
    const clampToExtent = (value: number): number => Math.max(-EXTENT, Math.min(EXTENT, value));
    return [
      clampToExtent((event.clientX - bounds.left - originX) / scale),
      clampToExtent((originY - (event.clientY - bounds.top)) / scale),
    ];
  }

  private findGrabbed(event: PointerEvent | MouseEvent): number | undefined {
    const waypoints = this.scene?.waypoints ?? [];
    return findNearestWaypoint(waypoints, this.toJoint(event), GRAB_RADIUS / this.computeScale());
  }

  private startDrag(event: PointerEvent): void {
    if (event.button !== 0 || this.scene === undefined) {
      return;
    }
    const grabbed = this.findGrabbed(event);
    if (grabbed === undefined) {
      const point = this.toJoint(event);
      const inserted = this.editor.insert(this.scene.waypoints, point);
      this.dragIndex = inserted.indexOf(point);
      this.applyEdit(inserted, false);
    } else {
      this.dragIndex = grabbed;
    }
    this.canvas.setPointerCapture(event.pointerId);
  }

  private continueDrag(event: PointerEvent): void {
    if (this.dragIndex === undefined || this.scene === undefined) {
      this.canvas.style.cursor = this.findGrabbed(event) === undefined ? 'crosshair' : 'grab';
      return;
    }
    this.canvas.style.cursor = 'grabbing';
    this.applyEdit(
      this.editor.move(this.scene.waypoints, this.dragIndex, this.toJoint(event)),
      false,
    );
  }

  private endDrag(event: PointerEvent): void {
    if (this.dragIndex === undefined || this.scene === undefined) {
      return;
    }
    this.dragIndex = undefined;
    this.canvas.releasePointerCapture(event.pointerId);
    this.applyEdit(this.scene.waypoints, true);
  }

  /** Redraws the moved waypoints at once, before the slower replanning catches up. */
  private applyEdit(waypoints: Matrix, final: boolean): void {
    if (this.scene !== undefined) {
      this.setScene({ ...this.scene, waypoints });
    }
    this.editor.onChange(waypoints, final);
  }

  private removeAt(event: MouseEvent): void {
    event.preventDefault();
    const grabbed = this.findGrabbed(event);
    if (grabbed !== undefined && this.scene !== undefined) {
      this.applyEdit(this.editor.remove(this.scene.waypoints, grabbed), true);
    }
  }

  private prepareContext(): CanvasRenderingContext2D | undefined {
    const ratio = window.devicePixelRatio || 1;
    this.canvas.width = this.canvas.clientWidth * ratio;
    this.canvas.height = this.canvas.clientHeight * ratio;
    const context = this.canvas.getContext('2d') ?? undefined;
    context?.scale(ratio, ratio);
    return context;
  }

  private draw(): void {
    const scene = this.scene;
    const context = this.prepareContext();
    if (scene === undefined || context === undefined) {
      return;
    }
    this.drawGrid(context, scene.theme);
    this.drawControlPolygon(context, scene);
    const shown = scene.layers.filter((layer) => layer.visible && layer.run.samples.length > 0);
    shown.forEach((layer) => this.drawPath(context, layer, scene.markInterval));
    shown.forEach((layer) => this.drawRobot(context, layer, scene));
    this.drawWaypoints(context, scene);
  }

  private drawGrid(context: CanvasRenderingContext2D, theme: Theme): void {
    context.font = '11px system-ui, sans-serif';
    context.lineWidth = 1;
    for (let value = -Math.floor(EXTENT); value <= EXTENT; value++) {
      const [x, top] = this.toPixel([value, EXTENT]);
      const [left, y] = this.toPixel([-EXTENT, value]);
      const [, bottom] = this.toPixel([value, -EXTENT]);
      const [right] = this.toPixel([EXTENT, value]);
      context.strokeStyle = value === 0 ? theme.axis : theme.hairline;
      context.beginPath();
      context.moveTo(x, top);
      context.lineTo(x, bottom);
      context.moveTo(left, y);
      context.lineTo(right, y);
      context.stroke();
      context.fillStyle = theme.inkMuted;
      context.fillText(String(value), x - 4, bottom + 14);
      context.fillText(String(value), left - 18, y + 4);
    }
    const [centerX, bottom] = this.toPixel([0, -EXTENT]);
    context.fillText('joint 1 (rad)', centerX - 30, bottom + 30);
    const [left, centerY] = this.toPixel([-EXTENT, 0]);
    context.save();
    context.translate(left - 30, centerY + 30);
    context.rotate(-Math.PI / 2);
    context.fillText('joint 2 (rad)', 0, 0);
    context.restore();
  }

  private drawControlPolygon(context: CanvasRenderingContext2D, scene: JointSpaceScene): void {
    context.strokeStyle = scene.theme.inkMuted;
    context.lineWidth = 1;
    context.setLineDash([4, 4]);
    this.tracePolyline(context, scene.waypoints);
    context.setLineDash([]);
  }

  private tracePolyline(context: CanvasRenderingContext2D, points: Matrix): void {
    context.beginPath();
    points.forEach((point, index) => {
      const [x, y] = this.toPixel(point);
      if (index === 0) {
        context.moveTo(x, y);
      } else {
        context.lineTo(x, y);
      }
    });
    context.stroke();
  }

  private drawPath(
    context: CanvasRenderingContext2D,
    layer: PathLayer,
    markInterval: number | undefined,
  ): void {
    context.strokeStyle = layer.color;
    context.lineWidth = 2;
    this.tracePolyline(
      context,
      layer.run.samples.map((state) => state.position),
    );
    if (markInterval === undefined) {
      return;
    }
    context.fillStyle = layer.color;
    for (let time = markInterval; time < layer.run.duration; time += markInterval) {
      const state = sampleRun(layer.run, time);
      if (state !== undefined) {
        const [x, y] = this.toPixel(state.position);
        context.beginPath();
        context.arc(x, y, 2.5, 0, 2 * Math.PI);
        context.fill();
      }
    }
  }

  private drawRobot(context: CanvasRenderingContext2D, layer: PathLayer, scene: JointSpaceScene) {
    const state = sampleRun(layer.run, scene.time);
    if (state === undefined) {
      return;
    }
    const [x, y] = this.toPixel(state.position);
    context.beginPath();
    context.arc(x, y, 6, 0, 2 * Math.PI);
    context.fillStyle = layer.color;
    context.fill();
    context.lineWidth = 2;
    context.strokeStyle = scene.theme.sceneBackground;
    context.stroke();
  }

  private drawWaypoints(context: CanvasRenderingContext2D, scene: JointSpaceScene): void {
    context.font = '11px system-ui, sans-serif';
    scene.waypoints.forEach((point, index) => {
      const [x, y] = this.toPixel(point);
      context.beginPath();
      context.arc(x, y, POINT_RADIUS, 0, 2 * Math.PI);
      context.fillStyle = scene.theme.sceneBackground;
      context.fill();
      context.lineWidth = 2;
      context.strokeStyle = scene.theme.ink;
      context.stroke();
      context.fillStyle = scene.theme.ink;
      context.fillText(String(index + 1), x + 9, y - 9);
    });
  }
}
