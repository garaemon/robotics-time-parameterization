/** The 3D view: every algorithm's robot, overlaid in one scene or tiled. */

import {
  AmbientLight,
  BufferGeometry,
  Color,
  DirectionalLight,
  GridHelper,
  Group,
  Line,
  LineBasicMaterial,
  LineDashedMaterial,
  Mesh,
  MeshBasicMaterial,
  PerspectiveCamera,
  Scene,
  SphereGeometry,
  Vector3,
  WebGLRenderer,
  Plane,
  Raycaster,
  Vector2,
} from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { RobotModel } from '../robots/models';
import type { FigureEightTargets } from '../scenario/figureEight';
import { at } from '../timeparam/vector';
import { RobotView } from './robotView';
import { getSeriesVariable, type Theme } from './theme';

export type ViewMode = 'overlay' | 'tiles';

/** Hand positions of one algorithm sampled in time, per chain. */
export interface HandTrace {
  readonly times: number[];
  readonly chains: Vector3[][];
}

interface TraceLines {
  readonly planned: Line[];
  readonly executed: Line[];
  readonly times: number[];
}

const OVERLAY_OPACITY = 0.5;

function buildLine(points: Vector3[], material: LineBasicMaterial | LineDashedMaterial): Line {
  const geometry = new BufferGeometry().setFromPoints(points);
  const line = new Line(geometry, material);
  if (material instanceof LineDashedMaterial) {
    line.computeLineDistances();
  }
  return line;
}

export class SceneView {
  private readonly renderer: WebGLRenderer;
  private readonly scene = new Scene();
  private readonly camera = new PerspectiveCamera(40, 1, 0.05, 50);
  private readonly controls: OrbitControls;
  private robots: RobotView[] = [];
  private traces: TraceLines[] = [];
  private readonly targetGroup = new Group();
  private readonly traceGroup = new Group();
  private mode: ViewMode = 'overlay';
  private visible: boolean[] = [];
  private model: RobotModel | undefined;
  private grid: GridHelper;
  private readonly teleopGroup = new Group();
  private handles: Mesh[] = [];
  private dragging: { chainIndex: number; plane: Plane } | undefined;
  /** Called with the new hand target while the reader drags a target handle. */
  onTargetDrag: ((chainIndex: number, position: Vector3) => void) | undefined;
  /** Called with true when a drag starts and false when it ends. */
  onDragState: ((dragging: boolean) => void) | undefined;

  constructor(
    private readonly container: HTMLElement,
    private readonly labelLayer: HTMLElement,
    private theme: Theme,
    private readonly names: readonly string[],
  ) {
    this.renderer = new WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setScissorTest(true);
    container.prepend(this.renderer.domElement);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.scene.background = new Color(theme.sceneBackground);
    this.scene.add(new AmbientLight(0xffffff, 0.9));
    const sun = new DirectionalLight(0xffffff, 1.6);
    sun.position.set(2, -1.5, 3);
    this.scene.add(sun);
    this.grid = this.buildGrid();
    this.scene.add(this.grid, this.targetGroup, this.traceGroup, this.teleopGroup);
    this.bindDragging();
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
  }

  private buildGrid(): GridHelper {
    const grid = new GridHelper(3, 30, this.theme.gridMajor, this.theme.gridMinor);
    grid.rotation.x = Math.PI / 2;
    return grid;
  }

  /** Recolors the scene for the viewer's light or dark theme, keeping the camera. */
  applyTheme(theme: Theme): void {
    this.theme = theme;
    this.scene.background = new Color(theme.sceneBackground);
    this.scene.remove(this.grid);
    this.grid = this.buildGrid();
    this.scene.add(this.grid);
    if (this.model !== undefined) {
      this.buildRobots(this.model);
    }
    this.updateLabels();
  }

  private buildRobots(model: RobotModel): void {
    this.robots.forEach((robot) => this.scene.remove(robot.root));
    this.robots = this.theme.series.map(
      (color) => new RobotView(model, color, this.theme.robotBody),
    );
    this.robots.forEach((robot) => {
      robot.setOpacity(this.mode === 'overlay' ? OVERLAY_OPACITY : 1);
      this.scene.add(robot.root);
    });
  }

  /** Replaces the robots and aims the camera at the model's workspace. */
  setModel(model: RobotModel): void {
    this.model = model;
    this.buildRobots(model);
    this.visible = this.robots.map(() => true);
    const focus = model.hasHumanoidBody ? new Vector3(0.25, 0, 1.05) : new Vector3(0.35, 0, 0.38);
    const distance = model.hasHumanoidBody ? 2.3 : 1.5;
    this.controls.target.copy(focus);
    this.camera.position
      .copy(focus)
      .add(new Vector3(1.0, -1.25, 0.55).normalize().multiplyScalar(distance));
    this.controls.update();
    this.applyMode();
  }

  setMode(mode: ViewMode): void {
    this.mode = mode;
    this.applyMode();
  }

  setVisible(algorithmIndex: number, visible: boolean): void {
    this.visible[algorithmIndex] = visible;
    this.applyMode();
  }

  private applyMode(): void {
    this.robots.forEach((robot) => robot.setOpacity(this.mode === 'overlay' ? OVERLAY_OPACITY : 1));
    this.updateLabels();
  }

  /** Draws the current target loop, its waypoints, and the previous loop dimmed. */
  setTargets(current: FigureEightTargets, previous?: FigureEightTargets): void {
    this.targetGroup.clear();
    const dashed = new LineDashedMaterial({
      color: this.theme.targetLine,
      dashSize: 0.015,
      gapSize: 0.01,
    });
    current.curves.forEach((curve) => this.targetGroup.add(buildLine(curve, dashed)));
    const dotGeometry = new SphereGeometry(0.008, 10, 6);
    const dotMaterial = new MeshBasicMaterial({ color: this.theme.targetLine });
    current.poses.forEach((poses) =>
      poses.forEach((pose) => {
        const dot = new Mesh(dotGeometry, dotMaterial);
        dot.position.copy(pose.position);
        this.targetGroup.add(dot);
      }),
    );
    if (previous !== undefined) {
      const faded = new LineBasicMaterial({
        color: this.theme.previousTarget,
        transparent: true,
        opacity: 0.6,
      });
      previous.curves.forEach((curve) => this.targetGroup.add(buildLine(curve, faded)));
    }
  }

  /** Replaces the hand traces: a faint planned line and a bright executed part. */
  setTraces(traces: readonly HandTrace[]): void {
    this.traceGroup.clear();
    this.traces = traces.map((trace, index) => {
      const color = at(this.theme.series, index);
      const plannedMaterial = new LineBasicMaterial({ color, transparent: true, opacity: 0.25 });
      const executedMaterial = new LineBasicMaterial({ color });
      const planned = trace.chains.map((points) => buildLine(points, plannedMaterial));
      const executed = trace.chains.map((points) => buildLine(points, executedMaterial));
      this.traceGroup.add(...planned, ...executed);
      return { planned, executed, times: trace.times };
    });
  }

  /** Poses every robot and draws the frame for scenario `time`. */
  render(joints: readonly (readonly number[])[], time: number): void {
    this.robots.forEach((robot, index) => robot.setJoints(at(joints, index)));
    this.traces.forEach((trace) => {
      const count = trace.times.findIndex((sampleTime) => sampleTime > time);
      const shown = count < 0 ? trace.times.length : count;
      trace.executed.forEach((line) => line.geometry.setDrawRange(0, shown));
    });
    this.controls.update();
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    if (this.mode === 'overlay') {
      this.showOnly(undefined);
      this.renderViewport(0, 0, width, height);
      return;
    }
    this.computeTiles(width, height).forEach((tile) => {
      this.showOnly(tile.algorithmIndex);
      this.renderViewport(tile.left, tile.top, tile.width, tile.height);
    });
  }

  /** Hides every robot and trace except one; undefined shows every visible one. */
  private showOnly(algorithmIndex: number | undefined): void {
    this.robots.forEach((robot, index) => {
      robot.root.visible =
        at(this.visible, index) && (algorithmIndex === undefined || index === algorithmIndex);
    });
    this.traces.forEach((trace, index) => {
      const shown =
        at(this.visible, index) && (algorithmIndex === undefined || index === algorithmIndex);
      [...trace.planned, ...trace.executed].forEach((line) => {
        line.visible = shown;
      });
    });
  }

  private renderViewport(left: number, top: number, width: number, height: number): void {
    const bottom = this.container.clientHeight - top - height;
    this.renderer.setViewport(left, bottom, width, height);
    this.renderer.setScissor(left, bottom, width, height);
    this.camera.aspect = width / Math.max(height, 1);
    this.camera.updateProjectionMatrix();
    this.renderer.render(this.scene, this.camera);
  }

  /**
   * Shows draggable hand-target handles and the recent target trail, or hides
   * them when `positions` is undefined.
   */
  setTeleopTargets(positions: readonly Vector3[] | undefined, trails: readonly Vector3[][]): void {
    this.teleopGroup.clear();
    this.targetGroup.visible = positions === undefined;
    if (positions === undefined) {
      this.handles = [];
      return;
    }
    const material = new MeshBasicMaterial({ color: this.theme.handle });
    this.handles = positions.map((position) => {
      const handle = new Mesh(new SphereGeometry(0.03, 24, 12), material);
      handle.position.copy(position);
      return handle;
    });
    const trailMaterial = new LineDashedMaterial({
      color: this.theme.handle,
      dashSize: 0.01,
      gapSize: 0.008,
    });
    const trailLines = trails
      .filter((trail) => trail.length > 1)
      .map((trail) => buildLine([...trail], trailMaterial));
    this.teleopGroup.add(...this.handles, ...trailLines);
  }

  /** Lets the reader drag a target handle on the plane facing the camera. */
  private bindDragging(): void {
    const element = this.renderer.domElement;
    const raycaster = new Raycaster();
    element.addEventListener('pointerdown', (event) => {
      if (this.handles.length === 0 || !this.castRay(raycaster, event)) {
        return;
      }
      const hit = raycaster.intersectObjects(this.handles)[0];
      if (hit === undefined) {
        return;
      }
      const normal = this.camera.getWorldDirection(new Vector3());
      this.dragging = {
        chainIndex: this.handles.indexOf(hit.object as Mesh),
        plane: new Plane().setFromNormalAndCoplanarPoint(normal, hit.object.position),
      };
      this.controls.enabled = false;
      element.setPointerCapture(event.pointerId);
      this.onDragState?.(true);
    });
    element.addEventListener('pointermove', (event) => {
      const drag = this.dragging;
      if (drag === undefined || !this.castRay(raycaster, event)) {
        return;
      }
      const point = raycaster.ray.intersectPlane(drag.plane, new Vector3());
      if (point !== null) {
        this.handles[drag.chainIndex]?.position.copy(point);
        this.onTargetDrag?.(drag.chainIndex, point);
      }
    });
    const release = (): void => {
      if (this.dragging !== undefined) {
        this.dragging = undefined;
        this.controls.enabled = true;
        this.onDragState?.(false);
      }
    };
    element.addEventListener('pointerup', release);
    element.addEventListener('pointercancel', release);
  }

  /** Aims `raycaster` through the pointer, in whichever tile it is over. */
  private castRay(raycaster: Raycaster, event: PointerEvent): boolean {
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const x = event.clientX - bounds.left;
    const y = event.clientY - bounds.top;
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    const viewport =
      this.mode === 'overlay'
        ? { left: 0, top: 0, width, height }
        : this.computeTiles(width, height).find(
            (tile) =>
              x >= tile.left &&
              x < tile.left + tile.width &&
              y >= tile.top &&
              y < tile.top + tile.height,
          );
    if (viewport === undefined) {
      return false;
    }
    this.camera.aspect = viewport.width / Math.max(viewport.height, 1);
    this.camera.updateProjectionMatrix();
    const pointer = new Vector2(
      ((x - viewport.left) / viewport.width) * 2 - 1,
      -(((y - viewport.top) / viewport.height) * 2 - 1),
    );
    raycaster.setFromCamera(pointer, this.camera);
    return true;
  }

  private computeTiles(
    width: number,
    height: number,
  ): { algorithmIndex: number; left: number; top: number; width: number; height: number }[] {
    const shown = this.visible.flatMap((visible, index) => (visible ? [index] : []));
    const columns = Math.max(
      1,
      Math.round(Math.sqrt((shown.length * width) / Math.max(height, 1))),
    );
    const rows = Math.max(1, Math.ceil(shown.length / columns));
    const tileWidth = Math.floor(width / columns);
    const tileHeight = Math.floor(height / rows);
    return shown.map((algorithmIndex, slot) => ({
      algorithmIndex,
      left: (slot % columns) * tileWidth,
      top: Math.floor(slot / columns) * tileHeight,
      width: tileWidth - 2,
      height: tileHeight - 2,
    }));
  }

  /** Places a name tag on each tile; the overlay uses the legend instead. */
  private updateLabels(): void {
    this.labelLayer.replaceChildren();
    if (this.mode !== 'tiles') {
      return;
    }
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    this.computeTiles(width, height).forEach((tile) => {
      const label = document.createElement('div');
      label.className = 'tile-label';
      label.style.left = `${tile.left + 8}px`;
      label.style.top = `${tile.top + 6}px`;
      label.innerHTML = `<span class="swatch" style="background:${getSeriesVariable(tile.algorithmIndex)}"></span>${at(this.names, tile.algorithmIndex)}`;
      this.labelLayer.append(label);
    });
  }

  private resize(): void {
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    this.renderer.setSize(width, height);
    this.updateLabels();
  }
}
