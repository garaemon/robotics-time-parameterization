/** Wires the controls, the planner, the 3D view, and the charts together. */

import { computeChainFrames } from './robots/kinematics';
import { computeChainOffsets, ROBOT_MODELS, type RobotModel } from './robots/models';
import { ScenarioController } from './scenario/controller';
import {
  buildFigureEightTargets,
  DEFAULT_FIGURE_EIGHT,
  type FigureEightSettings,
  type FigureEightTargets,
} from './scenario/figureEight';
import { computeTimelineMetrics, type TimelineMetrics } from './scenario/metrics';
import { computeFinishTime, sampleTimeline, type Timeline } from './scenario/timeline';
import { CONTROL_PERIOD, HISTORY_WINDOW, TELEOPERATION_SETTINGS } from './scenario/teleoperation';
import { TeleoperationSession } from './scenario/teleoperationSession';
import { createWorkerPlanner } from './scenario/workerPlanner';
import { buildAlgorithms } from './timeparam';
import { at } from './timeparam/vector';
import { drawPhasePlane, renderBarChart, TimeChart, type BarChartSpec } from './view/charts';
import { ALGORITHM_SLUGS, buildAlgorithmPageUrl } from './docs/slugs';
import { ALGORITHM_NOTES, type RatedCell, type Rating } from './view/palette';
import { getSeriesVariable, readTheme, watchTheme } from './view/theme';
import { SceneView, type HandTrace, type ViewMode } from './view/sceneView';

type ScenarioMode = 'rest' | 'moving' | 'teleop';

/** In the moving scenario, the target first jumps at this scenario time (s). */
const SCRIPTED_SWITCH_TIME = 1.5;
const AUTO_MOVE_INTERVAL = 2.5;
/** Pause at the end before the playback loops (s). */
const LOOP_PAUSE = 1.0;
const TRACE_RATE = 50;
const CHART_RATE = 100;
/** Wall-clock milliseconds between chart and summary refreshes in teleoperation. */
const TELEOPERATION_REFRESH_INTERVAL = 400;

const NAMES = buildAlgorithms({ intervalCount: 1, waypointSampleCount: 4 }).map(
  (algorithm) => algorithm.name,
);
const SHORT_NAMES = ALGORITHM_NOTES.map((note) => note.shortName);
/** A shape per rating, so the table does not rely on color alone. */
const RATING_MARKS: Record<Rating, string> = { good: '●', fair: '◐', poor: '○' };

const SCENARIO_HINTS: Record<ScenarioMode, string> = {
  rest: 'The robot starts still at a home pose. Every change of the target starts over from there.',
  moving: `At ${SCRIPTED_SWITCH_TIME} s the target jumps, and each robot replans from wherever it is, at the speed it has. Change the target any time to replan again.`,
  teleop: `An operator sends a new hand target every ${CONTROL_PERIOD * 1000} ms, and every robot replans toward the latest one. Drag a yellow ball to steer the hand yourself.`,
};

function getElement<T extends HTMLElement>(id: string): T {
  const element = document.getElementById(id);
  if (element === null) {
    throw new Error(`missing element #${id}`);
  }
  return element as T;
}

function readRadio(name: string): string {
  return document.querySelector<HTMLInputElement>(`input[name="${name}"]:checked`)?.value ?? '';
}

/** Returns a target that differs visibly from `settings`, for the scripted jump. */
function shiftTarget(settings: FigureEightSettings): FigureEightSettings {
  return {
    ...settings,
    offset: [settings.offset[0], settings.offset[1] + 0.06, settings.offset[2] + 0.08],
    tilt: settings.tilt + 0.5,
    width: settings.width * 0.8,
  };
}

function pickBetween(lower: number, upper: number): number {
  return lower + Math.random() * (upper - lower);
}

/** Returns a link to the explanation page of the algorithm at `index`. */
function linkToPage(text: string, index: number): string {
  return `<a href="${buildAlgorithmPageUrl(at(ALGORITHM_SLUGS, index))}">${text}</a>`;
}

export class App {
  private model: RobotModel = at(ROBOT_MODELS, 0);
  private mode: ScenarioMode = 'rest';
  private settings: FigureEightSettings = DEFAULT_FIGURE_EIGHT;
  private targets: FigureEightTargets | undefined;
  private previousTargets: FigureEightTargets | undefined;
  private controller: ScenarioController | undefined;
  private time = 0;
  private playing = true;
  private planning = false;
  private speed = 1;
  private scriptedSwitchPending = false;
  private nextAutoMove = AUTO_MOVE_INTERVAL;
  private lastFrame = performance.now();
  private finishTime = 0;
  private readonly visible = SHORT_NAMES.map(() => true);
  private readonly scene: SceneView;
  private readonly charts: {
    position: TimeChart;
    velocity: TimeChart;
    acceleration: TimeChart;
    jerk: TimeChart;
  };
  private teleoperation: TeleoperationSession | undefined;
  private nextControl = CONTROL_PERIOD;
  private lastSlowRefresh = 0;
  private readonly planner = createWorkerPlanner(() =>
    this.mode === 'teleop'
      ? TELEOPERATION_SETTINGS
      : {
          intervalCount: Number(getElement<HTMLSelectElement>('interval-count').value),
          waypointSampleCount: 50,
        },
  );

  constructor() {
    this.scene = new SceneView(
      getElement('viewport'),
      getElement('tile-labels'),
      readTheme(),
      SHORT_NAMES,
    );
    this.charts = {
      position: new TimeChart(getElement('chart-position'), 'rad'),
      velocity: new TimeChart(getElement('chart-velocity'), 'rad/s'),
      acceleration: new TimeChart(getElement('chart-acceleration'), 'rad/s²'),
      jerk: new TimeChart(getElement('chart-jerk'), 'rad/s³'),
    };
    this.scene.onTargetDrag = (chainIndex, position) =>
      this.teleoperation?.setTarget(chainIndex, position);
    this.scene.onDragState = (dragging) => {
      if (this.teleoperation !== undefined) {
        this.teleoperation.dragging = dragging;
      }
    };
    watchTheme(() => {
      this.scene.applyTheme(readTheme());
      if (this.controller !== undefined) {
        this.refreshViews();
      }
    });
    this.buildLegend();
    this.buildComparison();
    this.buildNotes();
    this.bindControls();
    this.scene.setMode(readRadio('view') as ViewMode);
  }

  async start(): Promise<void> {
    await this.resetScenario();
    requestAnimationFrame((now) => this.tick(now));
  }

  /** Rebuilds the robot and plans from rest; the moving scenario arms its scripted jump. */
  private async resetScenario(): Promise<void> {
    this.model = ROBOT_MODELS.find((model) => model.id === readRadio('robot')) ?? this.model;
    const scenario = readRadio('scenario');
    this.mode = scenario === 'moving' || scenario === 'teleop' ? scenario : 'rest';
    this.controller = new ScenarioController(this.model, NAMES.length, this.planner, [
      SHORT_NAMES.indexOf('Jerk-limited'),
    ]);
    this.scene.setModel(this.model);
    this.visible.forEach((visible, index) => this.scene.setVisible(index, visible));
    this.populateJointSelect();
    this.previousTargets = undefined;
    this.targets = buildFigureEightTargets(this.model, this.settings);
    this.time = 0;
    this.nextAutoMove = AUTO_MOVE_INTERVAL;
    this.scriptedSwitchPending = this.mode === 'moving';
    getElement('figure-eight').hidden = this.mode === 'teleop';
    getElement('scripted-operator-label').hidden = this.mode !== 'teleop';
    getElement<HTMLInputElement>('time').disabled = this.mode === 'teleop';
    getElement('scenario-hint').textContent = SCENARIO_HINTS[this.mode];
    if (this.mode === 'teleop') {
      // Streaming one target at a time is the jerk-limited planner's home ground.
      this.showOnly(
        SHORT_NAMES.filter((name, index) => at(this.visible, index) || name === 'Jerk-limited'),
        false,
      );
      this.startTeleoperation();
      return;
    }
    this.teleoperation = undefined;
    this.scene.setTeleopTargets(undefined, []);
    await this.runPlanning(() =>
      this.requireController().planFromRest(this.requireTargets().joints),
    );
  }

  /** Holds every robot at the ready pose and hands control to the operator. */
  private startTeleoperation(): void {
    const session = new TeleoperationSession(this.model);
    this.teleoperation = session;
    this.nextControl = CONTROL_PERIOD;
    this.requireController().holdAt(this.model.readyPose);
    this.scene.setTeleopTargets(session.getTargets(), []);
    this.refreshViews();
  }

  /** Sends one operator command; the clock waits while the worker replans. */
  private async runTeleoperationCycle(time: number): Promise<void> {
    const session = this.teleoperation;
    if (session === undefined) {
      return;
    }
    this.planning = true;
    const scripted = getElement<HTMLInputElement>('scripted-operator').checked;
    await session.runCycle(time, this.requireController(), scripted);
    this.planning = false;
    this.lastFrame = performance.now();
  }

  /** Returns the time span the charts, traces, and metrics cover. */
  private computeViewWindow(): { start: number; end: number } {
    if (this.mode === 'teleop') {
      return {
        start: Math.max(0, this.time - HISTORY_WINDOW),
        end: Math.max(this.finishTime, this.time),
      };
    }
    return { start: 0, end: this.finishTime + LOOP_PAUSE };
  }

  private requireController(): ScenarioController {
    if (this.controller === undefined) {
      throw new Error('the scenario has not started');
    }
    return this.controller;
  }

  private requireTargets(): FigureEightTargets {
    if (this.targets === undefined) {
      throw new Error('the targets have not been built');
    }
    return this.targets;
  }

  /** Applies a new target: replan from rest, or from the current states while moving. */
  private async changeTarget(settings: FigureEightSettings): Promise<void> {
    if (this.planning) {
      return;
    }
    this.settings = settings;
    this.previousTargets = this.targets;
    this.targets = buildFigureEightTargets(this.model, settings);
    const joints = this.targets.joints;
    if (this.mode === 'rest') {
      this.time = 0;
      await this.runPlanning(() => this.requireController().planFromRest(joints));
      return;
    }
    const replanTime = this.time;
    await this.runPlanning(() => this.requireController().replanAt(replanTime, joints));
  }

  /** Freezes the clock while the worker plans, then refreshes every view. */
  private async runPlanning(work: () => Promise<void>): Promise<void> {
    this.planning = true;
    const status = getElement('status');
    status.hidden = false;
    status.textContent = 'Planning...';
    await work();
    this.planning = false;
    this.lastFrame = performance.now();
    this.refreshViews();
  }

  private refreshViews(): void {
    const timelines = this.requireController().getTimelines();
    const shownTimelines = timelines.filter((_, index) => at(this.visible, index));
    // Hidden algorithms do not stretch the time axis or the playback loop.
    this.finishTime = Math.max(
      ...(shownTimelines.length > 0 ? shownTimelines : timelines).map(computeFinishTime),
    );
    getElement<HTMLInputElement>('time').max = (this.finishTime + LOOP_PAUSE).toFixed(2);
    const window = this.computeViewWindow();
    const session = this.teleoperation;
    if (session === undefined) {
      this.scene.setTargets(this.requireTargets(), this.previousTargets);
    } else {
      this.scene.setTeleopTargets(session.getTargets(), session.computeTrails());
    }
    this.scene.setTraces(timelines.map((timeline) => this.computeHandTrace(timeline, window)));
    this.refreshCharts();
    const metrics = timelines.map((timeline) =>
      computeTimelineMetrics(timeline, this.model.limits, window.start),
    );
    const lags =
      session === undefined ? undefined : timelines.map((timeline) => session.computeLag(timeline));
    this.renderSummary(metrics, lags);
    this.renderStatus(metrics);
    this.refreshPhasePlane(timelines);
  }

  private computeHandTrace(timeline: Timeline, window: { start: number; end: number }): HandTrace {
    const end = Math.min(computeFinishTime(timeline), window.end);
    const count = Math.max(1, Math.ceil((end - window.start) * TRACE_RATE));
    const times = Array.from({ length: count + 1 }, (_, index) =>
      Math.min(window.start + index / TRACE_RATE, end),
    );
    const offsets = computeChainOffsets(this.model);
    const states = times.map((time) => sampleTimeline(timeline, time).position);
    return {
      times,
      chains: this.model.chains.map((chain, chainIndex) =>
        states.map((joints) => {
          const start = at(offsets, chainIndex);
          return computeChainFrames(chain, joints.slice(start, start + chain.joints.length)).tool
            .position;
        }),
      ),
    };
  }

  private refreshCharts(): void {
    const joint = Number(getElement<HTMLSelectElement>('joint').value);
    const timelines = this.requireController().getTimelines();
    const window = this.computeViewWindow();
    const count = Math.ceil((window.end - window.start) * CHART_RATE);
    const times = Array.from(
      { length: count + 1 },
      (_, index) => window.start + index / CHART_RATE,
    );
    const states = timelines.map((timeline) => times.map((time) => sampleTimeline(timeline, time)));
    const theme = readTheme();
    const series = (pick: (index: number, stateIndex: number) => number | null) =>
      states.map((_, index) => ({
        label: at(SHORT_NAMES, index),
        color: at(theme.series, index),
        values: times.map((__, stateIndex) => pick(index, stateIndex)),
      }));
    const { velocity, acceleration, jerk } = this.model.limits;
    const jerkLimit = at(jerk ?? acceleration.map((value) => 10 * value), joint);
    this.charts.position.setData({
      times,
      series: series((index, k) => at(at(at(states, index), k).position, joint)),
    });
    this.charts.velocity.setData({
      times,
      series: series((index, k) => at(at(at(states, index), k).velocity, joint)),
      limit: at(velocity, joint),
      range: 1.25 * at(velocity, joint),
    });
    this.charts.acceleration.setData({
      times,
      series: series((index, k) => at(at(at(states, index), k).acceleration, joint)),
      limit: at(acceleration, joint),
      range: 1.6 * at(acceleration, joint),
    });
    this.charts.jerk.setData({
      times,
      series: series((index, k) => {
        if (k === 0) {
          return null;
        }
        const row = at(states, index);
        const change = at(at(row, k).acceleration, joint) - at(at(row, k - 1).acceleration, joint);
        return Math.max(-3 * jerkLimit, Math.min(3 * jerkLimit, change * CHART_RATE));
      }),
      limit: jerkLimit,
      range: 3.2 * jerkLimit,
    });
    this.visible.forEach((visible, index) => {
      Object.values(this.charts).forEach((chart) => chart.setSeriesVisible(index, visible));
    });
    const replanTimes = [
      ...new Set(
        timelines.flatMap((timeline) => timeline.slice(1).map((segment) => segment.startTime)),
      ),
    ];
    Object.values(this.charts).forEach((chart) => chart.setMarkers(replanTimes));
  }

  private refreshPhasePlane(timelines: readonly Timeline[]): void {
    const theme = readTheme();
    const curves = timelines.flatMap((timeline, index) => {
      const profile = timeline.at(-1)?.plan.phaseProfile;
      if (profile === undefined || !at(this.visible, index)) {
        return [];
      }
      const length = at(profile.grid, profile.grid.length - 1);
      return [
        {
          color: at(theme.series, index),
          positions: profile.grid.map((s) => s / length),
          speeds: profile.squaredSpeeds.map((value) => Math.sqrt(Math.max(value, 0))),
          ceiling: profile.maximumVelocityCurve.map((value) =>
            value >= 0 ? Math.sqrt(value) : NaN,
          ),
        },
      ];
    });
    drawPhasePlane(getElement<HTMLCanvasElement>('phase-plane'), curves);
  }

  private renderSummary(
    metrics: TimelineMetrics[],
    lags: (number | undefined)[] | undefined,
  ): void {
    const rows = (pick: (metric: TimelineMetrics, index: number) => number | undefined) =>
      metrics.map((metric, index) => ({
        label: at(SHORT_NAMES, index),
        color: getSeriesVariable(index),
        value: at(this.visible, index) ? pick(metric, index) : undefined,
      }));
    const specs: [string, BarChartSpec][] = [
      [
        'bar-finish',
        lags === undefined
          ? {
              title: 'Time to finish',
              hint: 'Shorter is faster. Time-optimal methods tie for first.',
              unit: 's',
              rows: rows((metric) => metric.finishTime),
            }
          : {
              title: 'Hand lag behind the operator',
              hint: `Mean distance from the hand to the latest command over the last ${HISTORY_WINDOW} s. Lower follows more closely.`,
              unit: 'mm',
              digits: 0,
              rows: rows((_, index) => lags[index]),
            },
      ],
      [
        'bar-compute',
        lags === undefined
          ? {
              title: 'Computation time, all plans',
              hint: 'Lower is better for replanning on the fly.',
              unit: 'ms',
              digits: 1,
              rows: rows((metric) => metric.computationTime),
            }
          : {
              title: 'Computation time per command',
              hint: `Must stay well under the ${CONTROL_PERIOD * 1000} ms command period.`,
              unit: 'ms',
              digits: 1,
              flagAbove: CONTROL_PERIOD * 1000,
              rows: rows((metric) => metric.meanComputationTime),
            },
      ],
      [
        'bar-velocity',
        {
          title: 'Peak velocity / limit',
          hint: '1.00 or less keeps every joint within its speed limit.',
          unit: '',
          reference: 1,
          flagAbove: 1.02,
          rows: rows((metric) => metric.velocityUsage),
        },
      ],
      [
        'bar-acceleration',
        {
          title: 'Peak acceleration / limit',
          hint: '1.00 or less is within the limit. Up to 1.05 comes from checking the limits only at grid points.',
          unit: '',
          reference: 1,
          flagAbove: 1.05,
          rows: rows((metric) => metric.accelerationUsage),
        },
      ],
      [
        'bar-jerk',
        {
          title: 'Peak jerk / limit, log scale',
          hint: 'Only the jerk-limited planner and min-jerk enforce this limit. Large values mean shaking.',
          unit: '',
          reference: 1,
          logarithmic: true,
          digits: 1,
          rows: rows((metric) => metric.jerkUsage),
        },
      ],
      [
        'bar-jump',
        {
          title: 'Velocity jump at a replan',
          hint: 'Should be 0. A jump is an instant change of speed that no motor can make.',
          unit: 'rad/s',
          flagAbove: 0.05,
          emptyText: 'Choose "Replan while moving" to measure this.',
          rows: rows((metric) => metric.velocityJump),
        },
      ],
    ];
    specs.forEach(([id, spec]) => renderBarChart(getElement(id), spec));
  }

  private renderStatus(metrics: TimelineMetrics[]): void {
    const failures = metrics.flatMap((metric, index) =>
      metric.errors.length === 0 ? [] : [`${at(SHORT_NAMES, index)}: ${at(metric.errors, 0)}`],
    );
    const status = getElement('status');
    status.hidden = failures.length === 0;
    status.textContent =
      failures.length === 0 ? '' : `Failed, holding still. ${failures.join('; ')}`;
  }

  private tick(now: number): void {
    const elapsed = Math.min((now - this.lastFrame) / 1000, 0.1);
    this.lastFrame = now;
    if (this.playing && !this.planning && this.controller !== undefined) {
      this.advance(elapsed * this.speed);
    }
    this.drawFrame();
    requestAnimationFrame((next) => this.tick(next));
  }

  /** Moves the clock forward and fires the scripted and automatic target changes. */
  private advance(step: number): void {
    const next = this.time + step;
    if (this.mode === 'teleop') {
      if (next >= this.nextControl) {
        this.time = this.nextControl;
        this.nextControl += CONTROL_PERIOD;
        void this.runTeleoperationCycle(this.time);
        return;
      }
      this.time = next;
      return;
    }
    if (this.scriptedSwitchPending && next >= SCRIPTED_SWITCH_TIME) {
      this.scriptedSwitchPending = false;
      this.time = SCRIPTED_SWITCH_TIME;
      void this.changeTarget(shiftTarget(this.settings));
      return;
    }
    const autoMove = getElement<HTMLInputElement>('auto-move').checked;
    if (autoMove && next >= this.nextAutoMove) {
      this.time = this.nextAutoMove;
      this.nextAutoMove += AUTO_MOVE_INTERVAL;
      void this.changeTarget(this.randomizeTarget());
      return;
    }
    this.time = next;
    if (!autoMove && this.time > this.finishTime + LOOP_PAUSE) {
      this.time = 0;
    }
  }

  private drawFrame(): void {
    const timelines = this.controller?.getTimelines() ?? [];
    if (timelines.length === 0) {
      return;
    }
    const joints = timelines.map((timeline) => sampleTimeline(timeline, this.time).position);
    const now = performance.now();
    if (
      this.teleoperation !== undefined &&
      now - this.lastSlowRefresh > TELEOPERATION_REFRESH_INTERVAL
    ) {
      this.lastSlowRefresh = now;
      this.refreshViews();
    }
    this.scene.render(joints, this.time);
    Object.values(this.charts).forEach((chart) => chart.setTime(this.time));
    getElement<HTMLInputElement>('time').value = this.time.toFixed(2);
    getElement('time-readout').textContent = `${this.time.toFixed(2)} s`;
  }

  /** Returns random target settings and shows them on the sliders. */
  private randomizeTarget(): FigureEightSettings {
    const settings: FigureEightSettings = {
      ...this.settings,
      offset: [pickBetween(-0.08, 0.05), pickBetween(-0.1, 0.1), pickBetween(-0.08, 0.1)],
      width: pickBetween(0.15, 0.38),
      height: pickBetween(0.08, 0.22),
      tilt: pickBetween(-0.7, 0.7),
    };
    this.writeSliders(settings);
    return settings;
  }

  private readSliders(): FigureEightSettings {
    const read = (id: string): number => Number(getElement<HTMLInputElement>(id).value);
    return {
      offset: [read('offset-x'), read('offset-y'), read('offset-z')],
      width: read('width'),
      height: read('height'),
      tilt: (read('tilt') * Math.PI) / 180,
      waypointCount: read('waypoints'),
    };
  }

  private writeSliders(settings: FigureEightSettings): void {
    const write = (id: string, value: number): void => {
      getElement<HTMLInputElement>(id).value = String(value);
    };
    write('offset-x', Number(settings.offset[0].toFixed(2)));
    write('offset-y', Number(settings.offset[1].toFixed(2)));
    write('offset-z', Number(settings.offset[2].toFixed(2)));
    write('width', Number(settings.width.toFixed(2)));
    write('height', Number(settings.height.toFixed(2)));
    write('tilt', Math.round((settings.tilt * 180) / Math.PI / 5) * 5);
    write('waypoints', settings.waypointCount);
    this.updateSliderOutputs();
  }

  private updateSliderOutputs(): void {
    document.querySelectorAll<HTMLLabelElement>('label.slider').forEach((label) => {
      const input = label.querySelector('input');
      const output = label.querySelector('output');
      if (input !== null && output !== null) {
        const suffix = input.id === 'tilt' ? '°' : input.id === 'waypoints' ? '' : ' m';
        output.textContent = `${input.value}${suffix}`;
      }
    });
  }

  private bindControls(): void {
    this.updateSliderOutputs();
    document.querySelectorAll<HTMLInputElement>('label.slider input').forEach((input) => {
      input.addEventListener('input', () => this.updateSliderOutputs());
      input.addEventListener('change', () => void this.changeTarget(this.readSliders()));
    });
    getElement('move-target').addEventListener(
      'click',
      () => void this.changeTarget(this.randomizeTarget()),
    );
    getElement('reset').addEventListener('click', () => {
      this.settings = DEFAULT_FIGURE_EIGHT;
      this.writeSliders(this.settings);
      void this.resetScenario();
    });
    document
      .querySelectorAll<HTMLInputElement>('input[name="robot"], input[name="scenario"]')
      .forEach((input) => input.addEventListener('change', () => void this.resetScenario()));
    getElement<HTMLSelectElement>('interval-count').addEventListener(
      'change',
      () => void this.resetScenario(),
    );
    document
      .querySelectorAll<HTMLInputElement>('input[name="view"]')
      .forEach((input) =>
        input.addEventListener('change', () => this.scene.setMode(readRadio('view') as ViewMode)),
      );
    getElement('joint').addEventListener('change', () => this.refreshCharts());
    getElement('show-jump').addEventListener('click', () =>
      this.showOnly(['TOPP-RA', 'TOTG', 'IPTP']),
    );
    getElement('show-all').addEventListener('click', () => this.showOnly(SHORT_NAMES));
    getElement('try-moving').addEventListener('click', () => {
      getElement<HTMLInputElement>('scenario-moving').checked = true;
      void this.resetScenario();
      getElement('viewport').scrollIntoView({ behavior: 'smooth', block: 'center' });
    });
    this.bindPlayback();
  }

  private bindPlayback(): void {
    const play = getElement<HTMLButtonElement>('play');
    play.addEventListener('click', () => {
      this.playing = !this.playing;
      play.textContent = this.playing ? 'Pause' : 'Play';
      play.setAttribute('aria-label', play.textContent);
    });
    getElement<HTMLInputElement>('time').addEventListener('input', (event) => {
      this.time = Number((event.target as HTMLInputElement).value);
    });
    getElement<HTMLSelectElement>('speed').addEventListener('change', (event) => {
      this.speed = Number((event.target as HTMLSelectElement).value);
    });
  }

  private populateJointSelect(): void {
    const select = getElement<HTMLSelectElement>('joint');
    const names = this.model.chains.flatMap((chain) => chain.joints.map((joint) => joint.name));
    select.replaceChildren(
      ...names.map((name, index) => {
        const option = document.createElement('option');
        option.value = String(index);
        option.textContent = `${index + 1}: ${name}`;
        return option;
      }),
    );
    select.value = this.model.hasHumanoidBody ? '3' : '1';
  }

  /** Shows only the named algorithms everywhere, as if their legend boxes were the only ones checked. */
  private showOnly(shortNames: readonly string[], refresh = true): void {
    document.querySelectorAll<HTMLInputElement>('#legend input').forEach((checkbox, index) => {
      const shown = shortNames.includes(at(SHORT_NAMES, index));
      checkbox.checked = shown;
      this.visible[index] = shown;
      this.scene.setVisible(index, shown);
    });
    if (refresh) {
      this.refreshViews();
    }
  }

  private buildLegend(): void {
    const legend = getElement('legend');
    NAMES.forEach((name, index) => {
      const label = document.createElement('label');
      const checkbox = document.createElement('input');
      checkbox.type = 'checkbox';
      checkbox.checked = at(this.visible, index);
      checkbox.addEventListener('change', () => {
        this.visible[index] = checkbox.checked;
        this.scene.setVisible(index, checkbox.checked);
        if (this.controller !== undefined) {
          this.refreshViews();
        }
      });
      const badge = at(ALGORITHM_NOTES, index).restOnly
        ? '<span class="badge">rest start only</span>'
        : '';
      label.append(checkbox);
      label.insertAdjacentHTML(
        'beforeend',
        `<span class="swatch" style="background:${getSeriesVariable(index)}"></span>${name}${badge}`,
      );
      legend.append(label);
    });
  }

  /** Fills the plain-language table that rates every algorithm on five questions. */
  private buildComparison(): void {
    const cell = (rated: RatedCell): string =>
      `<td><span class="rating rating-${rated.rating}">${RATING_MARKS[rated.rating]}</span> ${rated.text}</td>`;
    const header =
      '<tr><th>Algorithm</th><th>In one sentence</th><th>Speed</th><th>Smoothness</th>' +
      '<th>Stays within limits</th><th>When replanning mid-motion</th><th>Compute time</th>' +
      '<th>Teleoperation</th></tr>';
    const rows = ALGORITHM_NOTES.map(
      (note, index) =>
        `<tr><th scope="row"><span class="swatch" style="background:${getSeriesVariable(index)}"></span> ${linkToPage(note.shortName, index)}</th>` +
        `<td class="plain">${note.plain}</td>${cell(note.speed)}${cell(note.smoothness)}` +
        `${cell(note.limits)}${cell(note.replan)}${cell(note.compute)}${cell(note.teleoperation)}</tr>`,
    );
    getElement('comparison-table').innerHTML = header + rows.join('');
  }

  private buildNotes(): void {
    const header = '<tr><th>Short name</th><th>Full name</th><th>How it works</th></tr>';
    const rows = ALGORITHM_NOTES.map(
      (note, index) =>
        `<tr><td><span class="swatch" style="background:${getSeriesVariable(index)}"></span> ${linkToPage(note.shortName, index)}</td>` +
        `<td>${note.fullName}</td><td>${note.detail} ${linkToPage('How it works →', index)}</td></tr>`,
    );
    getElement('notes').innerHTML = header + rows.join('');
  }
}
