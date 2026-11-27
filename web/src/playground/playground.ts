/** Wires the two-joint playground: waypoint canvas, limit sliders, charts, and summary bars. */

import { buildAlgorithms } from '../timeparam';
import { at, type Matrix } from '../timeparam/vector';
import { renderBarChart, TimeChart } from '../view/charts';
import { ALGORITHM_NOTES } from '../view/palette';
import { getSeriesVariable, readTheme, watchTheme } from '../view/theme';
import { JointSpaceView } from './jointSpaceView';
import {
  computePeakUsage,
  DEFAULT_PLAYGROUND_LIMITS,
  DEFAULT_PLAYGROUND_WAYPOINTS,
  insertWaypoint,
  moveWaypoint,
  PLAYGROUND_SAMPLE_RATE,
  removeWaypoint,
  runPlayground,
  sampleRun,
  type PlaygroundLimits,
  type PlaygroundRun,
} from './model';

type LimitKey = keyof PlaygroundLimits;

interface LimitSpec {
  readonly key: LimitKey;
  readonly label: string;
  readonly unit: string;
  readonly min: number;
  readonly max: number;
  readonly step: number;
}

const LIMIT_SPECS: readonly LimitSpec[] = [
  { key: 'velocity', label: 'Velocity', unit: 'rad/s', min: 0.2, max: 3, step: 0.1 },
  { key: 'acceleration', label: 'Acceleration', unit: 'rad/s²', min: 0.5, max: 10, step: 0.5 },
  { key: 'jerk', label: 'Jerk', unit: 'rad/s³', min: 2, max: 100, step: 1 },
];
const JOINT_COUNT = 2;
/** A coarser grid than the main demo keeps a full replan near 60 ms, fast enough to drag. */
const ALGORITHM_SETTINGS = { intervalCount: 100, waypointSampleCount: 50 };
const MARK_INTERVAL = 0.25;
/** Pause (s) at the end before the playback loops. */
const LOOP_PAUSE = 1.0;
const SHORT_NAMES = ALGORITHM_NOTES.map((note) => note.shortName);

function getElement<T extends HTMLElement>(id: string): T {
  const element = document.getElementById(id);
  if (element === null) {
    throw new Error(`missing element #${id}`);
  }
  return element as T;
}

export class Playground {
  private readonly algorithms = buildAlgorithms(ALGORITHM_SETTINGS);
  private waypoints: Matrix = DEFAULT_PLAYGROUND_WAYPOINTS;
  private limits: PlaygroundLimits = DEFAULT_PLAYGROUND_LIMITS;
  private runs: PlaygroundRun[] = [];
  private readonly visible = SHORT_NAMES.map(() => true);
  private time = 0;
  private playing = true;
  private onScreen = false;
  private replanPending = true;
  private lastFrame = performance.now();
  private readonly view: JointSpaceView;
  private readonly charts: Record<'velocity' | 'acceleration' | 'jerk', TimeChart>;

  constructor() {
    this.view = new JointSpaceView(getElement('playground-canvas'), {
      insert: insertWaypoint,
      move: moveWaypoint,
      remove: removeWaypoint,
      onChange: (waypoints) => {
        this.waypoints = waypoints;
        this.replanPending = true;
      },
    });
    this.charts = {
      velocity: new TimeChart(getElement('playground-chart-velocity'), 'rad/s'),
      acceleration: new TimeChart(getElement('playground-chart-acceleration'), 'rad/s²'),
      jerk: new TimeChart(getElement('playground-chart-jerk'), 'rad/s³'),
    };
    this.buildLegend();
    this.buildLimitSliders();
    this.bindControls();
    watchTheme(() => this.refreshResults());
    new IntersectionObserver(([entry]) => {
      this.onScreen = entry?.isIntersecting ?? false;
    }).observe(getElement('playground'));
  }

  start(): void {
    requestAnimationFrame((now) => this.tick(now));
  }

  /** Replans at most once per frame, however many pointer events arrived. */
  private tick(now: number): void {
    const step = Math.min((now - this.lastFrame) / 1000, 0.1);
    this.lastFrame = now;
    if (this.onScreen || this.runs.length === 0) {
      if (this.replanPending) {
        this.replanPending = false;
        this.runs = runPlayground(this.algorithms, this.waypoints, this.limits);
        this.refreshResults();
      }
      this.advance(step);
    }
    requestAnimationFrame((next) => this.tick(next));
  }

  private computeEndTime(): number {
    const durations = this.runs
      .filter((run, index) => at(this.visible, index) && run.error === undefined)
      .map((run) => run.duration);
    return Math.max(0, ...durations);
  }

  private advance(step: number): void {
    if (this.playing) {
      const endTime = this.computeEndTime();
      const next = this.time + step;
      this.time = next > endTime + LOOP_PAUSE ? 0 : next;
    }
    const shownTime = Math.min(this.time, this.computeEndTime());
    getElement('playground-time').textContent = `${shownTime.toFixed(2)} s`;
    Object.values(this.charts).forEach((chart) => chart.setTime(shownTime));
    this.drawScene();
  }

  private drawScene(): void {
    const theme = readTheme();
    this.view.setScene({
      waypoints: this.waypoints,
      layers: this.runs.map((run, index) => ({
        run,
        color: at(theme.series, index),
        visible: at(this.visible, index),
      })),
      time: this.time,
      markInterval: getElement<HTMLInputElement>('playground-marks').checked
        ? MARK_INTERVAL
        : undefined,
      theme,
    });
  }

  private refreshResults(): void {
    if (this.runs.length === 0) {
      return;
    }
    this.refreshCharts();
    this.renderBars();
    this.drawScene();
  }

  private refreshCharts(): void {
    const joint = Number(getElement<HTMLSelectElement>('playground-joint').value);
    const endTime = this.computeEndTime();
    const count = Math.max(1, Math.ceil(endTime * PLAYGROUND_SAMPLE_RATE));
    const times = Array.from({ length: count + 1 }, (_, index) => (index / count) * endTime);
    const theme = readTheme();
    const states = this.runs.map((run) => times.map((time) => sampleRun(run, time)));
    const series = (pick: (runIndex: number, timeIndex: number) => number | null) =>
      this.runs.map((_, runIndex) => ({
        label: at(SHORT_NAMES, runIndex),
        color: at(theme.series, runIndex),
        values: times.map((__, timeIndex) => pick(runIndex, timeIndex)),
      }));
    const readAcceleration = (runIndex: number, timeIndex: number): number | null => {
      const state = states[runIndex]?.[timeIndex];
      const ended = state !== undefined && times[timeIndex]! > at(this.runs, runIndex).duration;
      return state === undefined || ended ? 0 : at(state.acceleration, joint);
    };
    const velocityLimit = at(this.limits.velocity, joint);
    const accelerationLimit = at(this.limits.acceleration, joint);
    const jerkLimit = at(this.limits.jerk, joint);
    const timeStep = endTime / count;
    this.charts.velocity.setData({
      times,
      series: series((runIndex, timeIndex) => {
        const state = states[runIndex]?.[timeIndex];
        return state === undefined ? null : at(state.velocity, joint);
      }),
      limit: velocityLimit,
      range: 1.25 * velocityLimit,
    });
    this.charts.acceleration.setData({
      times,
      series: series(readAcceleration),
      limit: accelerationLimit,
      range: 1.6 * accelerationLimit,
    });
    this.charts.jerk.setData({
      times,
      series: series((runIndex, timeIndex) => {
        const current = readAcceleration(runIndex, timeIndex);
        const previous = timeIndex === 0 ? null : readAcceleration(runIndex, timeIndex - 1);
        if (current === null || previous === null) {
          return null;
        }
        const jerk = (current - previous) / timeStep;
        return Math.max(-3 * jerkLimit, Math.min(3 * jerkLimit, jerk));
      }),
      limit: jerkLimit,
      range: 3.2 * jerkLimit,
    });
    this.visible.forEach((visible, index) =>
      Object.values(this.charts).forEach((chart) => chart.setSeriesVisible(index, visible)),
    );
  }

  private renderBars(): void {
    const rows = (pick: (run: PlaygroundRun) => number) =>
      this.runs.flatMap((run, index) =>
        at(this.visible, index)
          ? [
              {
                label: at(SHORT_NAMES, index),
                color: getSeriesVariable(index),
                value: run.error === undefined ? pick(run) : undefined,
              },
            ]
          : [],
      );
    const failures = this.runs.flatMap((run, index) =>
      run.error === undefined ? [] : [`${at(SHORT_NAMES, index)} found no plan: ${run.error}.`],
    );
    const failureText = getElement('playground-failures');
    failureText.hidden = failures.length === 0;
    failureText.textContent = failures.join(' ');
    renderBarChart(getElement('playground-bar-finish'), {
      title: 'Time to the last waypoint',
      hint: 'Shorter is faster. n/a means the algorithm found no plan.',
      unit: 's',
      rows: rows((run) => run.duration),
    });
    renderBarChart(getElement('playground-bar-usage'), {
      title: 'Peak velocity or acceleration ÷ limit',
      hint: '1.00 uses the full limit; above 1.00 breaks it.',
      unit: '',
      flagAbove: 1.01,
      reference: 1,
      rows: rows((run) => {
        const usage = computePeakUsage(run, this.limits);
        return Math.max(usage.velocity, usage.acceleration);
      }),
    });
  }

  private buildLegend(): void {
    const legend = getElement('playground-legend');
    SHORT_NAMES.forEach((name, index) => {
      const label = document.createElement('label');
      const checkbox = document.createElement('input');
      checkbox.type = 'checkbox';
      checkbox.checked = at(this.visible, index);
      checkbox.addEventListener('change', () => {
        this.visible[index] = checkbox.checked;
        this.refreshResults();
      });
      label.append(checkbox);
      label.insertAdjacentHTML(
        'beforeend',
        `<span class="swatch" style="background:${getSeriesVariable(index)}"></span>${name}`,
      );
      legend.append(label);
    });
  }

  private buildLimitSliders(): void {
    const header = Array.from(
      { length: JOINT_COUNT },
      (_, joint) => `<span class="limit-head">Joint ${joint + 1}</span>`,
    ).join('');
    const rows = LIMIT_SPECS.map((spec) => {
      const inputs = Array.from(
        { length: JOINT_COUNT },
        (_, joint) =>
          `<label class="limit-cell"><input type="range" data-key="${spec.key}" data-joint="${joint}"` +
          ` min="${spec.min}" max="${spec.max}" step="${spec.step}"` +
          ` aria-label="${spec.label} limit of joint ${joint + 1}" /><output></output></label>`,
      ).join('');
      return `<span class="limit-name">${spec.label}<small>${spec.unit}</small></span>${inputs}`;
    }).join('');
    getElement('playground-limits').innerHTML = `<span></span>${header}${rows}`;
    this.writeLimitSliders();
  }

  private listLimitInputs(): HTMLInputElement[] {
    return [...document.querySelectorAll<HTMLInputElement>('#playground-limits input')];
  }

  private writeLimitSliders(): void {
    this.listLimitInputs().forEach((input) => {
      const value = at(this.limits[input.dataset.key as LimitKey], Number(input.dataset.joint));
      input.value = String(value);
      const output = input.nextElementSibling;
      if (output !== null) {
        output.textContent = value.toFixed(1);
      }
    });
  }

  private changeLimit(input: HTMLInputElement): void {
    const key = input.dataset.key as LimitKey;
    const linked = getElement<HTMLInputElement>('playground-link').checked;
    const value = Number(input.value);
    const values = this.limits[key].map((current, joint) =>
      linked || joint === Number(input.dataset.joint) ? value : current,
    );
    this.limits = { ...this.limits, [key]: values };
    this.writeLimitSliders();
    this.replanPending = true;
  }

  private bindControls(): void {
    this.listLimitInputs().forEach((input) =>
      input.addEventListener('input', () => this.changeLimit(input)),
    );
    const play = getElement<HTMLButtonElement>('playground-play');
    play.addEventListener('click', () => {
      this.playing = !this.playing;
      play.textContent = this.playing ? 'Pause' : 'Play';
      play.setAttribute('aria-label', play.textContent);
    });
    getElement('playground-reset').addEventListener('click', () => {
      this.waypoints = DEFAULT_PLAYGROUND_WAYPOINTS;
      this.limits = DEFAULT_PLAYGROUND_LIMITS;
      this.writeLimitSliders();
      this.replanPending = true;
    });
    getElement('playground-marks').addEventListener('change', () => this.drawScene());
    getElement('playground-joint').addEventListener('change', () => this.refreshCharts());
  }
}
