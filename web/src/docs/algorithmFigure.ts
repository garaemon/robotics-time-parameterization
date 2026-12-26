/** Live figures of one algorithm against TOPP-RA, the time-optimal reference. */

import { JointSpaceView } from '../playground/jointSpaceView';
import {
  DEFAULT_PLAYGROUND_LIMITS,
  DEFAULT_PLAYGROUND_WAYPOINTS,
  insertWaypoint,
  moveWaypoint,
  removeWaypoint,
  runPlayground,
  type PlaygroundRun,
} from '../playground/model';
import { buildProfileChartData } from '../playground/profileCharts';
import { buildAlgorithms } from '../timeparam';
import type { TimeParameterizer } from '../timeparam/problem';
import { at, type Matrix } from '../timeparam/vector';
import { drawPhasePlane, TimeChart, type PhaseCurve } from '../view/charts';
import { readTheme, watchTheme } from '../view/theme';

const REFERENCE_NAME = 'TOPP-RA';
/** The same grid as the playground, so a drag replans within a frame. */
const ALGORITHM_SETTINGS = { intervalCount: 100, waypointSampleCount: 50 };
const MARK_INTERVAL = 0.25;
const LOOP_PAUSE = 1.0;

export interface FigureElements {
  readonly canvas: HTMLCanvasElement;
  readonly phasePlane: HTMLCanvasElement;
  readonly phaseNote: HTMLElement;
  readonly velocity: HTMLElement;
  readonly acceleration: HTMLElement;
  readonly jerk: HTMLElement;
  readonly time: HTMLElement;
  readonly reset: HTMLElement;
  readonly joint: HTMLSelectElement;
}

interface Subject {
  readonly label: string;
  readonly algorithm: TimeParameterizer;
  /** True for the reference, which is drawn in a muted color. */
  readonly reference: boolean;
}

/** Returns the algorithm of `shortName`, plus TOPP-RA unless it is TOPP-RA itself. */
function pickSubjects(shortNames: readonly string[], index: number): Subject[] {
  const algorithms = buildAlgorithms(ALGORITHM_SETTINGS);
  const subject = {
    label: at(shortNames, index),
    algorithm: at(algorithms, index),
    reference: false,
  };
  const referenceIndex = shortNames.indexOf(REFERENCE_NAME);
  return referenceIndex === index
    ? [subject]
    : [
        subject,
        { label: REFERENCE_NAME, algorithm: at(algorithms, referenceIndex), reference: true },
      ];
}

function convertToPhaseCurve(run: PlaygroundRun, color: string): PhaseCurve[] {
  const profile = run.phaseProfile;
  if (profile === undefined) {
    return [];
  }
  const length = at(profile.grid, profile.grid.length - 1);
  return [
    {
      color,
      positions: profile.grid.map((s) => s / length),
      speeds: profile.squaredSpeeds.map((value) => Math.sqrt(Math.max(value, 0))),
      ceiling: (profile.maximumVelocityCurve ?? profile.grid.map(() => NaN)).map((value) =>
        value >= 0 ? Math.sqrt(value) : NaN,
      ),
    },
  ];
}

export class AlgorithmFigure {
  private readonly subjects: Subject[];
  private waypoints: Matrix = DEFAULT_PLAYGROUND_WAYPOINTS;
  private runs: PlaygroundRun[] = [];
  private replanPending = true;
  private time = 0;
  private lastFrame = performance.now();
  private readonly view: JointSpaceView;
  private readonly charts: TimeChart[];

  constructor(
    private readonly elements: FigureElements,
    shortNames: readonly string[],
    /** Index of the algorithm in buildAlgorithms(), which also picks its series color. */
    private readonly index: number,
  ) {
    this.subjects = pickSubjects(shortNames, index);
    this.view = new JointSpaceView(elements.canvas, {
      insert: insertWaypoint,
      move: moveWaypoint,
      remove: removeWaypoint,
      onChange: (waypoints) => {
        this.waypoints = waypoints;
        this.replanPending = true;
      },
    });
    this.charts = [
      new TimeChart(elements.velocity, 'rad/s'),
      new TimeChart(elements.acceleration, 'rad/s²'),
      new TimeChart(elements.jerk, 'rad/s³'),
    ];
    elements.reset.addEventListener('click', () => {
      this.waypoints = DEFAULT_PLAYGROUND_WAYPOINTS;
      this.replanPending = true;
    });
    elements.joint.addEventListener('change', () => this.refreshResults());
    watchTheme(() => this.refreshResults());
  }

  start(): void {
    requestAnimationFrame((now) => this.tick(now));
  }

  private readColors(): string[] {
    const theme = readTheme();
    return this.subjects.map((subject) =>
      subject.reference ? theme.inkMuted : at(theme.series, this.index),
    );
  }

  private tick(now: number): void {
    const step = Math.min((now - this.lastFrame) / 1000, 0.1);
    this.lastFrame = now;
    if (this.replanPending) {
      this.replanPending = false;
      this.runs = runPlayground(
        this.subjects.map((subject) => subject.algorithm),
        this.waypoints,
        DEFAULT_PLAYGROUND_LIMITS,
      );
      this.refreshResults();
    }
    const endTime = Math.max(0, ...this.runs.map((run) => run.duration).filter(Number.isFinite));
    const next = this.time + step;
    this.time = next > endTime + LOOP_PAUSE ? 0 : next;
    const shownTime = Math.min(this.time, endTime);
    this.elements.time.textContent = `${shownTime.toFixed(2)} s`;
    this.charts.forEach((chart) => chart.setTime(shownTime));
    this.drawScene();
    requestAnimationFrame((later) => this.tick(later));
  }

  private drawScene(): void {
    const colors = this.readColors();
    this.view.setScene({
      waypoints: this.waypoints,
      layers: this.runs.map((run, index) => ({ run, color: at(colors, index), visible: true })),
      time: this.time,
      markInterval: MARK_INTERVAL,
      theme: readTheme(),
    });
  }

  private refreshResults(): void {
    if (this.runs.length === 0) {
      return;
    }
    const colors = this.readColors();
    const entries = this.runs.map((run, index) => ({
      label: `${at(this.subjects, index).label}${run.error === undefined ? '' : ' (failed)'}`,
      color: at(colors, index),
      run,
    }));
    const data = buildProfileChartData(
      entries,
      DEFAULT_PLAYGROUND_LIMITS,
      Number(this.elements.joint.value),
    );
    at(this.charts, 0).setData(data.velocity);
    at(this.charts, 1).setData(data.acceleration);
    at(this.charts, 2).setData(data.jerk);
    const curves = this.runs.flatMap((run, index) => convertToPhaseCurve(run, at(colors, index)));
    drawPhasePlane(this.elements.phasePlane, curves);
    const subjectRun = at(this.runs, 0);
    this.elements.phaseNote.hidden =
      subjectRun.phaseProfile !== undefined || subjectRun.error !== undefined;
    this.drawScene();
  }
}
