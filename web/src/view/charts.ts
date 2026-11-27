/** Time-series charts with a playback cursor, built on uPlot. */

import uPlot, { type AlignedData, type Options } from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { at } from '../timeparam/vector';
import { readTheme, type Theme } from './theme';

/** Returns uPlot axis colors for the current theme. */
function buildAxisStyle(theme: Theme) {
  return {
    stroke: theme.inkMuted,
    grid: { stroke: theme.hairline, width: 1 },
    ticks: { stroke: theme.axis, width: 1 },
    font: '11px system-ui, sans-serif',
  };
}

export interface ChartSeries {
  readonly label: string;
  readonly color: string;
  /** One value per time sample; null hides the point. */
  readonly values: (number | null)[];
}

export interface ChartData {
  readonly times: number[];
  readonly series: readonly ChartSeries[];
  /** Symmetric limit drawn as dashed lines at +limit and -limit; none when unset. */
  readonly limit?: number;
  /** Visible y range [-range, range], clipping values beyond it; fits the data when unset. */
  readonly range?: number;
}

/** Returns the y range of the series with a little headroom, for charts without a limit. */
function fitRange(series: readonly ChartSeries[]): [number, number] {
  const values = series.flatMap((entry) =>
    entry.values.filter((value): value is number => value !== null),
  );
  const lower = Math.min(...values);
  const upper = Math.max(...values);
  const margin = Math.max(0.05 * (upper - lower), 1e-3);
  return values.length === 0 ? [-1, 1] : [lower - margin, upper + margin];
}

/** One chart with a vertical line that follows the playback time. */
export class TimeChart {
  private plot: uPlot | undefined;
  private readonly cursor = document.createElement('div');
  private hidden: boolean[] = [];
  private markers: HTMLDivElement[] = [];

  constructor(
    private readonly container: HTMLElement,
    private readonly unit: string,
  ) {
    this.cursor.className = 'play-cursor';
    new ResizeObserver(() => this.plot?.setSize(this.measure())).observe(container);
  }

  private measure(): { width: number; height: number } {
    return { width: Math.max(this.container.clientWidth, 200), height: 190 };
  }

  setData(data: ChartData): void {
    const theme = readTheme();
    const axisStyle = buildAxisStyle(theme);
    const limitColor = theme.inkMuted;
    const { limit, range } = data;
    // The limit series stay even without a limit, since the legend CSS hides
    // the last two entries.
    const aligned: AlignedData = [
      data.times,
      ...data.series.map((series) => series.values),
      data.times.map(() => (limit === undefined ? null : limit)),
      data.times.map(() => (limit === undefined ? null : -limit)),
    ];
    const options: Options = {
      ...this.measure(),
      legend: { show: true, live: true },
      cursor: { drag: { x: false, y: false }, points: { size: 5 } },
      scales: {
        x: { time: false },
        y: { range: range === undefined ? fitRange(data.series) : [-range, range] },
      },
      axes: [
        { ...axisStyle, label: 'time (s)', labelSize: 16, labelFont: axisStyle.font },
        { ...axisStyle, label: this.unit, labelSize: 16, labelFont: axisStyle.font, size: 50 },
      ],
      series: [
        { label: 't', value: (_, value) => (value === null ? '' : `${value.toFixed(2)} s`) },
        ...data.series.map((series, index) => ({
          label: series.label,
          stroke: series.color,
          width: 1.5,
          show: !this.hidden[index],
          value: (_: uPlot, value: number | null) => (value === null ? '' : value.toFixed(2)),
        })),
        { label: 'limit', stroke: limitColor, width: 1, dash: [4, 4], points: { show: false } },
        { label: '', stroke: limitColor, width: 1, dash: [4, 4], points: { show: false } },
      ],
    };
    this.plot?.destroy();
    this.plot = new uPlot(options, aligned, this.container);
    this.plot.over.append(this.cursor);
  }

  /** Draws a dashed vertical line at each replan time (s). */
  setMarkers(times: readonly number[]): void {
    this.markers.forEach((marker) => marker.remove());
    const plot = this.plot;
    if (plot === undefined) {
      return;
    }
    this.markers = times.map((time) => {
      const marker = document.createElement('div');
      marker.className = 'replan-marker';
      marker.title = `replan at ${time.toFixed(2)} s`;
      marker.style.left = `${plot.valToPos(time, 'x')}px`;
      plot.over.append(marker);
      return marker;
    });
  }

  setSeriesVisible(index: number, visible: boolean): void {
    this.hidden[index] = !visible;
    this.plot?.setSeries(index + 1, { show: visible });
  }

  setTime(time: number): void {
    if (this.plot === undefined) {
      return;
    }
    this.cursor.style.left = `${this.plot.valToPos(time, 'x')}px`;
  }
}

export interface PhaseCurve {
  readonly color: string;
  /** Path position normalized to [0, 1]. */
  readonly positions: number[];
  readonly speeds: number[];
  readonly ceiling: number[];
}

/** Draws path speed against path position, with each MVC dashed. */
export function drawPhasePlane(canvas: HTMLCanvasElement, curves: readonly PhaseCurve[]): void {
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  canvas.width = width * ratio;
  canvas.height = height * ratio;
  const context = canvas.getContext('2d');
  if (context === null) {
    return;
  }
  context.scale(ratio, ratio);
  context.clearRect(0, 0, width, height);
  const margin = { left: 58, right: 10, top: 10, bottom: 30 };
  const plotWidth = width - margin.left - margin.right;
  const plotHeight = height - margin.top - margin.bottom;
  const peak = Math.max(0.1, ...curves.flatMap((curve) => curve.speeds)) * 1.25;
  const toX = (position: number): number => margin.left + position * plotWidth;
  const toY = (speed: number): number =>
    margin.top + plotHeight * (1 - Math.min(speed, peak) / peak);
  const theme = readTheme();
  context.strokeStyle = theme.hairline;
  context.fillStyle = theme.inkMuted;
  context.font = '11px system-ui, sans-serif';
  for (let tick = 0; tick <= 4; tick++) {
    const y = toY((peak * tick) / 4);
    context.beginPath();
    context.moveTo(margin.left, y);
    context.lineTo(width - margin.right, y);
    context.stroke();
    context.fillText(((peak * tick) / 4).toFixed(2), 22, y + 4);
  }
  context.fillText(
    'progress along the path (0 = start, 1 = end)',
    margin.left + plotWidth / 2 - 110,
    height - 8,
  );
  context.save();
  context.translate(12, margin.top + plotHeight / 2 + 70);
  context.rotate(-Math.PI / 2);
  context.fillText('path speed (rad/s along the path)', 0, 0);
  context.restore();
  for (const curve of curves) {
    context.strokeStyle = curve.color;
    context.lineWidth = 1;
    context.setLineDash([3, 3]);
    traceCurve(context, curve.positions, curve.ceiling, toX, toY);
    context.setLineDash([]);
    context.lineWidth = 2;
    traceCurve(context, curve.positions, curve.speeds, toX, toY);
  }
}

function traceCurve(
  context: CanvasRenderingContext2D,
  positions: number[],
  values: number[],
  toX: (value: number) => number,
  toY: (value: number) => number,
): void {
  context.beginPath();
  let started = false;
  positions.forEach((position, index) => {
    const value = at(values, index);
    if (!Number.isFinite(value)) {
      started = false;
      return;
    }
    if (started) {
      context.lineTo(toX(position), toY(value));
    } else {
      context.moveTo(toX(position), toY(value));
      started = true;
    }
  });
  context.stroke();
}

export interface BarRow {
  readonly label: string;
  readonly color: string;
  /** Undefined shows "n/a", for a metric that does not apply. */
  readonly value: number | undefined;
}

export interface BarChartSpec {
  readonly title: string;
  /** One line that says what a good value looks like. */
  readonly hint: string;
  /** Values above this get an "over limit" flag. */
  readonly flagAbove?: number;
  /** Shown instead of the bars when no row has a value. */
  readonly emptyText?: string;
  readonly unit: string;
  readonly rows: readonly BarRow[];
  /** Draws a reference line, such as the limit at 1.0. */
  readonly reference?: number;
  readonly logarithmic?: boolean;
  readonly digits?: number;
}

/** Renders a small horizontal bar chart as HTML. */
export function renderBarChart(container: HTMLElement, spec: BarChartSpec): void {
  const values = spec.rows.flatMap((row) => (row.value === undefined ? [] : [row.value]));
  const heading = `<h3>${spec.title}</h3><p class="bar-hint">${spec.hint}</p>`;
  if (values.length === 0 && spec.emptyText !== undefined) {
    container.innerHTML = `${heading}<p class="bar-empty">${spec.emptyText}</p>`;
    return;
  }
  const scaleValue = (value: number): number =>
    spec.logarithmic ? Math.log10(Math.max(value, 1e-3)) + 3 : value;
  const largest = Math.max(
    1e-9,
    ...values.map(scaleValue),
    spec.reference === undefined ? 0 : scaleValue(spec.reference),
  );
  const rows = spec.rows
    .map((row) => {
      const width = row.value === undefined ? 0 : (100 * scaleValue(row.value)) / largest;
      const text =
        row.value === undefined ? 'n/a' : `${row.value.toFixed(spec.digits ?? 2)} ${spec.unit}`;
      const flagged =
        spec.flagAbove !== undefined && row.value !== undefined && row.value > spec.flagAbove;
      const flag = flagged ? '<span class="bar-flag">▲ over</span>' : '';
      return `<div class="bar-row" title="${row.label}: ${text}">
        <span class="bar-label">${row.label}</span>
        <span class="bar-track"><span class="bar-fill" style="width:${width}%;background:${row.color}"></span></span>
        <span class="bar-value">${flag}${text}</span></div>`;
    })
    .join('');
  const reference =
    spec.reference === undefined
      ? ''
      : `<span class="bar-reference" style="left:calc(var(--label-width) + (100% - var(--label-width) - var(--value-width)) * ${scaleValue(spec.reference) / largest})"></span>`;
  container.innerHTML = `${heading}<div class="bar-body">${reference}${rows}</div>`;
}
