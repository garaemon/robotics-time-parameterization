/** Velocity, acceleration, and jerk chart data of one joint for a few runs. */

import { at } from '../timeparam/vector';
import type { ChartData } from '../view/charts';
import {
  PLAYGROUND_SAMPLE_RATE,
  sampleRun,
  type PlaygroundLimits,
  type PlaygroundRun,
} from './model';

export interface ProfileEntry {
  readonly label: string;
  readonly color: string;
  readonly run: PlaygroundRun;
}

export interface ProfileChartData {
  readonly velocity: ChartData;
  readonly acceleration: ChartData;
  readonly jerk: ChartData;
}

/** Jerk beyond this multiple of its limit is clipped, so one spike cannot flatten the chart. */
const JERK_CLIP = 3;

function findLongestDuration(entries: readonly ProfileEntry[]): number {
  const durations = entries
    .filter((entry) => entry.run.error === undefined)
    .map((entry) => entry.run.duration);
  return Math.max(0, ...durations);
}

/**
 * Returns chart data on a shared time axis that ends at `endTime` (s), or with the longest run.
 *
 * A run that ends early holds its last position at rest. Jerk is the finite
 * difference of the sampled acceleration, since most runs do not define it.
 */
export function buildProfileChartData(
  entries: readonly ProfileEntry[],
  limits: PlaygroundLimits,
  joint: number,
  endTime = findLongestDuration(entries),
): ProfileChartData {
  const count = Math.max(1, Math.ceil(endTime * PLAYGROUND_SAMPLE_RATE));
  const timeStep = endTime / count;
  const times = Array.from({ length: count + 1 }, (_, index) => index * timeStep);
  const states = entries.map((entry) => times.map((time) => sampleRun(entry.run, time)));
  const buildSeries = (pick: (entryIndex: number, timeIndex: number) => number | null) =>
    entries.map((entry, entryIndex) => ({
      label: entry.label,
      color: entry.color,
      values: times.map((_, timeIndex) => pick(entryIndex, timeIndex)),
    }));
  const readVelocity = (entryIndex: number, timeIndex: number): number | null => {
    const state = states[entryIndex]?.[timeIndex];
    return state === undefined ? null : at(state.velocity, joint);
  };
  const readAcceleration = (entryIndex: number, timeIndex: number): number | null => {
    const state = states[entryIndex]?.[timeIndex];
    if (state === undefined) {
      return null;
    }
    const ended = at(times, timeIndex) > at(entries, entryIndex).run.duration;
    return ended ? 0 : at(state.acceleration, joint);
  };
  const jerkLimit = at(limits.jerk, joint);
  const readJerk = (entryIndex: number, timeIndex: number): number | null => {
    const current = readAcceleration(entryIndex, timeIndex);
    const previous = timeIndex === 0 ? null : readAcceleration(entryIndex, timeIndex - 1);
    if (current === null || previous === null) {
      return null;
    }
    const clip = JERK_CLIP * jerkLimit;
    return Math.max(-clip, Math.min(clip, (current - previous) / timeStep));
  };
  const velocityLimit = at(limits.velocity, joint);
  const accelerationLimit = at(limits.acceleration, joint);
  return {
    velocity: {
      times,
      series: buildSeries(readVelocity),
      limit: velocityLimit,
      range: 1.25 * velocityLimit,
    },
    acceleration: {
      times,
      series: buildSeries(readAcceleration),
      limit: accelerationLimit,
      range: 1.6 * accelerationLimit,
    },
    jerk: {
      times,
      series: buildSeries(readJerk),
      limit: jerkLimit,
      range: (JERK_CLIP + 0.2) * jerkLimit,
    },
  };
}
