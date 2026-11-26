/** TOPP-RA (Pham and Pham, 2018), ported from reachability.py. */

import {
  addTargetInterval,
  buildIntervalLines,
  computeControlBound,
  computeFeasibleInterval,
  EMPTY_INTERVAL,
  isEmpty,
  type Interval,
} from '../phasePlane';
import {
  getStartVelocity,
  readClock,
  resolvePath,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import { at, clamp, createFilled, type Vector } from '../vector';
import {
  buildProfileResult,
  computeInitialSquaredSpeed,
  discretizeProblem,
  type DiscretizedProblem,
} from './pathBased';

export class ReachabilityAnalysis implements TimeParameterizer {
  readonly name = 'TOPP-RA';

  constructor(private readonly intervalCount = 400) {}

  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const discretized = discretizeProblem(resolvePath(problem), problem.limits, this.intervalCount);
    const sets = computeControllableSets(discretized, 0);
    const initialValue = clipToControllable(
      at(sets, 0),
      computeInitialSquaredSpeed(discretized.path, getStartVelocity(problem)),
    );
    const squaredSpeeds = selectGreedyProfile(discretized, sets, initialValue);
    return buildProfileResult(this.name, discretized, squaredSpeeds, readClock() - startTime);
  }
}

/** Returns K_i: the x at grid point i from which the end state is reachable. */
export function computeControllableSets(
  discretized: DiscretizedProblem,
  finalValue: number,
): Interval[] {
  const size = discretized.grid.length;
  const sets: Interval[] = new Array<Interval>(size).fill(EMPTY_INTERVAL);
  sets[size - 1] = { lower: finalValue, upper: finalValue };
  for (let index = size - 2; index >= 0; index--) {
    const lines = addTargetInterval(
      buildIntervalLines(discretized.constraints, index),
      at(discretized.steps, index),
      at(sets, index + 1),
    );
    const interval = computeFeasibleInterval(lines);
    if (isEmpty(interval)) {
      throw new Error(`no controllable state at grid point ${index}`);
    }
    sets[index] = interval;
  }
  return sets;
}

/** Returns the controllable x closest to `initialValue`; a too-fast start is slowed. */
export function clipToControllable(initialSet: Interval, initialValue: number): number {
  return clamp(initialValue, initialSet.lower, initialSet.upper);
}

/** Returns x by choosing, at each stage, the largest u that stays controllable. */
export function selectGreedyProfile(
  discretized: DiscretizedProblem,
  sets: Interval[],
  initialValue: number,
): Vector {
  const first = at(sets, 0);
  if (!(first.lower <= initialValue && initialValue <= first.upper)) {
    throw new Error('the initial state is not controllable');
  }
  const squaredSpeeds = createFilled(discretized.grid.length, 0);
  squaredSpeeds[0] = initialValue;
  for (let index = 0; index < discretized.grid.length - 1; index++) {
    const step = at(discretized.steps, index);
    const target = at(sets, index + 1);
    const lines = addTargetInterval(
      buildIntervalLines(discretized.constraints, index),
      step,
      target,
    );
    const current = at(squaredSpeeds, index);
    const bound = computeControlBound(lines, current);
    squaredSpeeds[index + 1] = clamp(current + 2 * step * bound.upper, target.lower, target.upper);
  }
  return squaredSpeeds;
}
