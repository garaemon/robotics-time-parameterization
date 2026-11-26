/**
 * The convex program of Verscheure et al. (2009), ported from convex.py.
 *
 * Python solves the SOCP with Clarabel. No such solver exists for the browser,
 * so this port solves the same program with a log-barrier interior-point method.
 * Every constraint and every objective term couples only x_i and x_{i+1}, so each
 * Newton step solves a tridiagonal system in O(N).
 */

import {
  getStartVelocity,
  readClock,
  resolvePath,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import { at, createFilled, solveTridiagonal, type Vector } from '../vector';
import {
  buildProfileResult,
  computeInitialSquaredSpeed,
  discretizeProblem,
  type DiscretizedProblem,
} from './pathBased';
import { clipToControllable, computeControllableSets, selectGreedyProfile } from './reachability';

/** Each outer iteration multiplies the barrier weight t by this factor. */
const BARRIER_GROWTH = 20;
/** The barrier stops when (constraint count) / t falls below this many seconds. */
const DUALITY_GAP = 1e-9;
const MAX_NEWTON_STEPS = 60;
/** Newton steps stop when the squared Newton decrement falls below this value. */
const NEWTON_TOLERANCE = 1e-12;

/**
 * One inequality alpha x_i + beta x_{i+1} <= bound, with i = `index`.
 *
 * The variable x_k is fixed at its boundary value for k = 0 and k = N.
 */
interface PairConstraint {
  readonly index: number;
  readonly alpha: number;
  readonly beta: number;
  readonly bound: number;
}

export class ConvexOptimization implements TimeParameterizer {
  readonly name = 'Convex optimization';

  constructor(private readonly intervalCount = 400) {}

  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const discretized = discretizeProblem(resolvePath(problem), problem.limits, this.intervalCount);
    const sets = computeControllableSets(discretized, 0);
    const initialValue = clipToControllable(
      at(sets, 0),
      computeInitialSquaredSpeed(discretized.path, getStartVelocity(problem)),
    );
    // The greedy profile is feasible, which gives the barrier a place to start from.
    const feasible = selectGreedyProfile(discretized, sets, initialValue);
    const squaredSpeeds = solveTimeOptimalProgram(discretized, feasible);
    return buildProfileResult(this.name, discretized, squaredSpeeds, readClock() - startTime);
  }
}

/** Returns every inequality of the program in pair form. */
function buildPairConstraints(discretized: DiscretizedProblem): PairConstraint[] {
  const { constraints, steps } = discretized;
  const pairs: PairConstraint[] = [];
  const pushRow = (
    index: number,
    alpha: number,
    beta: number,
    lower: number,
    upper: number,
  ): void => {
    if (alpha === 0 && beta === 0) {
      return;
    }
    pairs.push({ index, alpha, beta, bound: upper });
    pairs.push({ index, alpha: -alpha, beta: -beta, bound: -lower });
  };
  steps.forEach((step, index) => {
    const inverse = 1 / (2 * step);
    const a = at(constraints.uCoefficients, index);
    const b = at(constraints.xCoefficients, index);
    const nextA = at(constraints.leftUCoefficients, index + 1);
    const nextB = at(constraints.leftXCoefficients, index + 1);
    a.forEach((coefficient, joint) => {
      // u = (x_{i+1} - x_i) / (2 step) at both ends of the interval.
      pushRow(
        index,
        at(b, joint) - coefficient * inverse,
        coefficient * inverse,
        at(at(constraints.lower, index), joint),
        at(at(constraints.upper, index), joint),
      );
      pushRow(
        index,
        -at(nextA, joint) * inverse,
        at(nextA, joint) * inverse + at(nextB, joint),
        at(at(constraints.lower, index + 1), joint),
        at(at(constraints.upper, index + 1), joint),
      );
    });
  });
  discretized.grid.forEach((_, index) => {
    const cap = at(constraints.xUpper, index);
    // x_k <= cap and -x_k <= 0 written on the pair (k, k + 1), or (k - 1, k) at the end.
    const onLeft = index < steps.length;
    const pairIndex = onLeft ? index : index - 1;
    const alpha = onLeft ? 1 : 0;
    const beta = onLeft ? 0 : 1;
    if (Number.isFinite(cap)) {
      pairs.push({ index: pairIndex, alpha, beta, bound: cap });
    }
    pairs.push({ index: pairIndex, alpha: -alpha, beta: -beta, bound: 0 });
  });
  return pairs;
}

/** Returns the minimum-time x, starting from the feasible profile `feasible`. */
function solveTimeOptimalProgram(discretized: DiscretizedProblem, feasible: Vector): Vector {
  const pairs = buildPairConstraints(discretized);
  const size = feasible.length;
  const interior = findInteriorPoint(feasible, pairs);
  if (interior === undefined) {
    // A start clipped to the edge of the controllable set leaves no strict interior.
    return feasible;
  }
  const program: BarrierProgram = {
    steps: discretized.steps,
    pairs: pairs.filter((pair) => isActive(pair, size)),
    fixedStart: at(feasible, 0),
    fixedEnd: at(feasible, size - 1),
  };
  let x = interior;
  for (let weight = 1; program.pairs.length / weight > DUALITY_GAP; weight *= BARRIER_GROWTH) {
    x = minimizeBarrier(program, x, weight);
  }
  return x;
}

/** Returns false for a pair that only involves the fixed end values. */
function isActive(pair: PairConstraint, size: number): boolean {
  const touchesFirst = pair.index > 0 && pair.alpha !== 0;
  const touchesSecond = pair.index + 1 < size - 1 && pair.beta !== 0;
  return touchesFirst || touchesSecond;
}

/**
 * Returns a strictly feasible x by shrinking the inner values of the greedy profile.
 *
 * The end values stay fixed. Returns undefined when no shrink makes every
 * inequality strict.
 */
function findInteriorPoint(feasible: Vector, pairs: PairConstraint[]): Vector | undefined {
  const size = feasible.length;
  for (let shrink = 0.5; shrink > 1e-6; shrink *= 0.5) {
    const candidate = feasible.map((value, index) =>
      index === 0 || index === size - 1 ? value : (1 - shrink) * value,
    );
    if (pairs.every((pair) => evaluateSlack(pair, candidate) > 0 || !isActive(pair, size))) {
      return candidate;
    }
  }
  return undefined;
}

function evaluateSlack(pair: PairConstraint, x: Vector): number {
  return pair.bound - pair.alpha * at(x, pair.index) - pair.beta * at(x, pair.index + 1);
}

interface BarrierProgram {
  readonly steps: Vector;
  readonly pairs: PairConstraint[];
  readonly fixedStart: number;
  readonly fixedEnd: number;
}

/** Returns weight * time(x) - sum log(slack), or Infinity outside the domain. */
function evaluateBarrier(program: BarrierProgram, x: Vector, weight: number): number {
  let value = 0;
  for (const pair of program.pairs) {
    const slack = evaluateSlack(pair, x);
    if (!(slack > 0)) {
      return Infinity;
    }
    value -= Math.log(slack);
  }
  program.steps.forEach((step, index) => {
    value += (weight * 2 * step) / (Math.sqrt(at(x, index)) + Math.sqrt(at(x, index + 1)));
  });
  return value;
}

/** Runs damped Newton steps on the barrier function for one weight. */
function minimizeBarrier(program: BarrierProgram, start: Vector, weight: number): Vector {
  const size = start.length;
  let x = start;
  for (let iteration = 0; iteration < MAX_NEWTON_STEPS; iteration++) {
    const system = buildNewtonSystem(program, x, weight);
    // Only the inner values are free; rows 0 and N are pinned by identity rows.
    const direction = solveTridiagonal(system.lower, system.diagonal, system.upper, system.rhs);
    const decrement = -direction.reduce(
      (sum, value, index) => sum + value * at(system.gradient, index),
      0,
    );
    if (decrement / 2 < NEWTON_TOLERANCE) {
      break;
    }
    const current = evaluateBarrier(program, x, weight);
    let stepLength = 1;
    let candidate = x;
    while (stepLength > 1e-12) {
      const length = stepLength;
      candidate = x.map((value, index) =>
        index === 0 || index === size - 1 ? value : value + length * at(direction, index),
      );
      if (evaluateBarrier(program, candidate, weight) <= current - 0.25 * length * decrement) {
        break;
      }
      stepLength *= 0.5;
    }
    if (stepLength <= 1e-12) {
      break;
    }
    x = candidate;
  }
  return x;
}

interface NewtonSystem {
  readonly lower: Vector;
  readonly diagonal: Vector;
  readonly upper: Vector;
  readonly rhs: Vector;
  readonly gradient: Vector;
}

/** Returns the tridiagonal Hessian and the negative gradient of the barrier function. */
function buildNewtonSystem(program: BarrierProgram, x: Vector, weight: number): NewtonSystem {
  const size = x.length;
  const lower = createFilled(size, 0);
  const diagonal = createFilled(size, 0);
  const upper = createFilled(size, 0);
  const gradient = createFilled(size, 0);
  program.steps.forEach((step, index) => {
    addTravelTimeTerm(index, step * weight, x, { lower, diagonal, upper, gradient });
  });
  for (const pair of program.pairs) {
    const inverseSlack = 1 / evaluateSlack(pair, x);
    const first = pair.index;
    gradient[first] = at(gradient, first) + pair.alpha * inverseSlack;
    gradient[first + 1] = at(gradient, first + 1) + pair.beta * inverseSlack;
    const squared = inverseSlack ** 2;
    diagonal[first] = at(diagonal, first) + pair.alpha ** 2 * squared;
    diagonal[first + 1] = at(diagonal, first + 1) + pair.beta ** 2 * squared;
    upper[first] = at(upper, first) + pair.alpha * pair.beta * squared;
    lower[first + 1] = at(lower, first + 1) + pair.alpha * pair.beta * squared;
  }
  // Pin x_0 and x_N: identity rows with zero right-hand side and no coupling.
  for (const pinned of [0, size - 1]) {
    diagonal[pinned] = 1;
    gradient[pinned] = 0;
    upper[pinned] = 0;
    lower[pinned] = 0;
  }
  upper[size - 2] = 0;
  lower[1] = 0;
  return { lower, diagonal, upper, rhs: gradient.map((value) => -value), gradient };
}

interface MutableSystem {
  readonly lower: number[];
  readonly diagonal: number[];
  readonly upper: number[];
  readonly gradient: number[];
}

/**
 * Adds the derivatives of scale * 2 / (sqrt(x_i) + sqrt(x_{i+1})).
 *
 * A fixed value at 0 has an infinite slope, so its derivatives are skipped; the
 * pinned rows discard them anyway.
 */
function addTravelTimeTerm(index: number, scale: number, x: Vector, system: MutableSystem): void {
  const left = at(x, index);
  const right = at(x, index + 1);
  const rootLeft = Math.sqrt(left);
  const rootRight = Math.sqrt(right);
  const sum = rootLeft + rootRight;
  if (left > 0) {
    system.gradient[index] = at(system.gradient, index) - scale / (sum ** 2 * rootLeft);
    system.diagonal[index] =
      at(system.diagonal, index) +
      scale * (1 / (sum ** 3 * left) + 0.5 / (sum ** 2 * left * rootLeft));
  }
  if (right > 0) {
    system.gradient[index + 1] = at(system.gradient, index + 1) - scale / (sum ** 2 * rootRight);
    system.diagonal[index + 1] =
      at(system.diagonal, index + 1) +
      scale * (1 / (sum ** 3 * right) + 0.5 / (sum ** 2 * right * rootRight));
  }
  if (left > 0 && right > 0) {
    const coupling = scale / (sum ** 3 * rootLeft * rootRight);
    system.upper[index] = at(system.upper, index) + coupling;
    system.lower[index + 1] = at(system.lower, index + 1) + coupling;
  }
}
