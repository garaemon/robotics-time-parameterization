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
  const program = packProgram(
    discretized.steps,
    pairs.filter((pair) => isActive(pair, size)),
  );
  let x: Float64Array = Float64Array.from(interior);
  for (let weight = 1; program.indices.length / weight > DUALITY_GAP; weight *= BARRIER_GROWTH) {
    x = minimizeBarrier(program, x, weight);
  }
  return Array.from(x);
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

/**
 * The active inequalities in flat typed arrays: the hot loops below run once per
 * Newton step and per line-search trial, so they avoid objects and bounds checks.
 */
interface BarrierProgram {
  readonly steps: Float64Array;
  readonly indices: Int32Array;
  readonly alphas: Float64Array;
  readonly betas: Float64Array;
  readonly bounds: Float64Array;
}

function packProgram(steps: Vector, pairs: PairConstraint[]): BarrierProgram {
  return {
    steps: Float64Array.from(steps),
    indices: Int32Array.from(pairs.map((pair) => pair.index)),
    alphas: Float64Array.from(pairs.map((pair) => pair.alpha)),
    betas: Float64Array.from(pairs.map((pair) => pair.beta)),
    bounds: Float64Array.from(pairs.map((pair) => pair.bound)),
  };
}

/** Returns weight * time(x) - sum log(slack), or Infinity outside the domain. */
function evaluateBarrier(program: BarrierProgram, x: Float64Array, weight: number): number {
  const { indices, alphas, betas, bounds, steps } = program;
  let value = 0;
  for (let k = 0; k < indices.length; k++) {
    const i = indices[k]!;
    const slack = bounds[k]! - alphas[k]! * x[i]! - betas[k]! * x[i + 1]!;
    if (!(slack > 0)) {
      return Infinity;
    }
    value -= Math.log(slack);
  }
  for (let i = 0; i < steps.length; i++) {
    value += (weight * 2 * steps[i]!) / (Math.sqrt(x[i]!) + Math.sqrt(x[i + 1]!));
  }
  return value;
}

/** Runs damped Newton steps on the barrier function for one weight. */
function minimizeBarrier(
  program: BarrierProgram,
  start: Float64Array,
  weight: number,
): Float64Array {
  const size = start.length;
  let x = start;
  const candidate = new Float64Array(size);
  for (let iteration = 0; iteration < MAX_NEWTON_STEPS; iteration++) {
    const system = buildNewtonSystem(program, x, weight);
    // Rows 0 and N are identity rows, so the direction leaves the fixed ends alone.
    const direction = solveTridiagonal(system.lower, system.diagonal, system.upper, system.rhs);
    let decrement = 0;
    for (let i = 0; i < size; i++) {
      decrement -= direction[i]! * system.gradient[i]!;
    }
    if (decrement / 2 < NEWTON_TOLERANCE) {
      break;
    }
    const current = evaluateBarrier(program, x, weight);
    let stepLength = 1;
    for (; stepLength > 1e-12; stepLength *= 0.5) {
      for (let i = 0; i < size; i++) {
        candidate[i] = x[i]! + stepLength * direction[i]!;
      }
      if (evaluateBarrier(program, candidate, weight) <= current - 0.25 * stepLength * decrement) {
        break;
      }
    }
    if (stepLength <= 1e-12) {
      break;
    }
    x = Float64Array.from(candidate);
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

/** Returns the tridiagonal Hessian and the gradient of the barrier function. */
function buildNewtonSystem(program: BarrierProgram, x: Float64Array, weight: number): NewtonSystem {
  const size = x.length;
  const lower = createFilled(size, 0);
  const diagonal = createFilled(size, 0);
  const upper = createFilled(size, 0);
  const gradient = createFilled(size, 0);
  const { indices, alphas, betas, bounds, steps } = program;
  for (let i = 0; i < steps.length; i++) {
    addTravelTimeTerm(i, steps[i]! * weight, x, { lower, diagonal, upper, gradient });
  }
  for (let k = 0; k < indices.length; k++) {
    const i = indices[k]!;
    const alpha = alphas[k]!;
    const beta = betas[k]!;
    const inverseSlack = 1 / (bounds[k]! - alpha * x[i]! - beta * x[i + 1]!);
    const squared = inverseSlack * inverseSlack;
    gradient[i]! += alpha * inverseSlack;
    gradient[i + 1]! += beta * inverseSlack;
    diagonal[i]! += alpha * alpha * squared;
    diagonal[i + 1]! += beta * beta * squared;
    upper[i]! += alpha * beta * squared;
    lower[i + 1]! += alpha * beta * squared;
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
function addTravelTimeTerm(
  index: number,
  scale: number,
  x: Float64Array,
  system: MutableSystem,
): void {
  const left = x[index]!;
  const right = x[index + 1]!;
  const rootLeft = Math.sqrt(left);
  const rootRight = Math.sqrt(right);
  const sum = rootLeft + rootRight;
  if (left > 0) {
    system.gradient[index]! -= scale / (sum ** 2 * rootLeft);
    system.diagonal[index]! += scale * (1 / (sum ** 3 * left) + 0.5 / (sum ** 2 * left * rootLeft));
  }
  if (right > 0) {
    system.gradient[index + 1]! -= scale / (sum ** 2 * rootRight);
    system.diagonal[index + 1]! +=
      scale * (1 / (sum ** 3 * right) + 0.5 / (sum ** 2 * right * rootRight));
  }
  if (left > 0 && right > 0) {
    const coupling = scale / (sum ** 3 * rootLeft * rootRight);
    system.upper[index]! += coupling;
    system.lower[index + 1]! += coupling;
  }
}
