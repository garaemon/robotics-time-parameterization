/** Small dense vector helpers. Vectors are plain number arrays. */

export type Vector = number[];
export type Matrix = number[][];

export function createFilled(length: number, value: number): Vector {
  return new Array<number>(length).fill(value);
}

export function addVectors(left: Vector, right: Vector): Vector {
  return left.map((value, index) => value + at(right, index));
}

export function subtractVectors(left: Vector, right: Vector): Vector {
  return left.map((value, index) => value - at(right, index));
}

export function scaleVector(vector: Vector, factor: number): Vector {
  return vector.map((value) => value * factor);
}

export function computeDot(left: Vector, right: Vector): number {
  let sum = 0;
  for (let index = 0; index < left.length; index++) {
    sum += at(left, index) * at(right, index);
  }
  return sum;
}

export function computeNorm(vector: Vector): number {
  return Math.sqrt(computeDot(vector, vector));
}

/** Returns `count` evenly spaced values with the same rounding as numpy.linspace. */
export function computeLinspace(start: number, stop: number, count: number): Vector {
  if (count === 1) {
    return [start];
  }
  const step = (stop - start) / (count - 1);
  const values = Array.from({ length: count }, (_, index) => index * step + start);
  values[count - 1] = stop;
  return values;
}

/** Returns the running sums of `values`, starting with 0. */
export function computeCumulativeSum(values: Vector): Vector {
  const sums = [0];
  for (const value of values) {
    sums.push(at(sums, sums.length - 1) + value);
  }
  return sums;
}

/** Returns the entry at `index`, or throws when the index is out of range. */
export function at<T>(values: readonly T[], index: number): T {
  const value = values[index];
  if (value === undefined) {
    throw new RangeError(`index ${index} is outside an array of length ${values.length}`);
  }
  return value;
}

/** Returns the last index whose value is <= `value`, like searchsorted(side="right") - 1. */
export function findIntervalIndex(sortedValues: Vector, value: number): number {
  let low = 0;
  let high = sortedValues.length;
  while (low < high) {
    const middle = (low + high) >> 1;
    if (at(sortedValues, middle) <= value) {
      low = middle + 1;
    } else {
      high = middle;
    }
  }
  return low - 1;
}

export function clamp(value: number, lower: number, upper: number): number {
  return Math.min(Math.max(value, lower), upper);
}

/**
 * Solves a tridiagonal system with the Thomas algorithm.
 *
 * `lower[i]` multiplies x[i - 1] and `upper[i]` multiplies x[i + 1] in row i.
 * The system must be diagonally dominant or positive definite.
 */
export function solveTridiagonal(
  lower: Vector,
  diagonal: Vector,
  upper: Vector,
  rhs: Vector,
): Vector {
  const size = diagonal.length;
  const sweep = createFilled(size, 0);
  const forward = createFilled(size, 0);
  for (let row = 0; row < size; row++) {
    const previousSweep = row > 0 ? at(sweep, row - 1) : 0;
    const previousForward = row > 0 ? at(forward, row - 1) : 0;
    const coupling = row > 0 ? at(lower, row) : 0;
    const denominator = at(diagonal, row) - coupling * previousSweep;
    sweep[row] = at(upper, row) / denominator;
    forward[row] = (at(rhs, row) - coupling * previousForward) / denominator;
  }
  const solution = createFilled(size, 0);
  for (let row = size - 1; row >= 0; row--) {
    const next = row < size - 1 ? at(solution, row + 1) : 0;
    solution[row] = at(forward, row) - at(sweep, row) * next;
  }
  return solution;
}
