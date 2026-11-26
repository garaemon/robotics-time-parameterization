/** Forward kinematics, Jacobians, and damped least-squares IK for serial chains. */

import { Matrix4, Quaternion, Vector3 } from 'three';
import { at } from '../timeparam/vector';
import { computeChainOffsets, type ChainSpec, type RobotModel } from './models';

export interface Pose {
  readonly position: Vector3;
  readonly orientation: Quaternion;
}

/** World frames of one chain: one per joint (after its rotation) and the tool. */
export interface ChainFrames {
  readonly jointPositions: Vector3[];
  readonly jointAxes: Vector3[];
  readonly tool: Pose;
}

/** Weight that converts orientation error (rad) into position units (m) in IK. */
const ORIENTATION_WEIGHT = 0.3;
const DAMPING = 0.02;
const MAX_JOINT_STEP = 0.15;
/** Gain of the null-space pull toward the ready pose for redundant chains. */
const POSTURE_GAIN = 0.05;
const MAX_IK_ITERATIONS = 300;
const POSITION_TOLERANCE = 1e-6;
const ORIENTATION_TOLERANCE = 1e-5;

export function computeChainFrames(chain: ChainSpec, angles: readonly number[]): ChainFrames {
  const transform = new Matrix4().makeTranslation(...chain.basePosition);
  const jointPositions: Vector3[] = [];
  const jointAxes: Vector3[] = [];
  const rotation = new Matrix4();
  chain.joints.forEach((joint, index) => {
    transform.multiply(new Matrix4().makeTranslation(...joint.origin));
    const axis = new Vector3(...joint.axis);
    jointPositions.push(new Vector3().setFromMatrixPosition(transform));
    jointAxes.push(axis.clone().transformDirection(transform));
    transform.multiply(rotation.makeRotationAxis(axis, at(angles, index)));
  });
  transform.multiply(new Matrix4().makeTranslation(...chain.toolOffset));
  return {
    jointPositions,
    jointAxes,
    tool: {
      position: new Vector3().setFromMatrixPosition(transform),
      orientation: new Quaternion().setFromRotationMatrix(transform),
    },
  };
}

/** Returns the tool pose of every chain for the full joint vector. */
export function computeForwardKinematics(model: RobotModel, joints: readonly number[]): Pose[] {
  const offsets = computeChainOffsets(model);
  return model.chains.map((chain, index) => {
    const start = at(offsets, index);
    return computeChainFrames(chain, joints.slice(start, start + chain.joints.length)).tool;
  });
}

/** Returns the rotation vector (axis * angle) that turns `from` into `to`. */
function computeOrientationError(from: Quaternion, to: Quaternion): Vector3 {
  const difference = to.clone().multiply(from.clone().invert());
  if (difference.w < 0) {
    difference.set(-difference.x, -difference.y, -difference.z, -difference.w);
  }
  const sine = Math.sqrt(difference.x ** 2 + difference.y ** 2 + difference.z ** 2);
  if (sine < 1e-12) {
    return new Vector3(difference.x, difference.y, difference.z).multiplyScalar(2);
  }
  const angle = 2 * Math.atan2(sine, difference.w);
  return new Vector3(difference.x, difference.y, difference.z).multiplyScalar(angle / sine);
}

/** Solves the dense system matrix * x = rhs with partial pivoting. */
function solveDense(matrix: number[][], rhs: number[]): number[] {
  const size = rhs.length;
  const rows = matrix.map((row, index) => [...row, at(rhs, index)]);
  for (let column = 0; column < size; column++) {
    let pivot = column;
    for (let row = column + 1; row < size; row++) {
      if (Math.abs(at(at(rows, row), column)) > Math.abs(at(at(rows, pivot), column))) {
        pivot = row;
      }
    }
    [rows[column], rows[pivot]] = [at(rows, pivot), at(rows, column)];
    const pivotRow = at(rows, column);
    for (let row = column + 1; row < size; row++) {
      const target = at(rows, row);
      const factor = at(target, column) / at(pivotRow, column);
      for (let k = column; k <= size; k++) {
        target[k] = at(target, k) - factor * at(pivotRow, k);
      }
    }
  }
  const solution = new Array<number>(size).fill(0);
  for (let row = size - 1; row >= 0; row--) {
    const current = at(rows, row);
    let sum = at(current, size);
    for (let k = row + 1; k < size; k++) {
      sum -= at(current, k) * at(solution, k);
    }
    solution[row] = sum / at(current, row);
  }
  return solution;
}

export interface IkSolution {
  readonly joints: number[];
  /** Largest tool position error over the chains (m). */
  readonly positionError: number;
}

interface ChainStep {
  readonly angles: number[];
  readonly positionError: number;
  readonly orientationError: number;
}

/** Runs one damped least-squares step for one chain. */
function stepChain(
  chain: ChainSpec,
  angles: number[],
  target: Pose,
  preferred: readonly number[],
): ChainStep {
  const frames = computeChainFrames(chain, angles);
  const positionError = target.position.clone().sub(frames.tool.position);
  const orientationError = computeOrientationError(frames.tool.orientation, target.orientation);
  const error = [
    ...positionError.toArray(),
    ...orientationError.multiplyScalar(ORIENTATION_WEIGHT).toArray(),
  ];
  const columns = frames.jointAxes.map((axis, index) => {
    const linear = axis
      .clone()
      .cross(frames.tool.position.clone().sub(at(frames.jointPositions, index)));
    return [...linear.toArray(), ...axis.clone().multiplyScalar(ORIENTATION_WEIGHT).toArray()];
  });
  const gram = error.map((_, row) =>
    error.map(
      (__, column) =>
        columns.reduce(
          (sum, jacobianColumn) => sum + at(jacobianColumn, row) * at(jacobianColumn, column),
          0,
        ) + (row === column ? DAMPING ** 2 : 0),
    ),
  );
  const weights = solveDense(gram, error);
  const task = columns.map((column) =>
    column.reduce((sum, value, row) => sum + value * at(weights, row), 0),
  );
  // The posture pull is projected away from the task with the same damped inverse.
  const posture = angles.map((angle, index) => POSTURE_GAIN * (at(preferred, index) - angle));
  const postureTask = error.map((_, row) =>
    columns.reduce((sum, column, index) => sum + at(column, row) * at(posture, index), 0),
  );
  const postureWeights = solveDense(gram, postureTask);
  const step = angles.map(
    (_, index) =>
      at(task, index) +
      at(posture, index) -
      at(columns, index).reduce((sum, value, row) => sum + value * at(postureWeights, row), 0),
  );
  const largest = Math.max(...step.map(Math.abs));
  const scale = largest > MAX_JOINT_STEP ? MAX_JOINT_STEP / largest : 1;
  return {
    angles: angles.map((angle, index) => angle + scale * at(step, index)),
    positionError: positionError.length(),
    orientationError: orientationError.length() / ORIENTATION_WEIGHT,
  };
}

/** Returns joints that put each chain's tool at its target pose, starting from `seed`. */
export function solveInverseKinematics(
  model: RobotModel,
  targets: readonly Pose[],
  seed: readonly number[],
): IkSolution {
  const offsets = computeChainOffsets(model);
  const joints = [...seed];
  let positionError = 0;
  model.chains.forEach((chain, chainIndex) => {
    const start = at(offsets, chainIndex);
    const end = start + chain.joints.length;
    const preferred = model.readyPose.slice(start, end);
    let angles = joints.slice(start, end);
    for (let iteration = 0; iteration < MAX_IK_ITERATIONS; iteration++) {
      const result = stepChain(chain, angles, at(targets, chainIndex), preferred);
      if (
        result.positionError < POSITION_TOLERANCE &&
        result.orientationError < ORIENTATION_TOLERANCE
      ) {
        break;
      }
      angles = result.angles;
    }
    const finalFrames = computeChainFrames(chain, angles);
    const error = finalFrames.tool.position.distanceTo(at(targets, chainIndex).position);
    angles.forEach((angle, index) => {
      joints[start + index] = angle;
    });
    positionError = Math.max(positionError, error);
  });
  return { joints, positionError };
}
