/** Robot models for the demo: a 6-axis arm and a dual-arm humanoid upper body. */

import type { KinematicLimits } from '../timeparam/problem';

export type Triple = readonly [number, number, number];

/** A revolute joint: translate by `origin` in the parent frame, then rotate about `axis`. */
export interface JointSpec {
  readonly name: string;
  readonly origin: Triple;
  readonly axis: Triple;
  /** Radius of the link drawn from the previous joint, in meters. */
  readonly linkRadius: number;
}

/** A serial chain of revolute joints ending at a tool point. */
export interface ChainSpec {
  readonly name: string;
  readonly basePosition: Triple;
  readonly joints: readonly JointSpec[];
  /** Tool point in the frame of the last joint. */
  readonly toolOffset: Triple;
}

/** Where a figure eight lies for one chain: around `center`, spanned by two unit axes. */
export interface FigureEightFrame {
  readonly horizontal: Triple;
  readonly vertical: Triple;
  /** -1 mirrors the horizontal sweep, so two hands move symmetrically. */
  readonly mirror: number;
}

export interface RobotModel {
  readonly id: string;
  readonly name: string;
  readonly chains: readonly ChainSpec[];
  readonly jointCount: number;
  readonly limits: KinematicLimits;
  /** Joint angles where every figure eight is centered and that IK prefers (rad). */
  readonly readyPose: readonly number[];
  /** Joint angles at the start of a plan from rest (rad). */
  readonly homePose: readonly number[];
  readonly figureEightFrames: readonly FigureEightFrame[];
  readonly hasHumanoidBody: boolean;
}

const Z: Triple = [0, 0, 1];
const Y: Triple = [0, 1, 0];
const X: Triple = [1, 0, 0];

const ARM_CHAIN: ChainSpec = {
  name: 'arm',
  basePosition: [0, 0, 0],
  joints: [
    { name: 'base yaw', origin: [0, 0, 0.16], axis: Z, linkRadius: 0.06 },
    { name: 'shoulder pitch', origin: [0, 0, 0], axis: Y, linkRadius: 0.06 },
    { name: 'elbow pitch', origin: [0, 0, 0.42], axis: Y, linkRadius: 0.05 },
    { name: 'forearm roll', origin: [0, 0, 0.2], axis: Z, linkRadius: 0.04 },
    { name: 'wrist pitch', origin: [0, 0, 0.2], axis: Y, linkRadius: 0.04 },
    { name: 'wrist roll', origin: [0, 0, 0.08], axis: Z, linkRadius: 0.035 },
  ],
  toolOffset: [0, 0, 0.1],
};

function buildHumanoidArm(side: 'left' | 'right'): ChainSpec {
  const sign = side === 'left' ? 1 : -1;
  return {
    name: `${side} arm`,
    basePosition: [0, 0.22 * sign, 1.38],
    joints: [
      { name: `${side} shoulder pitch`, origin: [0, 0, 0], axis: Y, linkRadius: 0.05 },
      { name: `${side} shoulder roll`, origin: [0, 0, 0], axis: X, linkRadius: 0.05 },
      { name: `${side} shoulder yaw`, origin: [0, 0, 0], axis: Z, linkRadius: 0.05 },
      { name: `${side} elbow pitch`, origin: [0, 0, -0.28], axis: Y, linkRadius: 0.045 },
      { name: `${side} forearm yaw`, origin: [0, 0, -0.12], axis: Z, linkRadius: 0.04 },
      { name: `${side} wrist pitch`, origin: [0, 0, -0.13], axis: Y, linkRadius: 0.035 },
      { name: `${side} wrist roll`, origin: [0, 0, 0], axis: X, linkRadius: 0.03 },
    ],
    toolOffset: [0, 0, -0.1],
  };
}

function repeat<T>(values: readonly T[], count: number): T[] {
  return Array.from({ length: count }, () => values).flat();
}

const ARM: RobotModel = {
  id: 'arm',
  name: '6-axis arm',
  chains: [ARM_CHAIN],
  jointCount: 6,
  limits: {
    velocity: [1.2, 1.2, 1.5, 2.0, 2.0, 2.5],
    acceleration: [3, 3, 4, 6, 6, 8],
    jerk: [30, 30, 40, 60, 60, 80],
  },
  readyPose: [0, 0.2, 1.9, 0, -0.53, 0],
  homePose: [-0.6, -0.1, 1.6, 0.3, -0.2, 0.4],
  figureEightFrames: [{ horizontal: Y, vertical: Z, mirror: 1 }],
  hasHumanoidBody: false,
};

const HUMANOID_ARM_LIMITS = {
  velocity: [1.0, 1.0, 1.2, 1.2, 1.6, 1.6, 1.6],
  acceleration: [2.5, 2.5, 3, 3, 5, 5, 5],
  jerk: [25, 25, 30, 30, 50, 50, 50],
};

const DUAL_ARM: RobotModel = {
  id: 'dual-arm',
  name: 'Dual-arm humanoid',
  chains: [buildHumanoidArm('left'), buildHumanoidArm('right')],
  jointCount: 14,
  limits: {
    velocity: repeat(HUMANOID_ARM_LIMITS.velocity, 2),
    acceleration: repeat(HUMANOID_ARM_LIMITS.acceleration, 2),
    jerk: repeat(HUMANOID_ARM_LIMITS.jerk, 2),
  },
  readyPose: [-0.5, 0.15, 0, -1.2, 0, 0.13, 0, -0.5, -0.15, 0, -1.2, 0, 0.13, 0],
  homePose: [0.1, 0.25, 0.2, -0.5, 0.1, -0.2, 0, 0.1, -0.25, -0.2, -0.5, -0.1, -0.2, 0],
  figureEightFrames: [
    { horizontal: Y, vertical: Z, mirror: 1 },
    { horizontal: Y, vertical: Z, mirror: -1 },
  ],
  hasHumanoidBody: true,
};

export const ROBOT_MODELS: readonly RobotModel[] = [ARM, DUAL_ARM];

/** Returns the index of the first joint of each chain in the joint vector. */
export function computeChainOffsets(model: RobotModel): number[] {
  const offsets: number[] = [];
  let next = 0;
  for (const chain of model.chains) {
    offsets.push(next);
    next += chain.joints.length;
  }
  return offsets;
}
