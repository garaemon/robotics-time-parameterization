/** Figure-eight hand targets and the joint waypoints that IK finds for them. */

import { Vector3 } from 'three';
import { computeForwardKinematics, solveInverseKinematics, type Pose } from '../robots/kinematics';
import type { RobotModel } from '../robots/models';
import { at, type Matrix } from '../timeparam/vector';

/** The shape and placement of the figure eight, relative to the ready pose. */
export interface FigureEightSettings {
  /** Shift of the center from the ready tool position (m). */
  readonly offset: readonly [number, number, number];
  /** Horizontal span (m). */
  readonly width: number;
  /** Vertical span (m). */
  readonly height: number;
  /** Rotation of the figure within its plane (rad). */
  readonly tilt: number;
  /** IK waypoints along one loop, excluding the closing point. */
  readonly waypointCount: number;
}

export const DEFAULT_FIGURE_EIGHT: FigureEightSettings = {
  offset: [0, 0, 0],
  width: 0.3,
  height: 0.16,
  tilt: 0,
  waypointCount: 16,
};

export interface FigureEightTargets {
  /** Tool targets per waypoint, one pose per chain. */
  readonly poses: Pose[][];
  /** IK solutions, one row per waypoint. The last row closes the loop. */
  readonly joints: Matrix;
  /** Dense points of the curve per chain, for drawing. */
  readonly curves: Vector3[][];
  readonly maxPositionError: number;
}

/** Returns the point at loop parameter `phase` in [0, 2 pi] for one chain. */
function computeCurvePoint(
  model: RobotModel,
  readyPoses: Pose[],
  settings: FigureEightSettings,
  chainIndex: number,
  phase: number,
): Vector3 {
  const frame = at(model.figureEightFrames, chainIndex);
  const horizontal = new Vector3(...frame.horizontal).multiplyScalar(frame.mirror);
  const vertical = new Vector3(...frame.vertical);
  const tiltedHorizontal = horizontal
    .clone()
    .multiplyScalar(Math.cos(settings.tilt))
    .addScaledVector(vertical, Math.sin(settings.tilt) * frame.mirror);
  const tiltedVertical = vertical
    .clone()
    .multiplyScalar(Math.cos(settings.tilt))
    .addScaledVector(horizontal, -Math.sin(settings.tilt) * frame.mirror);
  // Lemniscate of Gerono: it starts at the center and crosses it again halfway.
  return at(readyPoses, chainIndex)
    .position.clone()
    .add(new Vector3(settings.offset[0], settings.offset[1] * frame.mirror, settings.offset[2]))
    .addScaledVector(tiltedHorizontal, 0.5 * settings.width * Math.sin(phase))
    .addScaledVector(tiltedVertical, 0.5 * settings.height * Math.sin(2 * phase));
}

/** Returns the figure-eight targets and IK waypoints, warm-started along the loop. */
export function buildFigureEightTargets(
  model: RobotModel,
  settings: FigureEightSettings,
): FigureEightTargets {
  const readyPoses = computeForwardKinematics(model, model.readyPose);
  const loopPoint = (chainIndex: number, phase: number): Vector3 =>
    computeCurvePoint(model, readyPoses, settings, chainIndex, phase);
  const poses: Pose[][] = [];
  const joints: Matrix = [];
  let seed: readonly number[] = model.readyPose;
  let maxPositionError = 0;
  for (let index = 0; index <= settings.waypointCount; index++) {
    const phase = (2 * Math.PI * index) / settings.waypointCount;
    const targets = readyPoses.map((ready, chainIndex) => ({
      position: loopPoint(chainIndex, phase),
      orientation: ready.orientation.clone(),
    }));
    const solution = solveInverseKinematics(model, targets, seed);
    poses.push(targets);
    joints.push(solution.joints);
    seed = solution.joints;
    maxPositionError = Math.max(maxPositionError, solution.positionError);
  }
  const curves = readyPoses.map((_, chainIndex) =>
    Array.from({ length: 241 }, (__, index) => loopPoint(chainIndex, (2 * Math.PI * index) / 240)),
  );
  return { poses, joints, curves, maxPositionError };
}
