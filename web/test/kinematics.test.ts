import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { ROBOT_MODELS } from '../src/robots/models';
import { computeForwardKinematics, solveInverseKinematics } from '../src/robots/kinematics';
import { buildFigureEightTargets, DEFAULT_FIGURE_EIGHT } from '../src/scenario/figureEight';

describe.each(ROBOT_MODELS)('$name', (model) => {
  it('should have one limit entry per joint', () => {
    expect(model.limits.velocity).toHaveLength(model.jointCount);
  });

  it('should reach a nearby pose with inverse kinematics', () => {
    const ready = computeForwardKinematics(model, model.readyPose);
    const targets = ready.map((pose) => ({
      position: pose.position.clone().add(new Vector3(0.0, 0.05, 0.03)),
      orientation: pose.orientation.clone(),
    }));

    const solution = solveInverseKinematics(model, targets, model.readyPose);

    const reached = computeForwardKinematics(model, solution.joints);
    reached.forEach((pose, index) => {
      expect(pose.position.distanceTo(targets[index]!.position)).toBeLessThan(1e-4);
    });
  });

  it('should track a figure eight with small joint steps', () => {
    const targets = buildFigureEightTargets(model, DEFAULT_FIGURE_EIGHT);

    const largestStep = Math.max(
      ...targets.joints
        .slice(1)
        .map((joints, index) =>
          Math.max(
            ...joints.map((value, joint) => Math.abs(value - targets.joints[index]![joint]!)),
          ),
        ),
    );

    expect(targets.maxPositionError).toBeLessThan(1e-3);
    expect(largestStep).toBeLessThan(0.5);
  });
});
