/** The operator's hand targets and their history while the teleoperation scenario runs. */

import type { Vector3 } from 'three';
import { computeForwardKinematics, solveInverseKinematics, type Pose } from '../robots/kinematics';
import type { RobotModel } from '../robots/models';
import { at } from '../timeparam/vector';
import type { ScenarioController } from './controller';
import { HISTORY_WINDOW, computeOperatorOffset, TELEOPERATION_LEAD_IN } from './teleoperation';
import { sampleTimeline, type Timeline } from './timeline';

interface TargetSample {
  readonly time: number;
  readonly positions: Vector3[];
}

export class TeleoperationSession {
  private readonly ready: Pose[];
  private targets: Vector3[];
  private seed: readonly number[];
  private history: TargetSample[] = [];
  /** True while the reader holds a target handle; the scripted operator then pauses. */
  dragging = false;

  constructor(private readonly model: RobotModel) {
    this.ready = computeForwardKinematics(model, model.readyPose);
    this.targets = this.ready.map((pose) => pose.position.clone());
    this.seed = model.readyPose;
  }

  getTargets(): readonly Vector3[] {
    return this.targets;
  }

  setTarget(chainIndex: number, position: Vector3): void {
    this.targets = this.targets.map((target, index) =>
      index === chainIndex ? position.clone() : target,
    );
  }

  /** Sends one operator command: IK for the current targets, then a replan of every algorithm. */
  async runCycle(time: number, controller: ScenarioController, scripted: boolean): Promise<void> {
    if (scripted && !this.dragging) {
      const offset = computeOperatorOffset(time);
      this.targets = this.ready.map((pose, chainIndex) => {
        const mirror = at(this.model.figureEightFrames, chainIndex).mirror;
        return pose.position.clone().add(offset.clone().setY(offset.y * mirror));
      });
    }
    const goal = solveInverseKinematics(
      this.model,
      this.targets.map((position, chainIndex) => ({
        position,
        orientation: at(this.ready, chainIndex).orientation,
      })),
      this.seed,
    ).joints;
    this.seed = goal;
    this.history = [
      ...this.history.filter((sample) => sample.time >= time - HISTORY_WINDOW),
      { time, positions: this.targets.map((target) => target.clone()) },
    ];
    await controller.replanAt(time, [goal], { leadInTime: TELEOPERATION_LEAD_IN });
    controller.pruneBefore(time - HISTORY_WINDOW - 1);
  }

  /** Returns the recent target positions per chain, oldest first. */
  computeTrails(): Vector3[][] {
    return this.targets.map((_, chainIndex) =>
      this.history.map((sample) => at(sample.positions, chainIndex)),
    );
  }

  /**
   * Returns the mean distance from the hands to the targets they were sent (mm).
   *
   * Each command is compared with where the hand is when the command is sent,
   * so the number grows with how far behind the operator the robot runs.
   */
  computeLag(timeline: Timeline): number | undefined {
    if (this.history.length === 0) {
      return undefined;
    }
    const distances = this.history.map((sample) => {
      const joints = sampleTimeline(timeline, sample.time).position;
      const hands = computeForwardKinematics(this.model, joints);
      return (
        hands.reduce(
          (sum, hand, chainIndex) =>
            sum + hand.position.distanceTo(at(sample.positions, chainIndex)),
          0,
        ) / hands.length
      );
    });
    return (1000 * distances.reduce((sum, value) => sum + value, 0)) / distances.length;
  }
}
