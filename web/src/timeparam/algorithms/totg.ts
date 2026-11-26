/** TOTG (Kunz and Stilman, 2012), ported from totg.py. */

import { CircularBlendPath } from '../path';
import {
  readClock,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import { integrateOptimalProfile } from './numericalIntegration';
import { buildProfileResult, discretizeProblem } from './pathBased';

/** TOTG on the problem waypoints. It assumes a rest start, as MoveIt's does. */
export class TimeOptimalTrajectoryGeneration implements TimeParameterizer {
  readonly name = 'TOTG';

  constructor(
    private readonly maxDeviation = 0.1,
    private readonly intervalCount = 400,
  ) {}

  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const path = new CircularBlendPath(problem.waypoints, this.maxDeviation);
    const discretized = discretizeProblem(path, problem.limits, this.intervalCount);
    const squaredSpeeds = integrateOptimalProfile(discretized);
    return buildProfileResult(this.name, discretized, squaredSpeeds, readClock() - startTime);
  }
}
