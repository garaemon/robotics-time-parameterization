/** The TypeScript port of the timeparam library. */

import { ConvexOptimization } from './algorithms/convex';
import { QuinticTimeScaling, TrapezoidalTimeScaling } from './algorithms/fixedTimeScaling';
import { IterativeParabolicTimeParameterization } from './algorithms/iptp';
import { IterativeSplineParameterization } from './algorithms/isp';
import { JerkLimitedWaypoints } from './algorithms/jerkLimited';
import { NumericalIntegration } from './algorithms/numericalIntegration';
import { ReachabilityAnalysis } from './algorithms/reachability';
import { TimeOptimalTrajectoryGeneration } from './algorithms/totg';
import type { TimeParameterizer } from './problem';

export interface AlgorithmSettings {
  /** Grid intervals of the path-based algorithms. */
  readonly intervalCount: number;
  /** Waypoints that IPTP and ISP sample along the path. */
  readonly waypointSampleCount: number;
}

/** Returns every ported algorithm in the order the UI lists them. */
export function buildAlgorithms(settings: AlgorithmSettings): TimeParameterizer[] {
  return [
    new ReachabilityAnalysis(settings.intervalCount),
    new ConvexOptimization(settings.intervalCount),
    new NumericalIntegration(settings.intervalCount),
    new TimeOptimalTrajectoryGeneration(0.1, settings.intervalCount),
    new IterativeParabolicTimeParameterization(settings.waypointSampleCount),
    new IterativeSplineParameterization(settings.waypointSampleCount),
    new JerkLimitedWaypoints(true),
    new QuinticTimeScaling(settings.intervalCount),
    new TrapezoidalTimeScaling(settings.intervalCount),
  ];
}
