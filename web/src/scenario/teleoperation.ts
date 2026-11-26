/** Settings and the scripted operator for the teleoperation scenario. */

import { Vector3 } from 'three';
import type { AlgorithmSettings } from '../timeparam';

/** Seconds between two operator commands, like a 20 Hz teleoperation link. */
export const CONTROL_PERIOD = 0.05;
/** Seconds a moving robot keeps its old trajectory before turning to a new command. */
export const TELEOPERATION_LEAD_IN = 0.1;
/** Seconds of history the charts and metrics show. */
export const HISTORY_WINDOW = 8;

/** Coarser grids than the scripted scenarios, so every algorithm replans within a cycle. */
export const TELEOPERATION_SETTINGS: AlgorithmSettings = {
  intervalCount: 60,
  waypointSampleCount: 20,
};

/**
 * Returns the scripted operator's hand offset at `time` (m).
 *
 * Two incommensurate sines wander without repeating soon. Every 3 s the
 * operator flicks the stick for half a second, the kind of sudden command
 * that separates smooth planners from jumpy ones.
 */
export function computeOperatorOffset(time: number): Vector3 {
  const flick = time % 3 < 0.5 ? 0.06 : 0;
  return new Vector3(
    0.04 * Math.sin(0.7 * time),
    0.12 * Math.sin(1.1 * time) + flick,
    0.08 * Math.sin(1.7 * time + 0.6),
  );
}
