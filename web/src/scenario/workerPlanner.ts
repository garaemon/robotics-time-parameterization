/** A Planner backed by a dedicated worker. */

import type { AlgorithmSettings } from '../timeparam';
import type { Planner } from './controller';
import type { Plan } from './plan';
import PlannerWorker from './planner.worker?worker&inline';
import type { WorkerRequest, WorkerResponse } from './planner.worker';

/** Returns a planner that posts each batch to one worker and resolves with its plans. */
export function createWorkerPlanner(getSettings: () => AlgorithmSettings): Planner {
  const worker = new PlannerWorker();
  const pending = new Map<number, (plans: Plan[]) => void>();
  let nextId = 0;
  worker.onmessage = (event: MessageEvent<WorkerResponse>) => {
    pending.get(event.data.id)?.(event.data.plans);
    pending.delete(event.data.id);
  };
  return (requests) =>
    new Promise((resolve) => {
      const id = nextId++;
      pending.set(id, resolve);
      const message: WorkerRequest = { id, settings: getSettings(), requests };
      worker.postMessage(message);
    });
}
