/// <reference lib="webworker" />
/** Runs plan requests off the main thread so the animation keeps going. */

import type { AlgorithmSettings } from '../timeparam';
import { computePlan, type Plan, type PlanRequest } from './plan';

export interface WorkerRequest {
  readonly id: number;
  readonly settings: AlgorithmSettings;
  readonly requests: PlanRequest[];
}

export interface WorkerResponse {
  readonly id: number;
  readonly plans: Plan[];
}

self.onmessage = (event: MessageEvent<WorkerRequest>) => {
  const { id, settings, requests } = event.data;
  const plans = requests.map((request) => computePlan(settings, request));
  const response: WorkerResponse = { id, plans };
  self.postMessage(response);
};
