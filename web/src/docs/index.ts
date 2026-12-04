/** The algorithm pages, in the order of buildAlgorithms(), and the overview page. */

import convex from './algorithms/convex.md?raw';
import iptp from './algorithms/iptp.md?raw';
import isp from './algorithms/isp.md?raw';
import jerkLimited from './algorithms/jerk-limited.md?raw';
import minJerk from './algorithms/min-jerk.md?raw';
import numericalIntegration from './algorithms/ni.md?raw';
import toppRa from './algorithms/topp-ra.md?raw';
import totg from './algorithms/totg.md?raw';
import trapezoid from './algorithms/trapezoid.md?raw';
import { parseAlgorithmDoc, parseOverviewDoc } from './markdown';
import overview from './overview.md?raw';
import type { AlgorithmDoc, OverviewDoc } from './types';

export const ALGORITHM_DOCS: readonly AlgorithmDoc[] = [
  toppRa,
  convex,
  numericalIntegration,
  totg,
  iptp,
  isp,
  jerkLimited,
  minJerk,
  trapezoid,
].map(parseAlgorithmDoc);

export const OVERVIEW_DOC: OverviewDoc = parseOverviewDoc(overview);

export function findAlgorithmDoc(slug: string): AlgorithmDoc | undefined {
  return ALGORITHM_DOCS.find((doc) => doc.slug === slug);
}
