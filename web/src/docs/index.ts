/** The algorithm pages, in the order of buildAlgorithms(). */

import { TOPP_RA_DOC } from './algorithms/toppRa';
import { CONVEX_DOC } from './algorithms/convex';
import { NUMERICAL_INTEGRATION_DOC } from './algorithms/numericalIntegration';
import { TOTG_DOC } from './algorithms/totg';
import { IPTP_DOC } from './algorithms/iptp';
import { ISP_DOC } from './algorithms/isp';
import { JERK_LIMITED_DOC } from './algorithms/jerkLimited';
import { MIN_JERK_DOC } from './algorithms/minJerk';
import { TRAPEZOID_DOC } from './algorithms/trapezoid';
import type { AlgorithmDoc } from './types';

export const ALGORITHM_DOCS: readonly AlgorithmDoc[] = [
  TOPP_RA_DOC,
  CONVEX_DOC,
  NUMERICAL_INTEGRATION_DOC,
  TOTG_DOC,
  IPTP_DOC,
  ISP_DOC,
  JERK_LIMITED_DOC,
  MIN_JERK_DOC,
  TRAPEZOID_DOC,
];

export function findAlgorithmDoc(slug: string): AlgorithmDoc | undefined {
  return ALGORITHM_DOCS.find((doc) => doc.slug === slug);
}
