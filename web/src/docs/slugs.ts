/**
 * The `name` of each algorithm page, in the order of buildAlgorithms().
 *
 * Kept apart from the page content, so that the comparison page can link
 * to the pages without bundling their text.
 */
export const ALGORITHM_SLUGS: readonly string[] = [
  'topp-ra',
  'convex',
  'ni',
  'totg',
  'iptp',
  'isp',
  'jerk-limited',
  'min-jerk',
  'trapezoid',
];

/** Returns the relative URL of an algorithm page, which works from disk and from a server. */
export function buildAlgorithmPageUrl(slug: string): string {
  return `algorithm.html?name=${slug}`;
}
