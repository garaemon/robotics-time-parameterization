/**
 * Colors for canvas, WebGL, and uPlot, read from the CSS tokens in style.css.
 *
 * Those renderers cannot use CSS variables, so they read the resolved values
 * and redraw when the viewer's light or dark theme changes.
 */

export interface Theme {
  /** One categorical color per algorithm, in the order of buildAlgorithms(). */
  readonly series: string[];
  readonly sceneBackground: string;
  readonly gridMajor: string;
  readonly gridMinor: string;
  readonly targetLine: string;
  readonly previousTarget: string;
  readonly handle: string;
  readonly robotBody: string;
  readonly ink: string;
  readonly inkMuted: string;
  readonly hairline: string;
  readonly axis: string;
}

export const SERIES_COUNT = 9;

/** Returns a CSS color that follows the theme, for HTML swatches and bars. */
export function getSeriesVariable(index: number): string {
  return `var(--series-${index + 1})`;
}

export function readTheme(): Theme {
  const style = getComputedStyle(document.documentElement);
  const read = (name: string): string => style.getPropertyValue(name).trim();
  return {
    series: Array.from({ length: SERIES_COUNT }, (_, index) => read(`--series-${index + 1}`)),
    sceneBackground: read('--scene-background'),
    gridMajor: read('--scene-grid-major'),
    gridMinor: read('--scene-grid-minor'),
    targetLine: read('--target-line'),
    previousTarget: read('--previous-target'),
    handle: read('--handle'),
    robotBody: read('--robot-body'),
    ink: read('--ink'),
    inkMuted: read('--ink-muted'),
    hairline: read('--hairline'),
    axis: read('--axis'),
  };
}

/** Calls `callback` when the OS setting or the viewer's theme toggle changes. */
export function watchTheme(callback: () => void): void {
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', callback);
  new MutationObserver(callback).observe(document.documentElement, {
    attributes: true,
    attributeFilter: ['data-theme'],
  });
}
