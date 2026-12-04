/** The content of one algorithm page. Text fields are HTML with $inline$ and $$display$$ TeX. */

export interface Reference {
  readonly citation: string;
  readonly url?: string;
}

export interface DocSection {
  readonly heading: string;
  readonly body: string;
}

export interface AlgorithmDoc {
  /** The `name` query parameter of the page, such as `topp-ra`. */
  readonly slug: string;
  /** Matches the short name in ALGORITHM_NOTES, which also fixes the series color. */
  readonly shortName: string;
  /** Two or three sentences: the problem the method solves and its key idea. */
  readonly overview: string;
  /** How the method works, from the formulation to the main argument. */
  readonly sections: readonly DocSection[];
  /** The algorithm as numbered steps. */
  readonly steps: readonly string[];
  /** What this demo implements and where it departs from the original. */
  readonly implementation: readonly string[];
  readonly strengths: readonly string[];
  readonly weaknesses: readonly string[];
  readonly useWhen: string;
  /** What to look for in the live figures, which compare the method with TOPP-RA. */
  readonly figureGuide: string;
  readonly references: readonly Reference[];
}
