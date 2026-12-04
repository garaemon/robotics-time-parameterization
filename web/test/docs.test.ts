import { describe, expect, it } from 'vitest';
import { ALGORITHM_DOCS, findAlgorithmDoc } from '../src/docs';
import { renderMath } from '../src/docs/math';
import { ALGORITHM_FAMILIES, OVERVIEW_SECTIONS } from '../src/docs/overview';
import { ALGORITHM_SLUGS } from '../src/docs/slugs';
import { ALGORITHM_NOTES } from '../src/view/palette';

describe('math rendering', () => {
  it('should turn inline TeX into MathML', () => {
    expect(renderMath('speed $\\dot s$ here')).toMatch(
      /^speed <span class="katex"><math.*<\/math><\/span> here$/s,
    );
  });

  it('should render display TeX as a block', () => {
    expect(renderMath('$$x_{i+1} = x_i$$')).toContain('display="block"');
  });

  it('should leave an escaped dollar alone', () => {
    expect(renderMath('costs \\$5')).toBe('costs $5');
  });

  it('should reject broken TeX at build time instead of showing it', () => {
    expect(() => renderMath('$\\frac{1$')).toThrow();
  });
});

describe('algorithm docs', () => {
  it('should follow the order of the algorithm notes', () => {
    expect(ALGORITHM_DOCS.map((doc) => doc.shortName)).toEqual(
      ALGORITHM_NOTES.map((note) => note.shortName),
    );
  });

  it('should use the slugs that the comparison page links to', () => {
    expect(ALGORITHM_DOCS.map((doc) => doc.slug)).toEqual(ALGORITHM_SLUGS);
  });

  // KaTeX's MathML for \dddot shows as "q..." in Chrome; write q^{(3)} instead.
  it.each(ALGORITHM_DOCS.map((doc) => [doc.slug, doc] as const))(
    'should not use dddot on the %s page',
    (_, doc) => {
      expect(JSON.stringify(doc)).not.toContain('dddot');
    },
  );

  it('should give every page a unique slug', () => {
    expect(new Set(ALGORITHM_DOCS.map((doc) => doc.slug)).size).toBe(ALGORITHM_DOCS.length);
  });

  it('should find a page by slug', () => {
    expect(findAlgorithmDoc('topp-ra')?.shortName).toBe('TOPP-RA');
  });

  it('should find nothing for an unknown slug', () => {
    expect(findAlgorithmDoc('nope')).toBeUndefined();
  });

  it.each(ALGORITHM_DOCS.map((doc) => [doc.slug, doc] as const))(
    'should render every formula of %s',
    (_, doc) => {
      const texts = [
        doc.overview,
        ...doc.sections.map((section) => section.body),
        ...doc.steps,
        ...doc.implementation,
        ...doc.strengths,
        ...doc.weaknesses,
        doc.useWhen,
        doc.figureGuide,
      ];

      expect(() => texts.forEach(renderMath)).not.toThrow();
    },
  );

  it.each(ALGORITHM_DOCS.map((doc) => [doc.slug, doc] as const))(
    'should cite at least one source for %s',
    (_, doc) => {
      expect(doc.references.length).toBeGreaterThan(0);
    },
  );
});

describe('overview', () => {
  it('should place every algorithm in exactly one family', () => {
    const placed = ALGORITHM_FAMILIES.flatMap((family) => family.shortNames).sort();

    expect(placed).toEqual(ALGORITHM_NOTES.map((note) => note.shortName).sort());
  });

  it('should render every formula', () => {
    expect(() => OVERVIEW_SECTIONS.forEach((section) => renderMath(section.body))).not.toThrow();
  });
});
