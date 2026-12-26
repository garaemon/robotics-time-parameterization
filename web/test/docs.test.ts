import { describe, expect, it } from 'vitest';
import { ALGORITHM_DOCS, findAlgorithmDoc, OVERVIEW_DOC } from '../src/docs';
import { ALGORITHM_SLUGS } from '../src/docs/slugs';
import { ALGORITHM_NOTES } from '../src/view/palette';

const MARKDOWN_SOURCES: Record<string, string> = import.meta.glob('../src/docs/**/*.md', {
  query: '?raw',
  import: 'default',
  eager: true,
});
// TeX left in the HTML means a formula was not rendered, for example an unpaired dollar sign.
const UNRENDERED_TEX = /\$|MATH\d+TOKEN/;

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
  it.each(Object.entries(MARKDOWN_SOURCES))('should not use dddot in %s', (_, source) => {
    expect(source).not.toContain('dddot');
  });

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
      expect(JSON.stringify(doc)).not.toMatch(UNRENDERED_TEX);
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
    const placed = OVERVIEW_DOC.families.flatMap((family) => family.shortNames).sort();

    expect(placed).toEqual(ALGORITHM_NOTES.map((note) => note.shortName).sort());
  });

  it('should render every formula', () => {
    expect(JSON.stringify(OVERVIEW_DOC)).not.toMatch(UNRENDERED_TEX);
  });
});
