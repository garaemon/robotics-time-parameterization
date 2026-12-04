import { describe, expect, it } from 'vitest';
import { parseAlgorithmDoc, parseOverviewDoc, renderMarkdown } from '../src/docs/markdown';

const ALGORITHM_SOURCE = `---
slug: demo
shortName: Demo
---

Finds the *fastest* timing $T$.

## The idea

First paragraph with $x = \\dot s^2$.

$$x_{i+1} = x_i + 2\\Delta_i u_i.$$

## The algorithm, step by step

1. Build the grid.
2. Sweep $i$ backward.

## In this demo

- Uses $N = 100$.

## Strengths

- Fast.

## Weaknesses

- Jerky.
- Grid bound.

## Use it when

You need speed.

## Reading the figure

Watch the **dips**.

## References

1. A. Author, A paper, 2018. <https://example.com/paper>
2. A book without a link.
`;

const OVERVIEW_SOURCE = `Each algorithm answers one question.

## The problem

Choose $s(t)$.

## Family: Time-optimal along a path

Exact up to a grid.

- TOPP-RA
- NI
`;

describe('renderMarkdown', () => {
  it('should render inline TeX as MathML', () => {
    expect(renderMarkdown('speed $\\dot s$ here')).toMatch(
      /^<p>speed <span class="katex"><math.*<\/math><\/span> here<\/p>$/s,
    );
  });

  it('should render display TeX as a block', () => {
    expect(renderMarkdown('$$x_{i+1} = x_i$$')).toContain('display="block"');
  });

  it('should keep markdown syntax inside TeX away from the markdown parser', () => {
    expect(renderMarkdown('$a_i * b_i * c$')).not.toContain('<em>');
  });

  it('should leave an escaped dollar as a dollar sign', () => {
    expect(renderMarkdown('costs \\$5')).toBe('<p>costs $5</p>');
  });

  it('should reject broken TeX at build time instead of showing it', () => {
    expect(() => renderMarkdown('$\\frac{1$')).toThrow();
  });
});

describe('parseAlgorithmDoc', () => {
  const doc = parseAlgorithmDoc(ALGORITHM_SOURCE);

  it('should read the slug from the front matter', () => {
    expect(doc.slug).toBe('demo');
  });

  it('should read the short name from the front matter', () => {
    expect(doc.shortName).toBe('Demo');
  });

  it('should take the text before the first heading as the inline overview', () => {
    expect(doc.overview).toMatch(/^Finds the <em>fastest<\/em> timing <span class="katex">/);
  });

  it('should turn other headings into sections', () => {
    expect(doc.sections.map((section) => section.heading)).toEqual(['The idea']);
  });

  it('should render a section body as block HTML with its formulas', () => {
    expect(doc.sections[0]?.body).toMatch(/^<p>First paragraph.*display="block"/s);
  });

  it('should read the steps as list items', () => {
    expect(doc.steps).toHaveLength(2);
  });

  it('should render math inside a list item', () => {
    expect(doc.steps[1]).toMatch(/^Sweep <span class="katex">/);
  });

  it('should read the demo notes', () => {
    expect(doc.implementation).toHaveLength(1);
  });

  it('should read the weaknesses', () => {
    expect(doc.weaknesses).toEqual(['Jerky.', 'Grid bound.']);
  });

  it('should read the strengths', () => {
    expect(doc.strengths).toEqual(['Fast.']);
  });

  it('should read the use case as inline HTML', () => {
    expect(doc.useWhen).toBe('You need speed.');
  });

  it('should read the figure guide as inline HTML', () => {
    expect(doc.figureGuide).toBe('Watch the <strong>dips</strong>.');
  });

  it('should split a trailing autolink off a reference', () => {
    expect(doc.references[0]).toEqual({
      citation: 'A. Author, A paper, 2018.',
      url: 'https://example.com/paper',
    });
  });

  it('should keep a reference without a link', () => {
    expect(doc.references[1]).toEqual({ citation: 'A book without a link.' });
  });

  it('should reject a page without a slug', () => {
    expect(() => parseAlgorithmDoc(ALGORITHM_SOURCE.replace('slug: demo\n', ''))).toThrow(/slug/);
  });

  it('should reject a page without steps', () => {
    expect(() =>
      parseAlgorithmDoc(ALGORITHM_SOURCE.replace('## The algorithm, step by step', '## Other')),
    ).toThrow(/step by step/);
  });
});

describe('parseOverviewDoc', () => {
  const overview = parseOverviewDoc(OVERVIEW_SOURCE);

  it('should take the text before the first heading as the plain lede', () => {
    expect(overview.lede).toBe('Each algorithm answers one question.');
  });

  it('should keep ordinary headings as sections', () => {
    expect(overview.sections.map((section) => section.heading)).toEqual(['The problem']);
  });

  it('should read a family from its heading', () => {
    expect(overview.families[0]?.name).toBe('Time-optimal along a path');
  });

  it('should read the family description', () => {
    expect(overview.families[0]?.description).toBe('Exact up to a grid.');
  });

  it('should read the algorithms of a family from its list', () => {
    expect(overview.families[0]?.shortNames).toEqual(['TOPP-RA', 'NI']);
  });
});
