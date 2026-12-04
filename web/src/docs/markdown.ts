/**
 * Turns the Markdown sources of the algorithm pages into the HTML the page shows.
 *
 * A page is Markdown with $inline$ and $$display$$ TeX. Level-2 headings split it into parts;
 * the headings in DOC_HEADINGS fill fixed fields, and every other heading becomes a section.
 */

import katex from 'katex';
import { marked, type Token, type Tokens } from 'marked';
import type { AlgorithmDoc, AlgorithmFamily, DocSection, OverviewDoc, Reference } from './types';

const DOC_HEADINGS = {
  steps: 'The algorithm, step by step',
  implementation: 'In this demo',
  strengths: 'Strengths',
  weaknesses: 'Weaknesses',
  useWhen: 'Use it when',
  figureGuide: 'Reading the figure',
  references: 'References',
} as const;
const FAMILY_PREFIX = 'Family: ';

const FRONT_MATTER = /^---\n([\s\S]*?)\n---\n/;
const DISPLAY_MATH = /\$\$([\s\S]+?)\$\$/g;
// A dollar after a backslash is a literal dollar sign, which Markdown unescapes later.
const INLINE_MATH = /(?<!\\)\$([^$]+?)(?<!\\)\$/g;
// Letters and digits only, so that no Markdown rule can split or emphasize a placeholder.
const MATH_PLACEHOLDER = /MATH(\d+)TOKEN/g;
const LONE_DISPLAY_PARAGRAPH = /<p>(MATH\d+TOKEN)<\/p>/g;
// Markdown renders a trailing <https://...> as an anchor, so read the address back out of it.
const TRAILING_ANCHOR = /^([\s\S]*?)\s*<a href="([^"]+)">[^<]*<\/a>\s*$/;

interface Part {
  readonly heading: string | undefined;
  readonly markdown: string;
}

/** Renders Markdown with TeX to HTML; throws on broken TeX so a bad page fails the build. */
export function renderMarkdown(source: string): string {
  const markdown = new MathMarkdown(source);
  return markdown.renderBlock(markdown.text);
}

/** Reads one algorithm page; throws when the front matter or a fixed heading is missing. */
export function parseAlgorithmDoc(source: string): AlgorithmDoc {
  const { fields, body } = splitFrontMatter(source);
  const markdown = new MathMarkdown(body);
  const parts = splitParts(markdown.text);
  const findPart = (heading: string): string => {
    const part = parts.find((candidate) => candidate.heading === heading);
    if (part === undefined) {
      throw new Error(`missing "## ${heading}"`);
    }
    return part.markdown;
  };
  const fixedHeadings: readonly string[] = Object.values(DOC_HEADINGS);
  return {
    slug: readField(fields, 'slug'),
    shortName: readField(fields, 'shortName'),
    overview: markdown.renderInline(findLeadingText(parts)),
    sections: parts
      .filter((part) => part.heading !== undefined && !fixedHeadings.includes(part.heading))
      .map((part) => markdown.renderSection(part)),
    steps: markdown.renderListItems(findPart(DOC_HEADINGS.steps)),
    implementation: markdown.renderListItems(findPart(DOC_HEADINGS.implementation)),
    strengths: markdown.renderListItems(findPart(DOC_HEADINGS.strengths)),
    weaknesses: markdown.renderListItems(findPart(DOC_HEADINGS.weaknesses)),
    useWhen: markdown.renderInline(findPart(DOC_HEADINGS.useWhen)),
    figureGuide: markdown.renderInline(findPart(DOC_HEADINGS.figureGuide)),
    references: markdown.renderListItems(findPart(DOC_HEADINGS.references)).map(splitReference),
  };
}

/** Reads the overview page: a plain-text lede, sections, and "## Family: name" parts. */
export function parseOverviewDoc(source: string): OverviewDoc {
  const markdown = new MathMarkdown(source);
  const parts = splitParts(markdown.text);
  const isFamily = (part: Part): boolean => part.heading?.startsWith(FAMILY_PREFIX) ?? false;
  return {
    lede: findLeadingText(parts),
    sections: parts
      .filter((part) => part.heading !== undefined && !isFamily(part))
      .map((part) => markdown.renderSection(part)),
    families: parts.filter(isFamily).map((part) => markdown.renderFamily(part)),
  };
}

/** Keeps TeX out of the Markdown parser by swapping each formula for a placeholder. */
class MathMarkdown {
  readonly text: string;
  private readonly formulas: string[] = [];

  constructor(source: string) {
    this.text = source
      .replace(DISPLAY_MATH, (_, tex: string) => this.store(tex, true))
      .replace(INLINE_MATH, (_, tex: string) => this.store(tex, false));
  }

  renderBlock(markdown: string): string {
    const html = marked.parse(markdown, { async: false }).trim();
    // A formula alone in a paragraph is display math, which must not sit inside <p>.
    return this.restore(html.replace(LONE_DISPLAY_PARAGRAPH, '$1'));
  }

  renderInline(markdown: string): string {
    return this.restore(marked.parseInline(markdown.trim(), { async: false }));
  }

  renderListItems(markdown: string): string[] {
    return marked
      .lexer(markdown)
      .filter((token): token is Tokens.List => token.type === 'list')
      .flatMap((list) => list.items.map((item) => this.renderInline(item.text)));
  }

  renderSection(part: Part): DocSection {
    return { heading: part.heading ?? '', body: this.renderBlock(part.markdown) };
  }

  renderFamily(part: Part): AlgorithmFamily {
    const tokens = marked.lexer(part.markdown);
    const paragraphs = tokens.filter((token: Token) => token.type === 'paragraph');
    return {
      name: (part.heading ?? '').slice(FAMILY_PREFIX.length),
      description: this.renderInline(paragraphs.map((token) => token.raw).join(' ')),
      shortNames: this.renderListItems(part.markdown),
    };
  }

  private store(tex: string, displayMode: boolean): string {
    const html = katex.renderToString(tex, { displayMode, output: 'mathml', throwOnError: true });
    this.formulas.push(html);
    return `MATH${this.formulas.length - 1}TOKEN`;
  }

  private restore(html: string): string {
    return html.replace(MATH_PLACEHOLDER, (_, index: string) => this.formulas[Number(index)] ?? '');
  }
}

function splitFrontMatter(source: string): { fields: Map<string, string>; body: string } {
  const match = FRONT_MATTER.exec(source);
  const lines = match?.[1]?.split('\n') ?? [];
  const entries = lines.map((line): [string, string] => {
    const separator = line.indexOf(':');
    return [line.slice(0, separator).trim(), line.slice(separator + 1).trim()];
  });
  return { fields: new Map(entries), body: source.slice(match?.[0].length ?? 0) };
}

function readField(fields: Map<string, string>, name: string): string {
  const value = fields.get(name);
  if (value === undefined || value === '') {
    throw new Error(`missing "${name}" in the front matter`);
  }
  return value;
}

/** Splits at level-2 headings; the text before the first heading has no heading. */
function splitParts(markdown: string): Part[] {
  const chunks = markdown.split(/^## /m);
  const leading: Part = { heading: undefined, markdown: chunks[0] ?? '' };
  const headed = chunks.slice(1).map((chunk): Part => {
    const lineEnd = chunk.indexOf('\n');
    const end = lineEnd === -1 ? chunk.length : lineEnd;
    return { heading: chunk.slice(0, end).trim(), markdown: chunk.slice(end + 1) };
  });
  return [leading, ...headed];
}

function findLeadingText(parts: readonly Part[]): string {
  return (parts[0]?.markdown ?? '').trim();
}

function splitReference(html: string): Reference {
  const match = TRAILING_ANCHOR.exec(html);
  return match?.[1] !== undefined && match[2] !== undefined
    ? { citation: match[1], url: match[2] }
    : { citation: html };
}
