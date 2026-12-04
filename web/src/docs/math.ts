/** Turns TeX between dollar signs into MathML, which browsers render without fonts or CSS. */

import katex from 'katex';

const DISPLAY = /\$\$([\s\S]+?)\$\$/g;
// A dollar after a backslash is a literal dollar sign, not a delimiter.
const INLINE = /(?<!\\)\$([^$]+?)(?<!\\)\$/g;

function renderTex(tex: string, displayMode: boolean): string {
  return katex.renderToString(tex, { displayMode, output: 'mathml', throwOnError: true });
}

/** Returns `html` with every $inline$ and $$display$$ formula rendered; throws on broken TeX. */
export function renderMath(html: string): string {
  return html
    .replace(DISPLAY, (_, tex: string) => renderTex(tex, true))
    .replace(INLINE, (_, tex: string) => renderTex(tex, false))
    .replaceAll('\\$', '$');
}
