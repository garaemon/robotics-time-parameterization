/** Renders algorithm.html: one algorithm when `?name=` names it, otherwise the overview. */

import './style.css';
import { AlgorithmFigure } from './docs/algorithmFigure';
import { ALGORITHM_DOCS, findAlgorithmDoc } from './docs';
import { renderMath } from './docs/math';
import { ALGORITHM_FAMILIES, OVERVIEW_LEDE, OVERVIEW_SECTIONS } from './docs/overview';
import type { AlgorithmDoc, DocSection } from './docs/types';
import { at } from './timeparam/vector';
import { ALGORITHM_NOTES, type RatedCell, type Rating } from './view/palette';
import { getSeriesVariable } from './view/theme';

const SHORT_NAMES = ALGORITHM_NOTES.map((note) => note.shortName);
const RATING_MARKS: Record<Rating, string> = { good: '●', fair: '◐', poor: '○' };

function getElement<T extends HTMLElement>(id: string): T {
  const element = document.getElementById(id);
  if (element === null) {
    throw new Error(`missing element #${id}`);
  }
  return element as T;
}

function buildPageLink(doc: AlgorithmDoc): string {
  return `?name=${doc.slug}`;
}

function renderSwatch(index: number): string {
  return `<span class="swatch" style="background:${getSeriesVariable(index)}"></span>`;
}

function renderSections(sections: readonly DocSection[]): string {
  return sections
    .map((section) => `<section><h2>${section.heading}</h2>${renderMath(section.body)}</section>`)
    .join('');
}

function renderList(items: readonly string[], tag: 'ul' | 'ol'): string {
  return `<${tag}>${items.map((item) => `<li>${renderMath(item)}</li>`).join('')}</${tag}>`;
}

function renderNavigation(current: AlgorithmDoc | undefined): void {
  const overview = `<li><a href="?" ${current === undefined ? 'aria-current="page"' : ''}>Overview</a></li>`;
  const items = ALGORITHM_DOCS.map((doc, index) => {
    const currentMark = doc === current ? 'aria-current="page"' : '';
    return `<li><a href="${buildPageLink(doc)}" ${currentMark}>${renderSwatch(index)}${doc.shortName}</a></li>`;
  });
  getElement('doc-nav').innerHTML = overview + items.join('');
}

function renderRatings(index: number): string {
  const note = at(ALGORITHM_NOTES, index);
  const cells: [string, RatedCell][] = [
    ['Speed', note.speed],
    ['Smoothness', note.smoothness],
    ['Stays within limits', note.limits],
    ['When replanning', note.replan],
    ['Compute time', note.compute],
  ];
  return (
    `<dl class="doc-ratings">${cells
      .map(
        ([label, cell]) =>
          `<div><dt>${label}</dt><dd><span class="rating rating-${cell.rating}">${RATING_MARKS[cell.rating]}</span> ${cell.text}</dd></div>`,
      )
      .join('')}</dl>` +
    '<p class="hint">Ratings from the comparison page, where a 6-axis arm traces a figure eight. ' +
    'The two-joint figures below can show different ratios.</p>'
  );
}

function renderReferences(doc: AlgorithmDoc): string {
  const items = doc.references.map((reference) =>
    reference.url === undefined
      ? `<li>${reference.citation}</li>`
      : `<li>${reference.citation} <a href="${reference.url}">${reference.url}</a></li>`,
  );
  return `<ol class="doc-references">${items.join('')}</ol>`;
}

function renderNeighbors(index: number): string {
  const previous = ALGORITHM_DOCS[index - 1];
  const next = ALGORITHM_DOCS[index + 1];
  const previousLink =
    previous === undefined
      ? '<a href="?">← Overview</a>'
      : `<a href="${buildPageLink(previous)}">← ${previous.shortName}</a>`;
  const nextLink =
    next === undefined
      ? '<span></span>'
      : `<a href="${buildPageLink(next)}">${next.shortName} →</a>`;
  return `<nav class="doc-neighbors" aria-label="Previous and next algorithm">${previousLink}${nextLink}</nav>`;
}

function renderAlgorithm(doc: AlgorithmDoc): void {
  const index = ALGORITHM_DOCS.indexOf(doc);
  const note = at(ALGORITHM_NOTES, index);
  document.title = `${doc.shortName}: ${note.fullName}`;
  getElement('doc-title').innerHTML = `${renderSwatch(index)}${note.fullName}`;
  getElement('doc-lede').textContent = note.plain;
  getElement('doc-intro').innerHTML =
    renderRatings(index) +
    `<p class="doc-overview">${renderMath(doc.overview)}</p>` +
    renderSections(doc.sections);
  getElement('doc-steps').innerHTML = renderList(doc.steps, 'ol');
  getElement('doc-figure-guide').innerHTML = renderMath(doc.figureGuide);
  getElement('doc-details').innerHTML =
    `<section><h2>In this demo</h2>${renderList(doc.implementation, 'ul')}</section>` +
    `<div class="doc-columns"><section><h2>Strengths</h2>${renderList(doc.strengths, 'ul')}</section>` +
    `<section><h2>Weaknesses</h2>${renderList(doc.weaknesses, 'ul')}</section></div>` +
    `<section><h2>Use it when</h2><p>${renderMath(doc.useWhen)}</p></section>` +
    `<section><h2>References</h2>${renderReferences(doc)}</section>` +
    renderNeighbors(index);
  new AlgorithmFigure(
    {
      canvas: getElement('figure-canvas'),
      phasePlane: getElement('figure-phase-plane'),
      phaseNote: getElement('figure-phase-note'),
      velocity: getElement('figure-velocity'),
      acceleration: getElement('figure-acceleration'),
      jerk: getElement('figure-jerk'),
      time: getElement('figure-time'),
      reset: getElement('figure-reset'),
      joint: getElement('figure-joint'),
    },
    SHORT_NAMES,
    index,
  ).start();
}

function renderOverview(): void {
  document.title = 'How each time parameterization algorithm works';
  getElement('doc-title').textContent = 'How each algorithm works';
  getElement('doc-lede').textContent = OVERVIEW_LEDE;
  const families = ALGORITHM_FAMILIES.map((family) => {
    const cards = family.shortNames.map((shortName) => {
      const index = SHORT_NAMES.indexOf(shortName);
      const note = at(ALGORITHM_NOTES, index);
      return `<a class="doc-card" href="${buildPageLink(at(ALGORITHM_DOCS, index))}"><strong>${renderSwatch(index)}${shortName}</strong><span>${note.fullName}</span><span class="doc-card-plain">${note.plain}</span></a>`;
    });
    return `<section><h2>${family.name}</h2><p>${family.description}</p><div class="doc-cards">${cards.join('')}</div></section>`;
  });
  getElement('doc-intro').innerHTML = renderSections(OVERVIEW_SECTIONS) + families.join('');
  getElement('doc-figure').hidden = true;
  getElement('doc-steps-section').hidden = true;
}

const doc = findAlgorithmDoc(new URLSearchParams(location.search).get('name') ?? '');
renderNavigation(doc);
if (doc === undefined) {
  renderOverview();
} else {
  renderAlgorithm(doc);
}
