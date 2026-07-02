/* SVG pole map: open-loop poles as circles, closed-loop as filled dots. */

const NS = 'http://www.w3.org/2000/svg';

function el(tag, attrs) {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs || {})) e.setAttribute(k, v);
  return e;
}

export function renderPoleMap(container, openPoles, closedPoles, size = 300) {
  container.innerHTML = '';
  const all = [...(openPoles || []), ...(closedPoles || [])];
  if (!all.length) return;

  const pad = 34;
  const maxRe = Math.max(...all.map(p => Math.abs(p.re ?? 0)), 0.1);
  const maxIm = Math.max(...all.map(p => Math.abs(p.im ?? 0)), 0.1);
  const lim = Math.max(maxRe, maxIm) * 1.25;

  const svg = el('svg', { width: size, height: size, class: 'svgplot' });
  const sx = v => pad + (v + lim) / (2 * lim) * (size - 2 * pad);
  const sy = v => size - pad - (v + lim) / (2 * lim) * (size - 2 * pad);

  // Shade the right (unstable) half plane.
  svg.appendChild(el('rect', {
    x: sx(0), y: pad, width: size - pad - sx(0), height: size - 2 * pad,
    fill: '#cf222e', 'fill-opacity': 0.06 }));
  svg.appendChild(el('line', { x1: sx(0), y1: pad, x2: sx(0), y2: size - pad,
    stroke: '#5c6b7a', 'stroke-width': 1 }));
  svg.appendChild(el('line', { x1: pad, y1: sy(0), x2: size - pad, y2: sy(0),
    stroke: '#5c6b7a', 'stroke-width': 1 }));

  const tickText = (x, y, txt, anchor) => {
    const t = el('text', { x, y, 'font-size': 10, fill: '#5c6b7a',
      'text-anchor': anchor || 'middle' });
    t.textContent = txt;
    svg.appendChild(t);
  };
  tickText(sx(lim / 1.25), sy(0) + 14, (lim / 1.25).toPrecision(2));
  tickText(sx(-lim / 1.25), sy(0) + 14, (-lim / 1.25).toPrecision(2));
  tickText(sx(0) - 6, sy(lim / 1.25), '+' + (lim / 1.25).toPrecision(2) + 'j', 'end');
  tickText(size - pad, sy(0) - 6, 'Re', 'end');
  tickText(sx(0) + 12, pad + 4, 'Im', 'start');

  for (const p of openPoles || []) {
    svg.appendChild(el('circle', { cx: sx(p.re ?? 0), cy: sy(p.im ?? 0), r: 5,
      fill: 'none', stroke: '#5c6b7a', 'stroke-width': 1.6 }));
  }
  for (const p of closedPoles || []) {
    svg.appendChild(el('circle', { cx: sx(p.re ?? 0), cy: sy(p.im ?? 0), r: 4,
      fill: (p.re ?? 0) < 0 ? '#1f6feb' : '#cf222e' }));
  }
  container.appendChild(svg);
}
