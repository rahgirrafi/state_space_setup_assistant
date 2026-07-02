/* Minimal SVG line charts (no dependencies). */

const NS = 'http://www.w3.org/2000/svg';
const COLORS = ['#1f6feb', '#cf222e', '#1a7f37', '#9a6700', '#8250df',
                '#bf3989', '#1b7c83'];

function el(tag, attrs) {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs || {})) e.setAttribute(k, v);
  return e;
}

/** series: [{name, values}] all sharing the x array t. */
export function renderLines(container, t, series, opts = {}) {
  container.innerHTML = '';
  const W = opts.width || 460, H = opts.height || 240;
  const padL = 48, padR = 12, padT = 12, padB = 30;
  if (!t || !t.length || !series.length) return;

  let ymin = Infinity, ymax = -Infinity;
  for (const s of series) {
    for (const v of s.values) {
      if (Number.isFinite(v)) { ymin = Math.min(ymin, v); ymax = Math.max(ymax, v); }
    }
  }
  if (!Number.isFinite(ymin)) return;
  if (ymin === ymax) { ymin -= 1; ymax += 1; }
  const yr = ymax - ymin;
  ymin -= yr * 0.05; ymax += yr * 0.05;

  const svg = el('svg', { width: W, height: H, class: 'svgplot' });
  const sx = v => padL + (v - t[0]) / (t[t.length - 1] - t[0] || 1) * (W - padL - padR);
  const sy = v => H - padB - (v - ymin) / (ymax - ymin) * (H - padT - padB);

  svg.appendChild(el('line', { x1: padL, y1: H - padB, x2: W - padR, y2: H - padB,
    stroke: '#5c6b7a' }));
  svg.appendChild(el('line', { x1: padL, y1: padT, x2: padL, y2: H - padB,
    stroke: '#5c6b7a' }));
  if (ymin < 0 && ymax > 0) {
    svg.appendChild(el('line', { x1: padL, y1: sy(0), x2: W - padR, y2: sy(0),
      stroke: '#d9e0e7' }));
  }

  const label = (x, y, txt, anchor = 'middle') => {
    const e2 = el('text', { x, y, 'font-size': 10, fill: '#5c6b7a',
      'text-anchor': anchor });
    e2.textContent = txt;
    svg.appendChild(e2);
  };
  label(padL, H - 8, t[0].toPrecision(2));
  label(W - padR, H - 8, t[t.length - 1].toPrecision(3), 'end');
  label(padL - 4, sy(ymin) - 2, ymin.toPrecision(2), 'end');
  label(padL - 4, sy(ymax) + 8, ymax.toPrecision(2), 'end');
  if (opts.xlabel) label((padL + W - padR) / 2, H - 8, opts.xlabel);

  series.forEach((s, i) => {
    const pts = [];
    for (let k = 0; k < t.length; k++) {
      const v = s.values[k];
      if (Number.isFinite(v)) pts.push(`${sx(t[k])},${sy(v)}`);
    }
    svg.appendChild(el('polyline', { points: pts.join(' '), fill: 'none',
      stroke: COLORS[i % COLORS.length], 'stroke-width': 1.8 }));
    // legend
    const lx = padL + 10, ly = padT + 14 + i * 15;
    svg.appendChild(el('line', { x1: lx, y1: ly - 4, x2: lx + 18, y2: ly - 4,
      stroke: COLORS[i % COLORS.length], 'stroke-width': 2.5 }));
    label(lx + 24, ly, s.name, 'start');
  });

  container.appendChild(svg);
}
