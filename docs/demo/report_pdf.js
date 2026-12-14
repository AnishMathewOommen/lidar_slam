// The result report as a PDF, made in the browser with no library, for phones: a PDF opens in any
// mail, chat or file app, where an .html attachment often does not. The content is the HTML
// report's (report.js reportContent). Each A4 page is drawn on a canvas, with the device's own
// fonts (so Japanese needs no embedded font), and stored as a JPEG; the OpenStreetMap link stays
// a link you can tap.
//
//   layoutReport(content, measure, imageSize) -> pages: [{ ops, links }]   (pure: points, A4)
//     measure(text, font) -> width in points; imageSize(src) -> { width, height } (pixels)
//   buildPdf(pages: [{ jpeg: Uint8Array, width, height (pixels), links }]) -> Uint8Array
//   reportPdf(content, document) -> Promise<Uint8Array>   (browser: canvas, Image)

export const PAGE_W = 595.28; // A4 in points
export const PAGE_H = 841.89;
const MARGIN = 42;
const CONTENT_W = PAGE_W - 2 * MARGIN;
const SCALE = 2.5; // canvas pixels per point (about 180 dpi)
const FAMILY = 'system-ui, -apple-system, "Segoe UI", "Hiragino Sans", "Noto Sans CJK JP", "Noto Sans JP", "Yu Gothic", sans-serif';
export const font = (size, weight = 400) => `${weight} ${size}px ${FAMILY}`;
const COLORS = { text: '#1d2330', note: '#636b7a', line: '#e3e6ec', link: '#1d4ed8',
  ready: ['#dcfce7', '#166534'], ready_with_warnings: ['#fef3c7', '#92400e'], action_required: ['#fee2e2', '#991b1b'] };

// Words, single CJK characters and runs of spaces, so that lines break between words in English
// and between characters in Japanese.
const TOKENS = /[　-ヿ㐀-鿿豈-﫿＀-￯]|[^\s　-ヿ㐀-鿿豈-﫿＀-￯]+|\s+/g;

const NO_LINE_START = /^[、。，．,.)）」』】〕〉》！？!?：；:;ー…・％%]$/;

export function wrapText(text, width, fontSpec, measure) {
  const lines = [];
  for (const paragraph of String(text).split('\n')) {
    let line = '';
    for (const token of paragraph.match(TOKENS) || ['']) {
      // Punctuation that may not start a line (、。）」 …) stays at the end of the line before.
      if (line && measure(line + token, fontSpec) > width && !NO_LINE_START.test(token)) {
        lines.push(line.trimEnd());
        line = /^\s+$/.test(token) ? '' : token;
      } else if (line && NO_LINE_START.test(token)) {
        line += token; // may run slightly past the margin, as in print
        continue;
      } else {
        line += token;
      }
      // A token wider than the line (a long path or topic list): cut it.
      while (measure(line, fontSpec) > width && line.length > 1) {
        let k = line.length - 1;
        while (k > 1 && measure(line.slice(0, k), fontSpec) > width) k -= 1;
        lines.push(line.slice(0, k));
        line = line.slice(k);
      }
    }
    lines.push(line.trimEnd());
  }
  return lines;
}

export function layoutReport(content, measure, imageSize) {
  const pages = [];
  let page = null;
  let y = 0;
  const newPage = () => {
    page = { ops: [], links: [] };
    pages.push(page);
    y = MARGIN;
  };
  const ensure = (h) => {
    if (y + h > PAGE_H - MARGIN && y > MARGIN + 1) newPage();
  };
  const text = (str, { size = 10.5, weight = 400, color = COLORS.text, x = MARGIN, width = CONTENT_W, lead = 1.45 } = {}) => {
    const f = font(size, weight);
    for (const line of wrapText(str, width, f, measure)) {
      ensure(size * lead);
      page.ops.push({ t: 'text', x, y: y + size, text: line, font: f, color });
      y += size * lead;
    }
  };
  const image = (src, maxW, maxH) => {
    const size = imageSize(src);
    if (!size || !size.width || !size.height) return;
    const s = Math.min(maxW / size.width, maxH / size.height);
    const w = size.width * s;
    const h = size.height * s;
    ensure(h + 4);
    page.ops.push({ t: 'image', src, x: MARGIN, y, w, h });
    y += h + 6;
  };

  newPage();
  text(content.title, { size: 20, weight: 700, lead: 1.3 });
  text(content.created, { size: 9.5, color: COLORS.note });
  y += 6;
  for (const section of content.sections) {
    ensure(48); // keep a heading with the start of its section
    y += 8;
    page.ops.push({ t: 'rect', x: MARGIN, y, w: CONTENT_W, h: 0.8, color: COLORS.line });
    y += 10;
    text(section.heading, { size: 13.5, weight: 700, lead: 1.35 });
    y += 2;
    for (const b of section.blocks) {
      if (b.kind === 'rows') {
        const size = b.small ? 8.5 : 10.5;
        const labelW = CONTENT_W * (b.small ? 0.34 : 0.36);
        for (const [label, value] of b.rows) {
          const f = font(size);
          const labelLines = wrapText(label, labelW - 8, font(size, 600), measure);
          const valueLines = wrapText(value, CONTENT_W - labelW, f, measure);
          const n = Math.max(labelLines.length, valueLines.length);
          ensure(n * size * 1.45);
          labelLines.forEach((l, k) => page.ops.push({ t: 'text', x: MARGIN, y: y + size + k * size * 1.45, text: l,
            font: font(size, 600), color: b.small ? COLORS.note : COLORS.text }));
          valueLines.forEach((l, k) => page.ops.push({ t: 'text', x: MARGIN + labelW, y: y + size + k * size * 1.45, text: l, font: f, color: COLORS.text }));
          y += n * size * 1.45 + 1;
        }
      } else if (b.kind === 'image') {
        image(b.src, CONTENT_W, 380);
        if (b.note) text(b.note, { size: 9.5, color: COLORS.note });
      } else if (b.kind === 'badge') {
        const f = font(10.5, 700);
        const w = measure(b.text, f) + 20;
        ensure(22);
        const [bg, fg] = COLORS[b.verdict] || COLORS.ready_with_warnings;
        page.ops.push({ t: 'rect', x: MARGIN, y, w, h: 19, color: bg, r: 9.5 });
        page.ops.push({ t: 'text', x: MARGIN + 10, y: y + 13.5, text: b.text, font: f, color: fg });
        y += 25;
      } else if (b.kind === 'list') {
        for (const item of b.items) {
          ensure(15);
          page.ops.push({ t: 'text', x: MARGIN + 4, y: y + 10.5, text: '•', font: font(10.5), color: COLORS.text });
          text(item, { x: MARGIN + 16, width: CONTENT_W - 16 });
        }
      } else if (b.kind === 'note') {
        text(b.text, { size: 9.5, color: COLORS.note });
      } else if (b.kind === 'text') {
        text(b.text);
      } else if (b.kind === 'issue') {
        ensure(b.image ? 120 : 30);
        text(`${b.n}. ${b.text}`, { weight: 600 });
        text(b.next, { size: 9.5, color: COLORS.note, x: MARGIN + 14, width: CONTENT_W - 14 });
        if (b.image) image(b.image, 300, 225);
        y += 4;
      } else if (b.kind === 'link') {
        text(b.text);
        const f = font(10.5, 600);
        ensure(16);
        page.ops.push({ t: 'text', x: MARGIN, y: y + 10.5, text: `${b.label} ↗`, font: f, color: COLORS.link });
        page.links.push({ x: MARGIN, y, w: measure(`${b.label} ↗`, f), h: 15, uri: b.href });
        y += 16;
      }
    }
  }
  y += 10;
  text(content.footer, { size: 8.5, color: COLORS.note });
  pages.forEach((p, k) => p.ops.push({ t: 'text', x: PAGE_W - MARGIN - 30, y: PAGE_H - 22, text: `${k + 1} / ${pages.length}`,
    font: font(8.5), color: COLORS.note }));
  return pages;
}

// A PDF of one JPEG per page (DCTDecode), each filling an A4 page, with URI link annotations
// (rectangles in layout points, y down).
export function buildPdf(pages) {
  const enc = new TextEncoder();
  const chunks = [];
  let length = 0;
  const offsets = [];
  const put = (data) => {
    const bytes = typeof data === 'string' ? enc.encode(data) : data;
    chunks.push(bytes);
    length += bytes.length;
  };
  const object = (n, body) => {
    offsets[n] = length;
    put(`${n} 0 obj\n`);
    for (const part of body) put(part);
    put('\nendobj\n');
  };
  const num = (v) => (Math.round(v * 100) / 100).toString();
  const pdfString = (s) => `(${String(s).replace(/[\\()]/g, (c) => `\\${c}`).replace(/[^\x20-\x7e]/g, '')})`;
  // 1: catalog, 2: pages, then per page: page, contents, image, and its links.
  let next = 3;
  const plan = pages.map((p) => {
    const ids = { page: next, contents: next + 1, image: next + 2, links: p.links.map((_, k) => next + 3 + k) };
    next += 3 + p.links.length;
    return ids;
  });
  put('%PDF-1.4\n%\xe2\xe3\xcf\xd3\n');
  object(1, ['<< /Type /Catalog /Pages 2 0 R >>']);
  object(2, [`<< /Type /Pages /Count ${pages.length} /Kids [${plan.map((ids) => `${ids.page} 0 R`).join(' ')}] >>`]);
  pages.forEach((p, k) => {
    const ids = plan[k];
    const annots = ids.links.length ? ` /Annots [${ids.links.map((n) => `${n} 0 R`).join(' ')}]` : '';
    object(ids.page, [`<< /Type /Page /Parent 2 0 R /MediaBox [0 0 ${num(PAGE_W)} ${num(PAGE_H)}] ` +
      `/Resources << /XObject << /Im0 ${ids.image} 0 R >> >> /Contents ${ids.contents} 0 R${annots} >>`]);
    const draw = `q ${num(PAGE_W)} 0 0 ${num(PAGE_H)} 0 0 cm /Im0 Do Q`;
    object(ids.contents, [`<< /Length ${draw.length} >>\nstream\n${draw}\nendstream`]);
    object(ids.image, [`<< /Type /XObject /Subtype /Image /Width ${p.width} /Height ${p.height} /ColorSpace /DeviceRGB ` +
      `/BitsPerComponent 8 /Filter /DCTDecode /Length ${p.jpeg.length} >>\nstream\n`, p.jpeg, '\nendstream']);
    p.links.forEach((l, j) => object(ids.links[j], [`<< /Type /Annot /Subtype /Link /Border [0 0 0] ` +
      `/Rect [${num(l.x)} ${num(PAGE_H - l.y - l.h)} ${num(l.x + l.w)} ${num(PAGE_H - l.y)}] ` +
      `/A << /S /URI /URI ${pdfString(l.uri)} >> >>`]));
  });
  const xref = length;
  put(`xref\n0 ${next}\n0000000000 65535 f \n`);
  for (let n = 1; n < next; n++) put(`${String(offsets[n]).padStart(10, '0')} 00000 n \n`);
  put(`trailer\n<< /Size ${next} /Root 1 0 R >>\nstartxref\n${xref}\n%%EOF\n`);
  const out = new Uint8Array(length);
  let o = 0;
  for (const c of chunks) {
    out.set(c, o);
    o += c.length;
  }
  return out;
}

function loadImage(src) {
  return new Promise((resolve) => {
    const img = new Image();
    img.onload = () => resolve(img);
    img.onerror = () => resolve(null);
    img.src = src;
  });
}

// Lays the report out with the page's fonts, draws each page and returns the PDF.
export async function reportPdf(content, doc = document) {
  const images = new Map();
  for (const s of content.sections) {
    for (const b of s.blocks) {
      for (const src of [b.kind === 'image' ? b.src : null, b.kind === 'issue' ? b.image : null]) {
        if (src && !images.has(src)) images.set(src, await loadImage(src));
      }
    }
  }
  const canvas = doc.createElement('canvas');
  canvas.width = Math.round(PAGE_W * SCALE);
  canvas.height = Math.round(PAGE_H * SCALE);
  const ctx = canvas.getContext('2d');
  const measure = (str, f) => {
    ctx.font = f;
    return ctx.measureText(str).width;
  };
  const pages = layoutReport(content, measure, (src) => {
    const img = images.get(src);
    return img ? { width: img.naturalWidth, height: img.naturalHeight } : null;
  });
  const out = [];
  for (const page of pages) {
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.setTransform(SCALE, 0, 0, SCALE, 0, 0);
    ctx.textBaseline = 'alphabetic';
    for (const op of page.ops) {
      if (op.t === 'text') {
        ctx.font = op.font;
        ctx.fillStyle = op.color;
        ctx.fillText(op.text, op.x, op.y);
      } else if (op.t === 'rect') {
        ctx.fillStyle = op.color;
        ctx.beginPath();
        if (op.r && ctx.roundRect) ctx.roundRect(op.x, op.y, op.w, op.h, op.r);
        else ctx.rect(op.x, op.y, op.w, op.h);
        ctx.fill();
      } else if (op.t === 'image') {
        const img = images.get(op.src);
        if (img) ctx.drawImage(img, op.x, op.y, op.w, op.h);
      }
    }
    const blob = await new Promise((resolve) => canvas.toBlob(resolve, 'image/jpeg', 0.88));
    out.push({ jpeg: new Uint8Array(await blob.arrayBuffer()), width: canvas.width, height: canvas.height, links: page.links });
  }
  return buildPdf(out);
}
