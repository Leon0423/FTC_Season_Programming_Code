(() => {
  'use strict';

  const canvas = document.getElementById('field');
  const ctx = canvas.getContext('2d');
  const staticLayer = document.createElement('canvas');
  staticLayer.width = canvas.width; staticLayer.height = canvas.height;
  const staticCtx = staticLayer.getContext('2d');
  const fieldBackground = new Image();
  fieldBackground.src = 'field.png';
  fieldBackground.onload = () => { state.render.fieldLayerDirty = true; renderField(); };
  const DEFAULT_FIELD = { widthInches: 144, heightInches: 144 };
  const DEFAULT_ROBOT = { lengthInches: 16, widthInches: 14, centerOffset: { xInches: 0, yInches: 0 } };
  const DEFAULT_UNITS = { distance: 'inches', angle: 'degrees', velocity: 'm/s' };
  const DEFAULT_COORDINATE = { origin: 'field-center', xPositive: 'forward', yPositive: 'left', headingPositive: 'ccw' };
  const VALIDATION = {
    minSegmentLengthInches: 0.1, endpointToleranceInches: 0.05,
    headingJumpWarningDeg: 45, eventOverlapToleranceInches: 0.1,
    fieldBoundsToleranceInches: 0.01, minVelocityMps: 0.01,
    arcLengthToleranceInches: 0.001
  };
  const FOOTPRINT = {
    maxArcStepInches: 0.25, maxHeadingStepDeg: 5,
    maxCornerDeviationInches: 0.01, toleranceInches: 0.01,
    maxSubdivisionDepth: 12
  };
  const state = {
    version: 2, units: clone(DEFAULT_UNITS), coordinateSystem: clone(DEFAULT_COORDINATE),
    field: clone(DEFAULT_FIELD), robot: clone(DEFAULT_ROBOT),
    startPose: { x: 0, y: 0, heading: 0 }, segments: [], events: [], sequence: [], obstacles: [], selected: 0,
    playing: false, animationDistance: 0, animationLastTimestamp: null, rafId: null,
    animationSpeed: 1, animationDirection: 1, showFieldMarkings: true,
    cache: null, validation: { errors: [], warnings: [] }, render: { canvasDirty: true, fieldLayerDirty: true }, undoStack: [], redoStack: [],
    transactionBefore: null, savedBaselineJson: '', draftTimer: null
  };
  const id = name => document.getElementById(name);
  const rad = degrees => Number(degrees) * Math.PI / 180;
  const deg = radians => radians * 180 / Math.PI;
  const meters = inches => inches * 0.0254;
  const finite = (value, fallback = 0) => Number.isFinite(Number(value)) ? Number(value) : fallback;
  const clamp = (value, lo, hi) => Math.max(lo, Math.min(hi, value));
  function clone(value) { return JSON.parse(JSON.stringify(value)); }
  const fmt = value => Number(value).toFixed(9).replace(/0+$/, '').replace(/\.$/, '') || '0';
  const wrapRadians = angle => ((angle % (2 * Math.PI)) + 3 * Math.PI) % (2 * Math.PI) - Math.PI;
  const angleDifference = (a, b) => wrapRadians(a - b);

  // Keep the editor inside one viewport. Side panels and detailed sections are
  // opt-in drawers so the field stays visible while editing common values.
  const appGrid = document.querySelector('.app-grid');
  function toggleDrawer(side, open) {
    const className = side + '-collapsed';
    appGrid.classList.toggle(className, open === false ? true : open === true ? false : !appGrid.classList.contains(className));
  }
  id('toggleSidebar').onclick = () => toggleDrawer('sidebar');
  id('openSidebar').onclick = () => toggleDrawer('sidebar', true);
  id('toggleInspector').onclick = () => toggleDrawer('inspector');
  id('openInspector').onclick = () => toggleDrawer('inspector', true);
  document.querySelectorAll('.inspector .field-section').forEach((section, index) => {
    const heading = section.querySelector('h3');
    if (!heading) return;
    const body = document.createElement('div');
    body.className = 'section-body';
    while (section.children.length > 1) body.appendChild(section.children[1]);
    const toggle = document.createElement('button');
    toggle.type = 'button'; toggle.className = 'section-toggle'; toggle.textContent = index <= 2 ? '⌃' : '⌄';
    toggle.title = '收合／展開此區塊';
    heading.appendChild(toggle); section.appendChild(body);
    if (index > 2) body.classList.add('is-hidden');
    toggle.onclick = () => {
      const hidden = body.classList.toggle('is-hidden');
      toggle.textContent = hidden ? '⌄' : '⌃';
    };
  });

  function defaultLine(start) {
    const p = start || state.startPose;
    return { type: 'line', name: '', color: '#00B4D8', locked: false, points: [{ x: p.x, y: p.y }, { x: p.x + 42, y: p.y }],
      heading: { mode: 'tangent', start: 0, end: 0, facingPoint: { x: 0, y: 0 }, pieces: [] }, maxVelocity: 0.5, endVelocity: 0 };
  }
  function defaultBezier(start) {
    const p = start || state.startPose;
    return { type: 'bezier', name: '', color: '#00B4D8', locked: false, points: [
      { x: p.x, y: p.y }, { x: p.x + 18, y: p.y },
      { x: p.x + 42, y: p.y + 30 }, { x: p.x + 12, y: p.y + 42 }
    ], heading: { mode: 'linear', start: 0, end: 90, facingPoint: { x: 0, y: 0 }, pieces: [] }, maxVelocity: 0.5, endVelocity: 0 };
  }
  function defaultThrough(start) {
    const p = start || state.startPose;
    const direction = p.x > state.field.widthInches / 3 ? -1 : 1;
    return { type: 'through', points: [
      { x: p.x, y: p.y }, { x: p.x + direction * 6, y: p.y + 8 },
      { x: p.x + direction * 12, y: p.y + 12 }, { x: p.x + direction * 18, y: p.y + 16 }
    ], heading: { mode: 'tangent', start: 0, end: 0, facingPoint: { x: 0, y: 0 }, pieces: [] }, maxVelocity: 0.5, endVelocity: 0 };
  }
  function selectedSegment() { return state.segments[state.selected] || null; }

  function viewport() {
    const scale = Math.min((canvas.width - 40) / state.field.widthInches,
      (canvas.height - 40) / state.field.heightInches);
    return { originX: canvas.width / 2, originY: canvas.height / 2, scale };
  }
  function fieldToCanvas(x, y, view) {
    const v = view || viewport();
    return { cx: v.originX + x * v.scale, cy: v.originY - y * v.scale };
  }
  function canvasToField(cx, cy) {
    const v = viewport();
    return { x: (cx - v.originX) / v.scale, y: (v.originY - cy) / v.scale };
  }
  // Uniform Catmull–Rom interpolation keeps every through point on the path.
  // The derivative is analytic so the same arc-length machinery works for all
  // path types instead of falling back to a visually-only polyline.
  function throughSpan(segment, t) {
    const points = segment.points, count = points.length - 1;
    if (count <= 0) return { i: 0, s: 0, scale: 1 };
    const u = clamp(t, 0, 1) * count;
    return { i: Math.min(count - 1, Math.floor(u)), s: Math.min(1, u - Math.floor(u)), scale: count };
  }
  function catmullRom(segment, t) {
    const p = segment.points, span = throughSpan(segment, t), i = span.i, s = span.s;
    const p0 = p[Math.max(0, i - 1)], p1 = p[i], p2 = p[i + 1], p3 = p[Math.min(p.length - 1, i + 2)];
    const s2 = s * s, s3 = s2 * s;
    return {
      x: 0.5 * ((2 * p1.x) + (-p0.x + p2.x) * s + (2*p0.x - 5*p1.x + 4*p2.x - p3.x) * s2 + (-p0.x + 3*p1.x - 3*p2.x + p3.x) * s3),
      y: 0.5 * ((2 * p1.y) + (-p0.y + p2.y) * s + (2*p0.y - 5*p1.y + 4*p2.y - p3.y) * s2 + (-p0.y + 3*p1.y - 3*p2.y + p3.y) * s3)
    };
  }
  function catmullRomDerivative(segment, t) {
    const p = segment.points, span = throughSpan(segment, t), i = span.i, s = span.s, scale = span.scale;
    const p0 = p[Math.max(0, i - 1)], p1 = p[i], p2 = p[i + 1], p3 = p[Math.min(p.length - 1, i + 2)];
    const s2 = s * s;
    return {
      x: scale * 0.5 * ((-p0.x+p2.x) + 2*(2*p0.x-5*p1.x+4*p2.x-p3.x)*s + 3*(-p0.x+3*p1.x-3*p2.x+p3.x)*s2),
      y: scale * 0.5 * ((-p0.y+p2.y) + 2*(2*p0.y-5*p1.y+4*p2.y-p3.y)*s + 3*(-p0.y+3*p1.y-3*p2.y+p3.y)*s2)
    };
  }
  function positionAt(segment, t) {
    const q = clamp(t, 0, 1);
    if (segment.type === 'line') {
      const a = segment.points[0], b = segment.points[1];
      return { x: a.x + (b.x - a.x) * q, y: a.y + (b.y - a.y) * q };
    }
    if (segment.type === 'through') return catmullRom(segment, q);
    const p = segment.points, u = 1 - q;
    return {
      x: u*u*u*p[0].x + 3*u*u*q*p[1].x + 3*u*q*q*p[2].x + q*q*q*p[3].x,
      y: u*u*u*p[0].y + 3*u*u*q*p[1].y + 3*u*q*q*p[2].y + q*q*q*p[3].y
    };
  }
  function derivativeAt(segment, t) {
    if (segment.type === 'line') return {
      x: segment.points[1].x - segment.points[0].x, y: segment.points[1].y - segment.points[0].y
    };
    if (segment.type === 'through') return catmullRomDerivative(segment, clamp(t, 0, 1));
    const p = segment.points, u = 1 - t;
    return {
      x: 3*u*u*(p[1].x-p[0].x) + 6*u*t*(p[2].x-p[1].x) + 3*t*t*(p[3].x-p[2].x),
      y: 3*u*u*(p[1].y-p[0].y) + 6*u*t*(p[2].y-p[1].y) + 3*t*t*(p[3].y-p[2].y)
    };
  }
  function tangentAt(segment, t) {
    const d = derivativeAt(segment, clamp(t, 0, 1)), magnitude = Math.hypot(d.x, d.y);
    if (magnitude > 1e-12 && Number.isFinite(magnitude)) return { x: d.x/magnitude, y: d.y/magnitude, valid: true };
    for (let i = 1; i <= 12; i++) {
      const delta = i / 120;
      for (const q of [t - delta, t + delta]) {
        if (q < 0 || q > 1) continue;
        const n = derivativeAt(segment, q), m = Math.hypot(n.x, n.y);
        if (m > 1e-12 && Number.isFinite(m)) return { x: n.x/m, y: n.y/m, valid: true };
      }
    }
    return { x: 0, y: 0, valid: false };
  }
  function headingAt(segment, t, tangent) {
    if (segment.heading.mode === 'constant') return rad(segment.heading.start);
    if (segment.heading.mode === 'linear') {
      return wrapRadians(rad(segment.heading.start) +
        angleDifference(rad(segment.heading.end), rad(segment.heading.start)) * clamp(t, 0, 1));
    }
    if (segment.heading.mode === 'facingPoint') {
      const target = segment.heading.facingPoint || { x: 0, y: 0 }, point = positionAt(segment, t);
      const dx = target.x - point.x, dy = target.y - point.y;
      if (Math.hypot(dx, dy) <= 1e-9) throw new Error('Facing Point 與路徑位置重合。');
      return Math.atan2(dy, dx);
    }
    if (segment.heading.mode === 'piecewise') {
      const pieces = [{ at: 0, angle: segment.heading.start }]
        .concat(Array.isArray(segment.heading.pieces) ? segment.heading.pieces : [])
        .concat([{ at: 1, angle: segment.heading.end }])
        .sort((a, b) => a.at - b.at);
      const q = clamp(t, 0, 1);
      for (let i = 0; i < pieces.length - 1; i++) {
        const a = pieces[i], b = pieces[i + 1];
        if (q <= b.at || i === pieces.length - 2) {
          const u = b.at - a.at <= 1e-9 ? 0 : (q - a.at) / (b.at - a.at);
          return wrapRadians(rad(a.angle) + angleDifference(rad(b.angle), rad(a.angle)) * clamp(u, 0, 1));
        }
      }
    }
    if (!tangent.valid) throw new Error('找不到有效切線，無法計算 heading。');
    const h = Math.atan2(tangent.y, tangent.x);
    return segment.heading.mode === 'reversedTangent' ? wrapRadians(h + Math.PI) : h;
  }

  function simpson(f, a, b, fa, fm, fb) { return (b-a) * (fa + 4*fm + fb) / 6; }
  function adaptiveSimpson(f, a, b, fa, fm, fb, whole, epsilon, depth) {
    const m = (a+b)/2, lm = (a+m)/2, rm = (m+b)/2;
    const flm = f(lm), frm = f(rm);
    const left = simpson(f, a, m, fa, flm, fm), right = simpson(f, m, b, fm, frm, fb);
    const delta = left + right - whole;
    if (depth <= 0 || Math.abs(delta) <= 15*epsilon) return left + right + delta/15;
    return adaptiveSimpson(f, a, m, fa, flm, fm, left, epsilon/2, depth-1)
      + adaptiveSimpson(f, m, b, fm, frm, fb, right, epsilon/2, depth-1);
  }
  function arcLengthBetween(segment, a, b) {
    if (b <= a) return 0;
    const f = t => Math.hypot(derivativeAt(segment, t).x, derivativeAt(segment, t).y);
    const m = (a+b)/2, fa = f(a), fm = f(m), fb = f(b), whole = simpson(f, a, b, fa, fm, fb);
    return adaptiveSimpson(f, a, b, fa, fm, fb, whole,
      Math.min(VALIDATION.arcLengthToleranceInches, Math.max(1e-7, (b-a)*1e-4)), 18);
  }
  function buildLocalArcTable(segment) {
    const length = arcLengthBetween(segment, 0, 1), table = [{ t: 0, localDistance: 0 }];
    if (!Number.isFinite(length) || length <= 1e-12) {
      table.push({ t: 1, localDistance: 0 }); return { table, length: 0 };
    }
    const f = t => Math.hypot(derivativeAt(segment, t).x, derivativeAt(segment, t).y);
    function split(a, b, fa, fm, fb, whole, depth, distance) {
      const m = (a+b)/2, lm = (a+m)/2, rm = (m+b)/2, flm = f(lm), frm = f(rm);
      const left = simpson(f, a, m, fa, flm, fm), right = simpson(f, m, b, fm, frm, fb);
      const delta = left + right - whole;
      if (depth <= 0 || Math.abs(delta) <= 15*VALIDATION.arcLengthToleranceInches) {
        table.push({ t: b, localDistance: distance + Math.max(0, left + right + delta/15) });
        return table[table.length-1].localDistance;
      }
      const leftDistance = split(a, m, fa, flm, fm, left, depth-1, distance);
      return split(m, b, fm, frm, fb, right, depth-1, leftDistance);
    }
    const fa = f(0), fm = f(0.5), fb = f(1);
    split(0, 1, fa, fm, fb, simpson(f, 0, 1, fa, fm, fb), 18, 0);
    table[table.length-1].localDistance = length;
    return { table, length };
  }
  function invertLocalDistance(local, segment, distance, fast) {
    if (local.length <= 1e-12) return 0;
    const target = clamp(distance, 0, local.length), table = local.table;
    let low = 0, high = table.length-1;
    while (high-low > 1) {
      const mid = (low+high)>>1;
      if (table[mid].localDistance < target) low = mid; else high = mid;
    }
    const a = table[low], b = table[high], span = b.localDistance - a.localDistance;
    if (span <= 1e-12) return a.t;
    if (fast) {
      // The local table already contains a dense arc-length parameterization.
      // This interpolation path is used for animation frames only.
      return clamp(a.t + (b.t - a.t) * (target - a.localDistance) / span, a.t, b.t);
    }
    let left = a.t, right = b.t, base = a.localDistance;
    for (let i = 0; i < 28; i++) {
      const mid = (left+right)/2, current = base + arcLengthBetween(segment, left, mid);
      if (current < target) left = mid; else right = mid;
    }
    return (left+right)/2;
  }
  function invalidateGeometry() { state.cache = null; state.render.canvasDirty = true; }
  function ensureCache() {
    if (state.cache) return state.cache;
    const playableSegments = [], all = [];
    let totalLength = 0;
    state.segments.forEach((segment, originalSegmentIndex) => {
      const local = buildLocalArcTable(segment);
      const item = { originalSegmentIndex, startDistance: totalLength,
        endDistance: totalLength + local.length, length: local.length, local };
      all.push(item);
      if (local.length > 1e-9) { playableSegments.push(item); totalLength += local.length; }
    });
    state.cache = { all, playableSegments, totalLength, globalLut: [] };
    const cache = state.cache;
    const add = distance => {
      const sample = sampleFromCache(distance);
      if (sample && (!cache.globalLut.length || distance > cache.globalLut[cache.globalLut.length-1].distance + 1e-9))
        cache.globalLut.push(sample);
    };
    playableSegments.forEach((p, index) => {
      add(p.startDistance);
      for (let d = p.startDistance + 0.5; d < p.endDistance - 1e-9; d += 0.5) add(d);
      if (index === playableSegments.length-1) add(p.endDistance);
    });
    return cache;
  }
  function sampleFromCache(distance, fast) {
    const cache = state.cache;
    if (!cache || !cache.playableSegments.length) return null;
    const target = clamp(distance, 0, cache.totalLength);
    let chosen = cache.playableSegments[cache.playableSegments.length-1];
    for (const candidate of cache.playableSegments) {
      const last = candidate === cache.playableSegments[cache.playableSegments.length-1];
      if (target >= candidate.startDistance && (target < candidate.endDistance || last)) { chosen = candidate; break; }
    }
    const segment = state.segments[chosen.originalSegmentIndex];
    const localDistance = clamp(target - chosen.startDistance, 0, chosen.length);
    const t = invertLocalDistance(chosen.local, segment, localDistance, fast);
    const point = positionAt(segment, t), tangent = tangentAt(segment, t);
    let heading = NaN;
    try { heading = headingAt(segment, t, tangent); } catch (error) {}
    return { distance: target, localDistance, segmentIndex: chosen.originalSegmentIndex, t,
      x: point.x, y: point.y, point, tangent, tangentX: tangent.x, tangentY: tangent.y, heading,
      maxVelocity: segment.maxVelocity, endVelocity: segment.endVelocity };
  }
  function sampleAtDistance(distance, fast) { ensureCache(); return sampleFromCache(distance, fast); }

  function normalizeSegment(raw, previousEnd) {
    const type = raw && ['bezier', 'through'].includes(raw.type) ? raw.type : 'line';
    const count = type === 'bezier' ? 4 : (type === 'through' ? Math.max(3, Array.isArray(raw.points) ? raw.points.length : 4) : 2), points = [], values = raw && Array.isArray(raw.points) ? raw.points : [];
    let fallback = previousEnd || clone(state.startPose);
    for (let i = 0; i < count; i++) {
      const p = { x: finite(values[i] && values[i].x, fallback.x), y: finite(values[i] && values[i].y, fallback.y) };
      points.push(p); fallback = p;
    }
    const h = raw && raw.heading || {}, modes = ['tangent','reversedTangent','constant','linear','facingPoint','piecewise'];
    const facing = h.facingPoint || {};
    const pieces = Array.isArray(h.pieces) ? h.pieces.map(piece => ({ at: clamp(finite(piece.at, 0.5), 0, 1), angle: finite(piece.angle, 0) })) : [];
    return { type, points, name: String(raw && raw.name || ''), color: String(raw && raw.color || '#00B4D8'), locked: Boolean(raw && raw.locked),
      heading: { mode: modes.includes(h.mode) ? h.mode : 'tangent', start: finite(h.start, 0), end: finite(h.end, 0),
        facingPoint: { x: finite(facing.x, 0), y: finite(facing.y, 0) }, pieces },
      maxVelocity: finite(raw && raw.maxVelocity, 0.5), endVelocity: Math.max(0, finite(raw && raw.endVelocity, 0)) };
  }
  function migrateV1ToV2(document) {
    const coordinate = document.coordinateSystem;
    const coordinateIsCanonicalObject = coordinate && coordinate.origin === 'field-center'
      && coordinate.xPositive === 'forward' && coordinate.yPositive === 'left' && coordinate.headingPositive === 'ccw';
    const coordinateIsCanonicalString = typeof coordinate === 'string' && /\+x(?:\s*=\s*|\s+)forward/i.test(coordinate)
      && /\+y(?:\s*=\s*|\s+)left/i.test(coordinate) && /ccw/i.test(coordinate);
    if (!(coordinateIsCanonicalObject || coordinateIsCanonicalString)) {
      throw new Error('v1 缺少可確認的座標系，拒絕直接假定為 v2。');
    }
    if (document.units && document.units !== 'inches' && document.units.distance !== 'inches') throw new Error('v1 距離單位不是 inches。');
    return { version: 2, units: clone(DEFAULT_UNITS), coordinateSystem: clone(DEFAULT_COORDINATE),
      field: document.field || clone(DEFAULT_FIELD), robot: document.robot || clone(DEFAULT_ROBOT),
      startPose: document.startPose || { x: 0, y: 0, heading: 0 },
      segments: document.segments || [], events: (document.events || []).map(event => ({
        name: event.name, distanceInches: event.distanceInches !== undefined ? event.distanceInches : event.distance
      })), sequence: document.sequence || [], obstacles: document.obstacles || [] };
  }
  function validateV2(document) {
    if (!document || ![2, '2.0.0', '2'].includes(document.version)) throw new Error('只接受 JSON v2 文件。');
    if (!document.units || document.units.distance !== 'inches' || document.units.angle !== 'degrees'
      || document.units.velocity !== 'm/s') throw new Error('JSON v2 units 不符合規格。');
    const coordinate = document.coordinateSystem;
    if (!coordinate || coordinate.origin !== 'field-center' || coordinate.xPositive !== 'forward'
      || coordinate.yPositive !== 'left' || coordinate.headingPositive !== 'ccw') {
      throw new Error('JSON v2 coordinateSystem 不符合 canonical 座標。');
    }
    return document;
  }
  function migrateDocument(document) {
    switch (document && document.version) {
      case 1: return migrateV1ToV2(document);
      case '1.5.0': case '1': return migrateV1ToV2(document);
      case 2: return validateV2(document);
      case '2': case '2.0.0': return validateV2(document);
      default: throw new Error('Unsupported document version');
    }
  }
  function normalizeDocument(document) {
    document = migrateDocument(document);
    const field = { widthInches: Math.max(1, finite(document.field && document.field.widthInches, 144)),
      heightInches: Math.max(1, finite(document.field && document.field.heightInches, 144)) };
    const rawRobot = document.robot || {};
    const robot = { lengthInches: Math.max(0, finite(rawRobot.lengthInches, 16)),
      widthInches: Math.max(0, finite(rawRobot.widthInches, 14)),
      centerOffset: { xInches: finite(rawRobot.centerOffset && rawRobot.centerOffset.xInches, 0),
        yInches: finite(rawRobot.centerOffset && rawRobot.centerOffset.yInches, 0) } };
    const startPose = { x: finite(document.startPose && document.startPose.x, 0),
      y: finite(document.startPose && document.startPose.y, 0),
      heading: finite(document.startPose && document.startPose.heading, 0) };
    const segments = [], events = Array.isArray(document.events) ? document.events.map(event => ({
      name: String(event && event.name || 'event'),
      distanceInches: Math.max(0, finite(event && event.distanceInches, 0))
    })).filter(event => event.name.trim()) : [];
    let previousEnd = null;
    (Array.isArray(document.segments) ? document.segments : []).forEach(raw => {
      const segment = normalizeSegment(raw, previousEnd); segments.push(segment);
      previousEnd = segment.points[segment.points.length-1];
    });
    const sequence = Array.isArray(document.sequence) ? document.sequence.map(node => ({
      type: node && node.type === 'wait' ? 'wait' : 'path', durationMs: Math.max(0, finite(node && node.durationMs, 0)),
      segmentIndex: Math.max(0, Math.floor(finite(node && node.segmentIndex, 0))), label: String(node && node.label || '')
    })) : [];
    const obstacles = Array.isArray(document.obstacles) ? document.obstacles.map(obstacle => {
      const points = Array.isArray(obstacle && obstacle.points) ? obstacle.points.map(point => ({ x: finite(point && point.x, 0), y: finite(point && point.y, 0) })) : [];
      return { id: String(obstacle && obstacle.id || ''), name: String(obstacle && obstacle.name || 'Obstacle'), points };
    }).filter(obstacle => obstacle.points.length >= 3) : [];
    return { version: 2, units: clone(DEFAULT_UNITS), coordinateSystem: clone(DEFAULT_COORDINATE),
      field, robot, startPose, segments, events, sequence, obstacles };
  }
  function currentStartPose() {
    if (!state.segments.length) return clone(state.startPose);
    const segment = state.segments[0], t = tangentAt(segment, 0);
    let heading = state.startPose.heading;
    try { heading = deg(headingAt(segment, 0, t)); } catch (error) {}
    return { x: segment.points[0].x, y: segment.points[0].y, heading };
  }
  function toDocument() {
    return { version: 2, units: clone(state.units), coordinateSystem: clone(state.coordinateSystem),
      field: clone(state.field), robot: clone(state.robot), startPose: state.segments.length ? currentStartPose() : clone(state.startPose),
      segments: clone(state.segments), events: clone(state.events), sequence: clone(state.sequence), obstacles: clone(state.obstacles) };
  }
  function serializeDocument() { return JSON.stringify(toDocument(), null, 0); }
  function prettyDocument() { return JSON.stringify(toDocument(), null, 2); }
  function applyDocument(document, resetHistory) {
    const d = normalizeDocument(document);
    state.version = d.version; state.units = d.units; state.coordinateSystem = d.coordinateSystem;
    state.field = d.field; state.robot = d.robot; state.startPose = d.startPose;
    state.segments = d.segments; state.events = d.events; state.sequence = d.sequence || []; state.obstacles = d.obstacles || [];
    state.selected = clamp(state.selected, 0, Math.max(0, d.segments.length-1));
    state.playing = false; state.animationDistance = 0; state.animationLastTimestamp = null; invalidateGeometry();
    state.render.fieldLayerDirty = true;
    if (resetHistory) { state.undoStack = []; state.redoStack = []; }
    renderAll();
  }
  function loadDocument(document) {
    applyDocument(document, true); state.savedBaselineJson = serializeDocument(); updateSavedState();
    setStatus('JSON 已成功載入。');
  }
  function beginTransaction() { if (state.transactionBefore === null) state.transactionBefore = serializeDocument(); }
  function commitTransaction() {
    if (state.transactionBefore === null) return;
    const before = state.transactionBefore; state.transactionBefore = null; const after = serializeDocument();
    if (before !== after) { state.undoStack.push(before); if (state.undoStack.length > 50) state.undoStack.shift(); state.redoStack = []; }
    invalidateGeometry(); renderAll();
  }
  function cancelTransaction() {
    if (state.transactionBefore === null) return;
    const before = state.transactionBefore; state.transactionBefore = null;
    try { applyDocument(JSON.parse(before), false); } catch (error) { setStatus('無法取消操作：' + error.message); }
  }
  function undo() {
    if (!state.undoStack.length) return;
    const current = serializeDocument(), previous = state.undoStack.pop(); state.redoStack.push(current);
    applyDocument(JSON.parse(previous), false); setStatus('已復原。');
  }
  function redo() {
    if (!state.redoStack.length) return;
    const current = serializeDocument(), next = state.redoStack.pop(); state.undoStack.push(current);
    applyDocument(JSON.parse(next), false); setStatus('已重做。');
  }

  function footprintCorners(sample) {
    const h = sample.heading, cos = Math.cos(h), sin = Math.sin(h), l = state.robot.lengthInches/2, w = state.robot.widthInches/2;
    return [
      { x: state.robot.centerOffset.xInches+l, y: state.robot.centerOffset.yInches+w },
      { x: state.robot.centerOffset.xInches+l, y: state.robot.centerOffset.yInches-w },
      { x: state.robot.centerOffset.xInches-l, y: state.robot.centerOffset.yInches+w },
      { x: state.robot.centerOffset.xInches-l, y: state.robot.centerOffset.yInches-w }
    ].map(p => ({ x: sample.x + p.x*cos - p.y*sin, y: sample.y + p.x*sin + p.y*cos }));
  }
  function polygonIntersects(a, b) {
    const polygons = [a, b];
    for (const polygon of polygons) for (let i = 0; i < polygon.length; i++) {
      const p = polygon[i], q = polygon[(i + 1) % polygon.length], axis = { x: -(q.y - p.y), y: q.x - p.x };
      const project = shape => shape.reduce((range, point) => {
        const value = point.x * axis.x + point.y * axis.y;
        return [Math.min(range[0], value), Math.max(range[1], value)];
      }, [Infinity, -Infinity]);
      const pa = project(a), pb = project(b);
      if (pa[1] < pb[0] - FOOTPRINT.toleranceInches || pb[1] < pa[0] - FOOTPRINT.toleranceInches) return false;
    }
    return true;
  }
  function obstacleCollision(corners) {
    return state.obstacles.find(obstacle => polygonIntersects(corners, obstacle.points));
  }
  function pushErrorOnce(errors, message) { if (!errors.includes(message)) errors.push(message); }
  function checkFootprint(cache, start, end, depth, errors) {
    const a = sampleAtDistance(start), b = sampleAtDistance(end), middle = sampleAtDistance((start+end)/2);
    if (!a || !b || !middle || !Number.isFinite(a.heading) || !Number.isFinite(b.heading)) {
      pushErrorOnce(errors, 'Robot footprint 無法證明安全。'); return true;
    }
    const arc = end-start, headingStep = Math.abs(deg(angleDifference(b.heading, a.heading)));
    if (depth < FOOTPRINT.maxSubdivisionDepth && (arc > FOOTPRINT.maxArcStepInches || headingStep > FOOTPRINT.maxHeadingStepDeg)) {
      const mid = (start+end)/2; return checkFootprint(cache, start, mid, depth+1, errors) || checkFootprint(cache, mid, end, depth+1, errors);
    }
    const corners = footprintCorners(a).concat(footprintCorners(middle), footprintCorners(b));
    const xs = corners.map(p => p.x), ys = corners.map(p => p.y), margin = FOOTPRINT.toleranceInches + FOOTPRINT.maxCornerDeviationInches;
    if (Math.min(...xs) - margin < -state.field.widthInches/2 || Math.max(...xs) + margin > state.field.widthInches/2
      || Math.min(...ys) - margin < -state.field.heightInches/2 || Math.max(...ys) + margin > state.field.heightInches/2) {
      pushErrorOnce(errors, 'Robot footprint 超出場地邊界，首次碰撞約在 ' + start.toFixed(2) + '–' + end.toFixed(2) + ' inches。'); return true;
    }
    const hit = obstacleCollision(footprintCorners(a)) || obstacleCollision(footprintCorners(middle)) || obstacleCollision(footprintCorners(b));
    if (hit) { pushErrorOnce(errors, 'Robot footprint 與障礙物「' + hit.name + '」相交，首次碰撞約在 ' + start.toFixed(2) + '–' + end.toFixed(2) + ' inches。'); return true; }
    return false;
  }
  function validate() {
    const errors = [], warnings = [], cache = ensureCache();
    if (!cache.playableSegments.length) warnings.push('沒有有效 Segment，無法播放。');
    state.segments.forEach((segment, index) => {
      const playable = cache.playableSegments.find(p => p.originalSegmentIndex === index);
      if (!playable || playable.length <= 1e-9) errors.push('第 ' + (index+1) + ' 段是零長度段。');
      else if (playable.length < VALIDATION.minSegmentLengthInches) errors.push('第 ' + (index+1) + ' 段長度小於 0.1 inches。');
      if (!Number.isFinite(segment.maxVelocity) || segment.maxVelocity < VALIDATION.minVelocityMps)
        errors.push('第 ' + (index+1) + ' 段 maxVelocity 必須至少為 0.01 m/s。');
      const local = cache.all.find(item => item.originalSegmentIndex === index);
      if (local && local.local.table.some(entry => !tangentAt(segment, entry.t).valid)) {
        errors.push('第 ' + (index+1) + ' 段存在沒有有效切線的 Bézier 導數。');
      }
      try { headingAt(segment, 0, tangentAt(segment, 0)); headingAt(segment, 1, tangentAt(segment, 1)); }
      catch (error) { errors.push('第 ' + (index+1) + ' 段：' + error.message); }
      if (segment.heading.mode === 'piecewise') (segment.heading.pieces || []).forEach(piece => {
        if (piece.at <= 0 || piece.at >= 1) warnings.push('第 ' + (index+1) + ' 段 Piecewise 節點應位於 0 與 1 之間。');
      });
      if (index > 0) {
        const previous = state.segments[index-1], a = previous.points[previous.points.length-1], b = segment.points[0];
        const gap = Math.hypot(a.x-b.x, a.y-b.y);
        if (gap > VALIDATION.endpointToleranceInches) errors.push('段落端點間隙 ' + gap.toFixed(3) + ' inches，禁止 Java Export。');
        else if (gap > 1e-9) warnings.push('段落端點間隙 ' + gap.toFixed(3) + ' inches。');
        try {
          const jump = Math.abs(deg(angleDifference(headingAt(segment,0,tangentAt(segment,0)),
            headingAt(previous,1,tangentAt(previous,1)))));
          if (jump > VALIDATION.headingJumpWarningDeg) warnings.push('第 ' + index + ' 段至第 ' + (index+1) + ' 段 heading 跳變 ' + jump.toFixed(1) + '°。');
        } catch (error) {}
      }
    });
    if (state.segments.length) {
      const firstSegment = state.segments[0], p = firstSegment.points[0], gap = Math.hypot(p.x-state.startPose.x, p.y-state.startPose.y);
      if (gap > 1e-9) warnings.push('startPose 位置與第一段起點不一致；匯出時使用第一段起點。');
      try {
        const headingGap = Math.abs(deg(angleDifference(headingAt(firstSegment, 0, tangentAt(firstSegment, 0)), rad(state.startPose.heading))));
        if (headingGap > 1e-6) warnings.push('startPose heading 不覆蓋第一段 Heading Mode，匯出時使用段落 heading。');
      } catch (error) {}
    }
    state.events.forEach(event => { if (event.distanceInches > cache.totalLength + VALIDATION.eventOverlapToleranceInches)
      warnings.push('事件 ' + event.name + ' 超過路徑終點。'); });
    for (let i=0; i<state.events.length; i++) for (let j=i+1; j<state.events.length; j++)
      if (Math.abs(state.events[i].distanceInches-state.events[j].distanceInches) <= VALIDATION.eventOverlapToleranceInches)
        warnings.push('事件 ' + state.events[i].name + ' 與 ' + state.events[j].name + ' 距離重疊。');
    cache.playableSegments.forEach(p => checkFootprint(cache, p.startDistance, p.endDistance, 0, errors));
    return { errors, warnings };
  }
  function updateValidation() {
    state.validation = validate();
    id('validationOutput').textContent = state.validation.errors.concat(state.validation.warnings)
      .map((text, i) => (i < state.validation.errors.length ? 'Error: ' : 'Warning: ') + text).join('\n') || 'Validation OK';
    id('copyJava').disabled = state.validation.errors.length > 0;
    id('play').disabled = state.validation.errors.length > 0 || !ensureCache().playableSegments.length;
  }
  function setStatus(message) { id('status').textContent = message; }
  function updateSavedState() {
    const saved = state.savedBaselineJson === serializeDocument();
    id('savedState').textContent = saved ? 'Saved' : 'Unsaved';
    id('savedState').style.color = saved ? '#86efac' : '#fca5a5';
  }

  function updateSegmentSelect() {
    const select = id('segmentSelect'); select.innerHTML = '';
    if (!state.segments.length) { select.innerHTML = '<option value="-1">（沒有路徑段）</option>'; return; }
    state.segments.forEach((segment, i) => {
      const option = document.createElement('option'); option.value = String(i);
      option.textContent = (i+1) + ': ' + (segment.type === 'line' ? '直線' : 'Bézier'); select.appendChild(option);
    });
    select.value = String(state.selected);
  }
  function renderPathList() {
    const list = id('pathList');
    if (!list) return;
    list.innerHTML = '';
    state.segments.forEach((segment, index) => {
      const row = document.createElement('button');
      row.className = 'path-row' + (index === state.selected ? ' selected' : '');
      row.innerHTML = '<span class="path-dot" style="background:' + segment.color + '"></span><span>' + (segment.name || ('Path ' + (index + 1))) + '</span><small>' + segment.type.toUpperCase() + '</small>';
      row.onclick = () => { state.selected = index; renderAll(); };
      row.title = segment.locked ? '已鎖定' : '點擊選取';
      list.appendChild(row);
    });
    if (!state.segments.length) list.innerHTML = '<div class="subtle">尚未建立路徑段</div>';
    const sequence = id('sequenceList');
    if (sequence) {
      sequence.innerHTML = state.sequence.map((node, i) => '<div class="sequence-row"><span>' + (node.type === 'wait' ? '⏱ 等待 ' + node.durationMs + ' ms' : '↳ Path ' + (node.segmentIndex + 1)) + '</span><button data-sequence="' + i + '">×</button></div>').join('');
      sequence.querySelectorAll('button[data-sequence]').forEach(button => button.onclick = () => {
        beginTransaction(); state.sequence.splice(Number(button.dataset.sequence), 1); commitTransaction();
      });
    }
  }
  function loadControls() {
    const segment = selectedSegment(); if (!segment) return;
    id('segmentName').value = segment.name; id('segmentColor').value = /^#[0-9a-f]{6}$/i.test(segment.color) ? segment.color : '#00B4D8';
    id('headingMode').value = segment.heading.mode; id('headingStart').value = segment.heading.start;
    id('headingEnd').value = segment.heading.end; id('facingX').value = segment.heading.facingPoint.x; id('facingY').value = segment.heading.facingPoint.y;
    const middle = segment.heading.pieces && segment.heading.pieces[0]; id('piecewiseAngle').value = middle ? middle.angle : segment.heading.end; id('piecewiseAt').value = middle ? middle.at : 0.5;
    id('maxVelocity').value = segment.maxVelocity; id('endVelocity').value = segment.endVelocity;
    id('robotLength').value = state.robot.lengthInches; id('robotWidth').value = state.robot.widthInches; id('robotOffsetX').value = state.robot.centerOffset.xInches; id('robotOffsetY').value = state.robot.centerOffset.yInches;
  }
  function renderEvents() {
    const list = id('events'); list.innerHTML = '';
    state.events.forEach((event, index) => {
      const li = document.createElement('li'); li.textContent = event.name + ' @ ' + event.distanceInches.toFixed(1) + ' in ';
      const remove = document.createElement('button'); remove.textContent = '刪除'; remove.style.padding = '2px 5px';
      remove.onclick = () => { beginTransaction(); state.events.splice(index, 1); commitTransaction(); };
      li.appendChild(remove); list.appendChild(li);
    });
  }
  function renderObstacles() {
    const list = id('obstacles'); if (!list) return;
    list.innerHTML = state.obstacles.map((obstacle, index) => {
      const cx = obstacle.points.reduce((sum, point) => sum + point.x, 0) / obstacle.points.length;
      const cy = obstacle.points.reduce((sum, point) => sum + point.y, 0) / obstacle.points.length;
      return '<li>' + obstacle.name + ' @ ' + cx.toFixed(1) + ', ' + cy.toFixed(1) + ' <button data-obstacle="' + index + '">刪除</button></li>';
    }).join('');
    list.querySelectorAll('button[data-obstacle]').forEach(button => button.onclick = () => { beginTransaction(); state.obstacles.splice(Number(button.dataset.obstacle), 1); commitTransaction(); });
  }
  function generateJava() {
    if (state.validation.errors.length) return 'Java Export blocked：請先修正 Validation Error。';
    const lines = ['PathSequence autoPath = new PathSequence()'];
    const pose = p => 'new Pose2d(' + fmt(meters(p.x)) + ', ' + fmt(meters(p.y)) + ', ' + fmt(p.heading) + ')';
    state.segments.forEach(segment => {
      const p = segment.points, start = headingAt(segment, 0, tangentAt(segment, 0)), end = headingAt(segment, 1, tangentAt(segment, 1));
      if (segment.type === 'line') lines.push('        .line(' + pose({x:p[0].x,y:p[0].y,heading:start}) + ', ' + pose({x:p[1].x,y:p[1].y,heading:end}) + ')');
      else lines.push('        .bezier(' + pose({x:p[0].x,y:p[0].y,heading:start}) + ', ' + pose({x:p[1].x,y:p[1].y,heading:0}) + ', ' + pose({x:p[2].x,y:p[2].y,heading:0}) + ', ' + pose({x:p[3].x,y:p[3].y,heading:end}) + ')');
      if (segment.heading.mode === 'constant') lines.push('        .headingConstant(' + fmt(rad(segment.heading.start)) + ')');
      else if (segment.heading.mode === 'linear') lines.push('        .headingLinear(' + fmt(rad(segment.heading.start)) + ', ' + fmt(rad(segment.heading.end)) + ')');
      else if (segment.heading.mode === 'reversedTangent') lines.push('        .headingReversedTangent()');
      else lines.push('        .headingTangent()');
      lines.push('        .maxVelocity(' + fmt(segment.maxVelocity) + ')');
      lines.push('        .endVelocity(' + fmt(segment.endVelocity) + ')');
    });
    state.events.forEach(event => lines.push('        .event("' + String(event.name).replace(/\\/g,'\\\\').replace(/"/g,'\\"') + '", ' + fmt(meters(event.distanceInches)) + ')'));
    if (!state.segments.length) return 'PathSequence autoPath = new PathSequence();';
    lines[lines.length-1] += ';'; return lines.join('\n');
  }
  function pedroPoint(point) { return 'new Point(' + fmt(point.x) + ', ' + fmt(point.y) + ')'; }
  function pedroPathExpression(segment) {
    const points = segment.points.map(pedroPoint).join(', ');
    return segment.type === 'line' ? 'new BezierLine(' + points + ')' : 'new BezierCurve(' + points + ')';
  }
  function pedroHeadingLines(segment, indent) {
    const pad = indent || '        ', h = segment.heading;
    if (h.mode === 'constant') return [pad + '.setConstantHeadingInterpolation(' + fmt(rad(h.start)) + ')'];
    if (h.mode === 'linear') return [pad + '.setLinearHeadingInterpolation(' + fmt(rad(h.start)) + ', ' + fmt(rad(h.end)) + ')'];
    if (h.mode === 'reversedTangent') return [pad + '.setTangentHeadingInterpolation().setReversed()'];
    if (h.mode === 'facingPoint') return [pad + '// Facing Point (' + fmt(h.facingPoint.x) + ', ' + fmt(h.facingPoint.y) + ') is exported as a constant heading; use a custom HeadingInterpolator for live tracking.'];
    if (h.mode === 'piecewise') return [pad + '// Piecewise heading: ' + JSON.stringify(h.pieces || []) + ' (split into multiple Pedro paths for exact interpolation).'];
    return [pad + '.setTangentHeadingInterpolation()'];
  }
  function generatePedroJava() {
    if (state.validation.errors.length) return 'Pedro Java export blocked：請先修正 Validation Error。';
    if (!state.segments.length) return 'PathChain autoPath = follower.pathBuilder().build();';
    const lines = ['// Generated by Pedro Pathing Visualizer; coordinates are field-center inches.', 'PathChain autoPath = follower.pathBuilder()'];
    state.segments.forEach(segment => {
      lines.push('        .addPath(' + pedroPathExpression(segment) + ')');
      lines.push(...pedroHeadingLines(segment));
      if (segment.maxVelocity > 0) lines.push('        .setPathEndVelocity(' + fmt(segment.endVelocity) + ')');
    });
    lines.push('        .build();');
    state.sequence.filter(node => node.type === 'wait').forEach(node => lines.push('// Wait node: ' + node.durationMs + ' ms' + (node.label ? ' (' + node.label + ')' : '')));
    return lines.join('\n');
  }
  function generateKotlin() {
    if (state.validation.errors.length) return '// Kotlin export blocked：請先修正 Validation Error。';
    if (!state.segments.length) return 'val autoPath = follower.pathBuilder().build()';
    const lines = ['// Generated by Pedro Pathing Visualizer; coordinates are field-center inches.', 'val autoPath = follower.pathBuilder()'];
    state.segments.forEach(segment => {
      const points = segment.points.map(p => 'Point(' + fmt(p.x) + ', ' + fmt(p.y) + ')').join(', ');
      lines.push('    .addPath(' + (segment.type === 'line' ? 'BezierLine' : 'BezierCurve') + '(' + points + '))');
      if (segment.heading.mode === 'constant') lines.push('    .setConstantHeadingInterpolation(' + fmt(rad(segment.heading.start)) + ')');
      else if (segment.heading.mode === 'linear') lines.push('    .setLinearHeadingInterpolation(' + fmt(rad(segment.heading.start)) + ', ' + fmt(rad(segment.heading.end)) + ')');
      else if (segment.heading.mode === 'reversedTangent') lines.push('    .setTangentHeadingInterpolation().setReversed()');
      else lines.push('    .setTangentHeadingInterpolation()');
      lines.push('    .setPathEndVelocity(' + fmt(segment.endVelocity) + ')');
    });
    lines.push('    .build()');
    return lines.join('\n');
  }
  function generatePointsArray() {
    return JSON.stringify(state.segments.map((segment, index) => ({ segment: index + 1, type: segment.type, points: segment.points.map(point => ({ x: Number(fmt(point.x)), y: Number(fmt(point.y)) })) })), null, 2);
  }

  function drawGrid() {
    const g = staticCtx;
    g.clearRect(0,0,canvas.width,canvas.height);
    g.fillStyle = '#20262b'; g.fillRect(0,0,canvas.width,canvas.height);
    const left = fieldToCanvas(-state.field.widthInches/2,0).cx, right = fieldToCanvas(state.field.widthInches/2,0).cx;
    const top = fieldToCanvas(0,state.field.heightInches/2).cy, bottom = fieldToCanvas(0,-state.field.heightInches/2).cy;
    // Use the supplied match-field image as the actual background. The image
    // already contains the grid and game elements, so no synthetic field art is
    // painted on top of it.
    if (fieldBackground.complete && fieldBackground.naturalWidth) {
      g.drawImage(fieldBackground, left, top, right-left, bottom-top);
    }
    if (state.showFieldMarkings) {
      const o=fieldToCanvas(0,0);
      g.strokeStyle='rgb(0 180 216 / 42%)'; g.lineWidth=2;
      g.beginPath(); g.moveTo(o.cx,top); g.lineTo(o.cx,bottom); g.stroke();
      g.beginPath(); g.moveTo(left,o.cy); g.lineTo(right,o.cy); g.stroke();
      g.fillStyle='rgb(255 255 255 / 78%)'; g.font='11px Segoe UI';
      g.fillText('+X 前方 →',left+8,top+16); g.fillText('+Y 左方 ↑',right-72,top+16);
    }
  }
  function drawArrow(point, heading, color, length) {
    const c=fieldToCanvas(point.x,point.y), tip={x:c.cx+Math.cos(heading)*length,y:c.cy-Math.sin(heading)*length}, dx=tip.x-c.cx,dy=tip.y-c.cy;
    ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(c.cx,c.cy);ctx.lineTo(tip.x,tip.y);ctx.stroke();
    ctx.beginPath();ctx.moveTo(tip.x,tip.y);ctx.lineTo(tip.x-dx*.25-dy*.18,tip.y-dy*.25+dx*.18);ctx.lineTo(tip.x-dx*.25+dy*.18,tip.y-dy*.25-dx*.18);ctx.closePath();ctx.fill();
  }
  function drawHeadingHandle(point, heading, color) {
    const c = fieldToCanvas(point.x, point.y), tip = { x: c.cx + Math.cos(heading) * 18, y: c.cy - Math.sin(heading) * 18 };
    ctx.fillStyle = '#fbbf24'; ctx.strokeStyle = color; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(tip.x, tip.y, 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  }
  function drawRobot(sample) {
    if (!sample || !Number.isFinite(sample.heading)) return;
    const c=fieldToCanvas(sample.x,sample.y), s=viewport().scale;ctx.save();ctx.translate(c.cx,c.cy);ctx.rotate(-sample.heading);
    ctx.fillStyle='rgba(37,99,235,.26)';ctx.strokeStyle='#1d4ed8';ctx.lineWidth=2;
    ctx.translate(state.robot.centerOffset.xInches*s,-state.robot.centerOffset.yInches*s);
    ctx.fillRect(-state.robot.lengthInches*s/2,-state.robot.widthInches*s/2,state.robot.lengthInches*s,state.robot.widthInches*s);
    ctx.strokeRect(-state.robot.lengthInches*s/2,-state.robot.widthInches*s/2,state.robot.lengthInches*s,state.robot.widthInches*s);ctx.restore();
    drawArrow({x:sample.x,y:sample.y},sample.heading,'#1d4ed8',28);
  }
  function renderField() {
    if (state.render.fieldLayerDirty) { drawGrid(); state.render.fieldLayerDirty = false; }
    ctx.clearRect(0,0,canvas.width,canvas.height); ctx.drawImage(staticLayer,0,0);
    state.obstacles.forEach(obstacle => {
      ctx.fillStyle = 'rgba(239,68,68,.22)'; ctx.strokeStyle = '#ef4444'; ctx.lineWidth = 2; ctx.beginPath();
      obstacle.points.forEach((point, index) => { const p = fieldToCanvas(point.x, point.y); if (!index) ctx.moveTo(p.cx, p.cy); else ctx.lineTo(p.cx, p.cy); });
      ctx.closePath(); ctx.fill(); ctx.stroke();
    });
    state.segments.forEach((segment,index) => {
      const steps=segment.type==='line'?1:(segment.type==='through'?Math.max(80, segment.points.length * 20):80);ctx.strokeStyle=index===state.selected?'#00B4D8':segment.color;ctx.lineWidth=index===state.selected?4:2;ctx.beginPath();
      for(let i=0;i<=steps;i++){const p=fieldToCanvas(positionAt(segment,i/steps).x,positionAt(segment,i/steps).y);if(!i)ctx.moveTo(p.cx,p.cy);else ctx.lineTo(p.cx,p.cy);}ctx.stroke();
      segment.points.forEach((point,pointIndex)=>{const p=fieldToCanvas(point.x,point.y);ctx.fillStyle=pointIndex===0||pointIndex===segment.points.length-1?'#dc2626':'#f59e0b';ctx.beginPath();ctx.arc(p.cx,p.cy,6,0,Math.PI*2);ctx.fill();});
      try{const a=positionAt(segment,0),b=positionAt(segment,1),ha=headingAt(segment,0,tangentAt(segment,0)),hb=headingAt(segment,1,tangentAt(segment,1)),color=index===state.selected?'#00B4D8':segment.color;drawArrow(a,ha,color,18);drawArrow(b,hb,color,18);if(index===state.selected&&['constant','linear','facingPoint','piecewise'].includes(segment.heading.mode)){drawHeadingHandle(a,ha,color);drawHeadingHandle(b,hb,color);}}catch(error){}
    });
    if(state.playing||state.animationDistance>0)drawRobot(sampleAtDistance(state.animationDistance, true));
    state.render.canvasDirty = false;
  }
  function renderAll() {
    updateSegmentSelect(); renderPathList(); loadControls(); renderField(); renderEvents(); renderObstacles(); updateTimeline();
    id('jsonOutput').value = prettyDocument(); updateValidation(); id('javaOutput').textContent = generatePedroJava(); id('kotlinOutput').textContent = generateKotlin(); id('pointsOutput').textContent = generatePointsArray();
    setStatus(state.segments.length + ' 段；總長度 ' + ensureCache().totalLength.toFixed(1) + ' in；可拖拉控制點修改路徑。'); updateSavedState();
  }

  function updateTimeline() {
    const range = id('timelineRange');
    const readout = id('timelineReadout');
    if (!range || !readout) return;
    const total = ensureCache().totalLength;
    range.max = String(Math.max(total, 1));
    range.value = String(clamp(state.animationDistance, 0, total));
    readout.textContent = state.animationDistance.toFixed(1) + ' in / ' + total.toFixed(1) + ' in';
  }

  function updateForm() {
    const segment=selectedSegment();if(!segment)return false;
    const values=['headingStart','headingEnd','maxVelocity','endVelocity','facingX','facingY','piecewiseAngle','piecewiseAt','robotLength','robotWidth','robotOffsetX','robotOffsetY'].map(name=>id(name).value.trim());
    if(values.some(value=>value==='')||values.some(value=>!Number.isFinite(Number(value)))){setStatus('表單空白或暫時無效，保留為 Draft Value。');return false;}
    segment.name=id('segmentName').value.trim(); segment.color=id('segmentColor').value;
    segment.heading.mode=id('headingMode').value;segment.heading.start=Number(values[0]);segment.heading.end=Number(values[1]);
    segment.heading.facingPoint={x:Number(values[4]),y:Number(values[5])};
    segment.heading.pieces=[{at:clamp(Number(values[7]),0.001,0.999),angle:Number(values[6])}];
    segment.maxVelocity=Number(values[2]);segment.endVelocity=Math.max(0,Number(values[3]));
    state.robot.lengthInches=Math.max(0,Number(values[8]));state.robot.widthInches=Math.max(0,Number(values[9]));state.robot.centerOffset={xInches:Number(values[10]),yInches:Number(values[11])};
    invalidateGeometry();return true;
  }
  function scheduleFrame(){if(state.rafId!==null)return;state.rafId=requestAnimationFrame(now=>{state.rafId=null;renderFrame(now);});}
  function setAnimationDistance(distance) {
    const total = ensureCache().totalLength;
    state.animationDistance = clamp(Number(distance) || 0, 0, total);
    state.render.canvasDirty = true;
    renderField();
    updateTimeline();
  }
  function stopAnimation(message){state.playing=false;state.animationLastTimestamp=null;id('play').textContent='▶ 播放';renderField();updateTimeline();if(message)setStatus(message);}
  function renderFrame(now){
    if(!state.playing)return;if(state.animationLastTimestamp===null)state.animationLastTimestamp=now;
    let remaining=Math.min(.1,Math.max(0,(now-state.animationLastTimestamp)/1000));state.animationLastTimestamp=now;
    const cache=ensureCache();
    while(remaining>1e-9&&state.playing){const sample=sampleAtDistance(state.animationDistance, true);if(!sample||!Number.isFinite(sample.maxVelocity)||sample.maxVelocity<=0){stopAnimation('速度無限、非有限或小於等於 0，播放已停止。');return;}
      const playable=cache.playableSegments.find(p=>sample.distance>=p.startDistance&&(sample.distance<p.endDistance-1e-9||p===cache.playableSegments[cache.playableSegments.length-1]));
      const speed=(sample.maxVelocity/.0254)*state.animationSpeed,boundary=state.animationDirection>0?(playable?playable.endDistance:cache.totalLength):(playable?playable.startDistance:0),distanceToBoundary=Math.abs(boundary-state.animationDistance),timeToBoundary=distanceToBoundary/speed,step=Math.min(remaining,.05,timeToBoundary>1e-9?timeToBoundary:remaining);
      state.animationDistance+=state.animationDirection*speed*step;remaining-=step;
      if(state.animationDirection>0&&state.animationDistance>=cache.totalLength-1e-8){state.animationDistance=cache.totalLength;state.playing=false;state.animationLastTimestamp=null;id('play').textContent='▶ 播放';}
      if(state.animationDirection<0&&state.animationDistance<=1e-8){state.animationDistance=0;state.playing=false;state.animationLastTimestamp=null;id('play').textContent='▶ 播放';}}
    state.render.canvasDirty = true; renderField();updateTimeline();if(state.playing)scheduleFrame();
  }

  let dragging=null;
  canvas.addEventListener('pointerdown',event=>{
    if (state.playing) stopAnimation();
    const rect=canvas.getBoundingClientRect(),cx=(event.clientX-rect.left)*canvas.width/rect.width,cy=(event.clientY-rect.top)*canvas.height/rect.height,segment=selectedSegment();if(!segment)return;
    let closest=null,nearest=16;segment.points.forEach((point,index)=>{const p=fieldToCanvas(point.x,point.y),distance=Math.hypot(p.cx-cx,p.cy-cy);if(distance<nearest){nearest=distance;closest=index;}});
    if (segment.locked) { setStatus('此段已鎖定，請先在 JSON 中解除 locked。'); return; }
    beginTransaction();if(closest!==null){dragging={segment,pointIndex:closest};canvas.setPointerCapture(event.pointerId);return;}
    if(segment.heading.mode==='constant'||segment.heading.mode==='linear'){
      const candidates=[{key:'start',point:positionAt(segment,0),heading:headingAt(segment,0,tangentAt(segment,0))},{key:'end',point:positionAt(segment,1),heading:headingAt(segment,1,tangentAt(segment,1))}];
      let candidate=null,headingDistance=14;candidates.forEach(item=>{const c=fieldToCanvas(item.point.x,item.point.y),tip={x:c.cx+Math.cos(item.heading)*18,y:c.cy-Math.sin(item.heading)*18},distance=Math.hypot(tip.x-cx,tip.y-cy);if(distance<headingDistance){headingDistance=distance;candidate=item;}});
      if(candidate){dragging={segment,headingKey:candidate.key};canvas.setPointerCapture(event.pointerId);return;}
    }
    state.transactionBefore=null;
  });
  canvas.addEventListener('pointermove',event=>{if(!dragging)return;const rect=canvas.getBoundingClientRect(),cx=(event.clientX-rect.left)*canvas.width/rect.width,cy=(event.clientY-rect.top)*canvas.height/rect.height;if(dragging.headingKey){const t=dragging.headingKey==='start'?0:1,point=positionAt(dragging.segment,t),cursor=canvasToField(cx,cy),heading=deg(Math.atan2(cursor.y-point.y,cursor.x-point.x));dragging.segment.heading.start=heading;if(dragging.segment.heading.mode==='constant'||dragging.headingKey==='end')dragging.segment.heading.end=heading;}else{dragging.segment.points[dragging.pointIndex]=canvasToField(cx,cy);}invalidateGeometry();renderField();updateTimeline();id('jsonOutput').value=prettyDocument();updateSavedState();});
  function finishDrag(cancelled){if(!dragging)return;dragging=null;if(cancelled)cancelTransaction();else commitTransaction();}
  canvas.addEventListener('pointerup',()=>finishDrag(false));canvas.addEventListener('pointercancel',()=>finishDrag(true));

  id('addLine').onclick=()=>{beginTransaction();const end=state.segments.length?state.segments[state.segments.length-1].points.slice(-1)[0]:state.startPose;state.segments.push(defaultLine(end));state.selected=state.segments.length-1;commitTransaction();};
  id('addBezier').onclick=()=>{beginTransaction();const end=state.segments.length?state.segments[state.segments.length-1].points.slice(-1)[0]:state.startPose;state.segments.push(defaultBezier(end));state.selected=state.segments.length-1;commitTransaction();};
  id('addThrough').onclick=()=>{beginTransaction();const end=state.segments.length?state.segments[state.segments.length-1].points.slice(-1)[0]:state.startPose;state.segments.push(defaultThrough(end));state.selected=state.segments.length-1;commitTransaction();};
  id('addWait').onclick=()=>{const raw=window.prompt('等待時間（毫秒）', '500');if(raw===null)return;const durationMs=Math.max(0,Math.round(Number(raw)||0));beginTransaction();state.sequence.push({type:'wait',durationMs,label:'看台動作'});commitTransaction();};
  id('toggleLock').onclick=()=>{const segment=selectedSegment();if(!segment)return;beginTransaction();segment.locked=!segment.locked;commitTransaction();setStatus(segment.locked?'已鎖定選取段。':'已解鎖選取段。');};
  id('deleteSegment').onclick=()=>{if(!state.segments.length)return;beginTransaction();state.segments.splice(state.selected,1);state.selected=clamp(state.selected,0,Math.max(0,state.segments.length-1));commitTransaction();};
  id('mirrorPath').onclick=()=>{beginTransaction();state.segments.forEach(segment=>{segment.points.forEach(point=>{point.y=-point.y;});segment.heading.start=-segment.heading.start;segment.heading.end=-segment.heading.end;segment.heading.facingPoint.y=-segment.heading.facingPoint.y;(segment.heading.pieces||[]).forEach(piece=>piece.angle=-piece.angle);});state.startPose.y=-state.startPose.y;state.startPose.heading=-state.startPose.heading;state.obstacles.forEach(obstacle=>obstacle.points.forEach(point=>point.y=-point.y));commitTransaction();setStatus('已依 Y=0 場地中心線鏡像。');};
  id('segmentSelect').onchange=event=>{state.selected=clamp(Number(event.target.value),0,Math.max(0,state.segments.length-1));renderAll();};
  ['segmentName','segmentColor','headingMode','headingStart','headingEnd','facingX','facingY','piecewiseAngle','piecewiseAt','maxVelocity','endVelocity','robotLength','robotWidth','robotOffsetX','robotOffsetY'].forEach(name=>{id(name).addEventListener('focus',beginTransaction);id(name).addEventListener('input',()=>{if(updateForm()){renderPathList();renderField();id('jsonOutput').value=prettyDocument();updateSavedState();}});id(name).addEventListener('change',()=>{updateForm();commitTransaction();});id(name).addEventListener('blur',()=>{updateForm();commitTransaction();});});
  id('addEvent').onclick=()=>{const name=id('eventName').value.trim();if(!name)return;beginTransaction();state.events.push({name,distanceInches:Math.max(0,finite(id('eventDistance').value,0))});id('eventName').value='';commitTransaction();};
  id('addObstacle').onclick=()=>{const x=finite(id('obstacleX').value,0),y=finite(id('obstacleY').value,0),w=Math.max(.1,finite(id('obstacleWidth').value,12)),h=Math.max(.1,finite(id('obstacleHeight').value,12));beginTransaction();state.obstacles.push({id:'obstacle-'+Date.now(),name:'Obstacle '+(state.obstacles.length+1),points:[{x:x-w/2,y:y-h/2},{x:x+w/2,y:y-h/2},{x:x+w/2,y:y+h/2},{x:x-w/2,y:y+h/2}]});commitTransaction();};
  id('undo').onclick=undo;id('redo').onclick=redo;
  id('copyJson').onclick=async()=>{const exportedJson=serializeDocument();try{await navigator.clipboard.writeText(exportedJson);if(serializeDocument()===exportedJson)state.savedBaselineJson=exportedJson;updateSavedState();setStatus('JSON 已複製到剪貼簿。');}catch(error){setStatus('瀏覽器不允許自動複製 JSON。');}};
  id('downloadJson').onclick=()=>{const exportedJson=serializeDocument(),blob=new Blob([exportedJson],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='pedro-path-v2.pp.json';a.click();URL.revokeObjectURL(url);state.savedBaselineJson=exportedJson;updateSavedState();setStatus('PP JSON 下載流程已啟動。');};
  id('saveLocal').onclick=()=>{try{localStorage.setItem('pedro-pathing-project-v2',serializeDocument());state.savedBaselineJson=serializeDocument();updateSavedState();setStatus('專案已儲存到此瀏覽器。');}catch(error){setStatus('瀏覽器不允許 localStorage。');}};
  id('loadLocal').onclick=()=>{try{const raw=localStorage.getItem('pedro-pathing-project-v2');if(!raw){setStatus('沒有找到本機專案。');return;}loadDocument(JSON.parse(raw));}catch(error){setStatus('本機專案載入失敗：'+error.message);}};
  id('loadJson').onclick=()=>{try{loadDocument(JSON.parse(id('jsonOutput').value));}catch(error){setStatus('JSON 載入失敗：'+error.message);}};
  id('loadJsonFile').onclick=()=>id('jsonFile').click();id('jsonFile').onchange=event=>{const file=event.target.files&&event.target.files[0];if(!file)return;const reader=new FileReader();reader.onload=()=>{try{loadDocument(JSON.parse(String(reader.result)));}catch(error){setStatus('JSON 載入失敗：'+error.message);}};reader.onerror=()=>setStatus('JSON 檔讀取失敗。');reader.readAsText(file);event.target.value='';};
  async function copyText(text, message) { try { await navigator.clipboard.writeText(text); setStatus(message); } catch (error) { setStatus('瀏覽器不允許自動複製。'); } }
  id('copyJava').onclick=()=>{updateValidation();if(state.validation.errors.length){setStatus('存在阻擋性 Error，不能 Java Export。');return;}copyText(generatePedroJava(),'Pedro Java 已複製到剪貼簿。');};
  id('copyPedroJava').onclick=()=>{updateValidation();if(!state.validation.errors.length)copyText(generatePedroJava(),'Pedro Java 已複製到剪貼簿。');};
  id('copyKotlin').onclick=()=>{updateValidation();if(!state.validation.errors.length)copyText(generateKotlin(),'Kotlin 已複製到剪貼簿。');};
  id('play').onclick=()=>{if(state.playing){stopAnimation();return;}updateValidation();if(state.validation.errors.length||!ensureCache().playableSegments.length){setStatus('Validation Error 存在，無法播放。');return;}if(state.animationDistance>=ensureCache().totalLength-1e-9)state.animationDistance=0;state.animationDirection=1;state.playing=true;state.animationLastTimestamp=null;id('play').textContent='Ⅱ 暫停';scheduleFrame();};
  id('resetAnimation').onclick=()=>{stopAnimation();setAnimationDistance(0);};
  id('stepBack').onclick=()=>{stopAnimation();setAnimationDistance(state.animationDistance-Math.max(0.5,ensureCache().totalLength/20));};
  id('stepForward').onclick=()=>{stopAnimation();setAnimationDistance(state.animationDistance+Math.max(0.5,ensureCache().totalLength/20));};
  id('timelineRange').oninput=event=>{stopAnimation();setAnimationDistance(event.target.value);};
  id('animationSpeed').onchange=event=>{state.animationSpeed=clamp(Number(event.target.value)||1,.1,4);};
  id('toggleGrid').onclick=()=>{state.showFieldMarkings=!state.showFieldMarkings;state.render.fieldLayerDirty=true;renderField();};
  id('exportPng').onclick=()=>{try{const link=document.createElement('a');link.download='pedro-path-preview.png';link.href=canvas.toDataURL('image/png');link.click();setStatus('PNG 匯出流程已啟動。');}catch(error){setStatus('PNG 匯出失敗：'+error.message);}};
  id('resetView').onclick=()=>{state.field=clone(DEFAULT_FIELD);state.render.fieldLayerDirty=true;renderAll();setStatus('視圖已重設為 144 × 144 inches。');};
  document.addEventListener('keydown',event=>{if(event.target.matches('input,textarea,select'))return;if(event.code==='Space'){event.preventDefault();id('play').click();}else if(event.code==='ArrowLeft'){event.preventDefault();id('stepBack').click();}else if(event.code==='ArrowRight'){event.preventDefault();id('stepForward').click();}});
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&state.playing){state.playing=false;state.animationLastTimestamp=null;id('play').textContent='▶ 播放';renderField();updateTimeline();setStatus('頁面進入背景，播放已暫停。');}});

  state.segments = [defaultLine({x:0,y:0})];
  try { const saved = localStorage.getItem('pedro-pathing-project-v2'); if (saved) applyDocument(JSON.parse(saved), true); } catch (error) { setStatus('本機專案讀取失敗，已使用範例路徑。'); }
  renderAll(); state.savedBaselineJson = serializeDocument(); updateSavedState();
})();