(() => {
  'use strict';

  const canvas = document.getElementById('field');
  const ctx = canvas.getContext('2d');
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
    startPose: { x: 0, y: 0, heading: 0 }, segments: [], events: [], selected: 0,
    playing: false, animationDistance: 0, animationLastTimestamp: null, rafId: null,
    cache: null, validation: { errors: [], warnings: [] }, render: { canvasDirty: true }, undoStack: [], redoStack: [],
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

  function defaultLine(start) {
    const p = start || state.startPose;
    return { type: 'line', points: [{ x: p.x, y: p.y }, { x: p.x + 42, y: p.y }],
      heading: { mode: 'tangent', start: 0, end: 0 }, maxVelocity: 0.5, endVelocity: 0 };
  }
  function defaultBezier(start) {
    const p = start || state.startPose;
    return { type: 'bezier', points: [
      { x: p.x, y: p.y }, { x: p.x + 18, y: p.y },
      { x: p.x + 42, y: p.y + 30 }, { x: p.x + 12, y: p.y + 42 }
    ], heading: { mode: 'linear', start: 0, end: 90 }, maxVelocity: 0.5, endVelocity: 0 };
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
  function positionAt(segment, t) {
    const q = clamp(t, 0, 1);
    if (segment.type === 'line') {
      const a = segment.points[0], b = segment.points[1];
      return { x: a.x + (b.x - a.x) * q, y: a.y + (b.y - a.y) * q };
    }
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
  function invertLocalDistance(local, segment, distance) {
    if (local.length <= 1e-12) return 0;
    const target = clamp(distance, 0, local.length), table = local.table;
    let low = 0, high = table.length-1;
    while (high-low > 1) {
      const mid = (low+high)>>1;
      if (table[mid].localDistance < target) low = mid; else high = mid;
    }
    let left = table[low].t, right = table[high].t, base = table[low].localDistance;
    for (let i = 0; i < 28; i++) {
      const mid = (left+right)/2, current = base + arcLengthBetween(segment, left, mid);
      if (current < target) left = mid; else right = mid;
    }
    return (left+right)/2;
  }
  function invalidateGeometry() { state.cache = null; }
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
  function sampleFromCache(distance) {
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
    const t = invertLocalDistance(chosen.local, segment, localDistance);
    const point = positionAt(segment, t), tangent = tangentAt(segment, t);
    let heading = NaN;
    try { heading = headingAt(segment, t, tangent); } catch (error) {}
    return { distance: target, localDistance, segmentIndex: chosen.originalSegmentIndex, t,
      x: point.x, y: point.y, point, tangent, tangentX: tangent.x, tangentY: tangent.y, heading,
      maxVelocity: segment.maxVelocity, endVelocity: segment.endVelocity };
  }
  function sampleAtDistance(distance) { ensureCache(); return sampleFromCache(distance); }

  function normalizeSegment(raw, previousEnd) {
    const type = raw && raw.type === 'bezier' ? 'bezier' : 'line';
    const count = type === 'bezier' ? 4 : 2, points = [], values = raw && Array.isArray(raw.points) ? raw.points : [];
    let fallback = previousEnd || clone(state.startPose);
    for (let i = 0; i < count; i++) {
      const p = { x: finite(values[i] && values[i].x, fallback.x), y: finite(values[i] && values[i].y, fallback.y) };
      points.push(p); fallback = p;
    }
    const h = raw && raw.heading || {}, modes = ['tangent','reversedTangent','constant','linear'];
    return { type, points, heading: { mode: modes.includes(h.mode) ? h.mode : 'tangent',
      start: finite(h.start, 0), end: finite(h.end, 0) },
      maxVelocity: finite(raw && raw.maxVelocity, 0.5), endVelocity: Math.max(0, finite(raw && raw.endVelocity, 0)) };
  }
  function migrateV1ToV2(document) {
    const coordinate = document.coordinateSystem;
    if (!(typeof coordinate === 'string' && /\+x(?:\s*=\s*|\s+)forward/i.test(coordinate)
      && /\+y(?:\s*=\s*|\s+)left/i.test(coordinate) && /ccw/i.test(coordinate))) {
      throw new Error('v1 缺少可確認的座標系，拒絕直接假定為 v2。');
    }
    if (document.units && document.units !== 'inches') throw new Error('v1 距離單位不是 inches。');
    return { version: 2, units: clone(DEFAULT_UNITS), coordinateSystem: clone(DEFAULT_COORDINATE),
      field: document.field || clone(DEFAULT_FIELD), robot: document.robot || clone(DEFAULT_ROBOT),
      startPose: document.startPose || { x: 0, y: 0, heading: 0 },
      segments: document.segments || [], events: (document.events || []).map(event => ({
        name: event.name, distanceInches: event.distanceInches !== undefined ? event.distanceInches : event.distance
      })) };
  }
  function validateV2(document) {
    if (!document || document.version !== 2) throw new Error('只接受 JSON v2 文件。');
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
      case 2: return validateV2(document);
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
    return { version: 2, units: clone(DEFAULT_UNITS), coordinateSystem: clone(DEFAULT_COORDINATE),
      field, robot, startPose, segments, events };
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
      segments: clone(state.segments), events: clone(state.events) };
  }
  function serializeDocument() { return JSON.stringify(toDocument(), null, 0); }
  function prettyDocument() { return JSON.stringify(toDocument(), null, 2); }
  function applyDocument(document, resetHistory) {
    const d = normalizeDocument(document);
    state.version = d.version; state.units = d.units; state.coordinateSystem = d.coordinateSystem;
    state.field = d.field; state.robot = d.robot; state.startPose = d.startPose;
    state.segments = d.segments; state.events = d.events; state.selected = clamp(state.selected, 0, Math.max(0, d.segments.length-1));
    state.playing = false; state.animationDistance = 0; state.animationLastTimestamp = null; invalidateGeometry();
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
  function checkFootprint(cache, start, end, depth, errors) {
    const a = sampleAtDistance(start), b = sampleAtDistance(end), middle = sampleAtDistance((start+end)/2);
    if (!a || !b || !middle || !Number.isFinite(a.heading) || !Number.isFinite(b.heading)) {
      errors.push('Robot footprint 無法證明安全。'); return;
    }
    const arc = end-start, headingStep = Math.abs(deg(angleDifference(b.heading, a.heading)));
    if (depth < FOOTPRINT.maxSubdivisionDepth && (arc > FOOTPRINT.maxArcStepInches || headingStep > FOOTPRINT.maxHeadingStepDeg)) {
      const mid = (start+end)/2; checkFootprint(cache, start, mid, depth+1, errors); checkFootprint(cache, mid, end, depth+1, errors); return;
    }
    const corners = footprintCorners(a).concat(footprintCorners(middle), footprintCorners(b));
    const xs = corners.map(p => p.x), ys = corners.map(p => p.y), margin = FOOTPRINT.toleranceInches + FOOTPRINT.maxCornerDeviationInches;
    if (Math.min(...xs) - margin < -state.field.widthInches/2 || Math.max(...xs) + margin > state.field.widthInches/2
      || Math.min(...ys) - margin < -state.field.heightInches/2 || Math.max(...ys) + margin > state.field.heightInches/2)
      errors.push('Robot footprint 超出場地邊界，區間 ' + start.toFixed(2) + '–' + end.toFixed(2) + ' inches。');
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
  function loadControls() {
    const segment = selectedSegment(); if (!segment) return;
    id('headingMode').value = segment.heading.mode; id('headingStart').value = segment.heading.start;
    id('headingEnd').value = segment.heading.end; id('maxVelocity').value = segment.maxVelocity; id('endVelocity').value = segment.endVelocity;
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

  function drawGrid() {
    ctx.clearRect(0,0,canvas.width,canvas.height); ctx.fillStyle = '#d1d5db'; ctx.fillRect(0,0,canvas.width,canvas.height);
    const left = fieldToCanvas(-state.field.widthInches/2,0).cx, right = fieldToCanvas(state.field.widthInches/2,0).cx;
    const top = fieldToCanvas(0,state.field.heightInches/2).cy, bottom = fieldToCanvas(0,-state.field.heightInches/2).cy;
    ctx.strokeStyle = '#9ca3af'; ctx.lineWidth = 1;
    for (let x=-state.field.widthInches/2; x<=state.field.widthInches/2; x+=12) { const c=fieldToCanvas(x,0).cx; ctx.beginPath();ctx.moveTo(c,top);ctx.lineTo(c,bottom);ctx.stroke(); }
    for (let y=-state.field.heightInches/2; y<=state.field.heightInches/2; y+=12) { const c=fieldToCanvas(0,y).cy; ctx.beginPath();ctx.moveTo(left,c);ctx.lineTo(right,c);ctx.stroke(); }
    ctx.strokeStyle='#4b5563';ctx.lineWidth=2;ctx.strokeRect(left,top,right-left,bottom-top);
    const o=fieldToCanvas(0,0);ctx.strokeStyle='#2563eb';ctx.beginPath();ctx.moveTo(left,o.cy);ctx.lineTo(right,o.cy);ctx.stroke();
    ctx.strokeStyle='#dc2626';ctx.beginPath();ctx.moveTo(o.cx,top);ctx.lineTo(o.cx,bottom);ctx.stroke();
    ctx.fillStyle='#374151';ctx.font='12px Segoe UI';ctx.fillText('+X 前方 →',left+8,top+16);ctx.fillText('+Y 左方 ↑',right-72,top+16);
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
    drawGrid();
    state.segments.forEach((segment,index) => {
      const steps=segment.type==='line'?1:80;ctx.strokeStyle=index===state.selected?'#7c3aed':'#111827';ctx.lineWidth=index===state.selected?4:2;ctx.beginPath();
      for(let i=0;i<=steps;i++){const p=fieldToCanvas(positionAt(segment,i/steps).x,positionAt(segment,i/steps).y);if(!i)ctx.moveTo(p.cx,p.cy);else ctx.lineTo(p.cx,p.cy);}ctx.stroke();
      segment.points.forEach((point,pointIndex)=>{const p=fieldToCanvas(point.x,point.y);ctx.fillStyle=pointIndex===0||pointIndex===segment.points.length-1?'#dc2626':'#f59e0b';ctx.beginPath();ctx.arc(p.cx,p.cy,6,0,Math.PI*2);ctx.fill();});
      try{const a=positionAt(segment,0),b=positionAt(segment,1),ha=headingAt(segment,0,tangentAt(segment,0)),hb=headingAt(segment,1,tangentAt(segment,1)),color=index===state.selected?'#7c3aed':'#4b5563';drawArrow(a,ha,color,18);drawArrow(b,hb,color,18);if(index===state.selected&&(segment.heading.mode==='constant'||segment.heading.mode==='linear')){drawHeadingHandle(a,ha,color);drawHeadingHandle(b,hb,color);}}catch(error){}
    });
    if(state.playing||state.animationDistance>0)drawRobot(sampleAtDistance(state.animationDistance));
    state.render.canvasDirty = false;
  }
  function renderAll() {
    updateSegmentSelect(); loadControls(); renderField(); renderEvents();
    id('jsonOutput').value = prettyDocument(); updateValidation(); id('javaOutput').textContent = generateJava();
    setStatus(state.segments.length + ' 段；總長度 ' + ensureCache().totalLength.toFixed(1) + ' in；可拖拉控制點修改路徑。'); updateSavedState();
  }

  function updateForm() {
    const segment=selectedSegment();if(!segment)return false;
    const values=['headingStart','headingEnd','maxVelocity','endVelocity'].map(name=>id(name).value.trim());
    if(values.some(value=>value==='')||values.some(value=>!Number.isFinite(Number(value)))){setStatus('表單空白或暫時無效，保留為 Draft Value。');return false;}
    segment.heading.mode=id('headingMode').value;segment.heading.start=Number(values[0]);segment.heading.end=Number(values[1]);segment.maxVelocity=Number(values[2]);segment.endVelocity=Math.max(0,Number(values[3]));invalidateGeometry();return true;
  }
  function scheduleFrame(){if(state.rafId!==null)return;state.rafId=requestAnimationFrame(now=>{state.rafId=null;renderFrame(now);});}
  function stopAnimation(message){state.playing=false;state.animationLastTimestamp=null;id('play').textContent='播放';renderField();if(message)setStatus(message);}
  function renderFrame(now){
    if(!state.playing)return;if(state.animationLastTimestamp===null)state.animationLastTimestamp=now;
    let remaining=Math.max(0,(now-state.animationLastTimestamp)/1000);state.animationLastTimestamp=now;
    const cache=ensureCache();
    while(remaining>1e-9&&state.playing){const sample=sampleAtDistance(state.animationDistance);if(!sample||!Number.isFinite(sample.maxVelocity)||sample.maxVelocity<=0){stopAnimation('速度無限、非有限或小於等於 0，播放已停止。');return;}
      const playable=cache.playableSegments.find(p=>sample.distance>=p.startDistance&&(sample.distance<p.endDistance-1e-9||p===cache.playableSegments[cache.playableSegments.length-1]));
      const speed=sample.maxVelocity/.0254,boundary=playable?playable.endDistance:cache.totalLength,timeToBoundary=(boundary-state.animationDistance)/speed,step=Math.min(remaining,.05,timeToBoundary>1e-9?timeToBoundary:remaining);
      state.animationDistance+=speed*step;remaining-=step;if(state.animationDistance>=cache.totalLength-1e-8){state.animationDistance=cache.totalLength;state.playing=false;state.animationLastTimestamp=null;id('play').textContent='播放';}}
    state.render.canvasDirty = true; renderField();if(state.playing)scheduleFrame();
  }

  let dragging=null;
  canvas.addEventListener('pointerdown',event=>{
    const rect=canvas.getBoundingClientRect(),cx=(event.clientX-rect.left)*canvas.width/rect.width,cy=(event.clientY-rect.top)*canvas.height/rect.height,segment=selectedSegment();if(!segment)return;
    let closest=null,nearest=16;segment.points.forEach((point,index)=>{const p=fieldToCanvas(point.x,point.y),distance=Math.hypot(p.cx-cx,p.cy-cy);if(distance<nearest){nearest=distance;closest=index;}});
    beginTransaction();if(closest!==null){dragging={segment,pointIndex:closest};canvas.setPointerCapture(event.pointerId);return;}
    if(segment.heading.mode==='constant'||segment.heading.mode==='linear'){
      const candidates=[{key:'start',point:positionAt(segment,0),heading:headingAt(segment,0,tangentAt(segment,0))},{key:'end',point:positionAt(segment,1),heading:headingAt(segment,1,tangentAt(segment,1))}];
      let candidate=null,headingDistance=14;candidates.forEach(item=>{const c=fieldToCanvas(item.point.x,item.point.y),tip={x:c.cx+Math.cos(item.heading)*18,y:c.cy-Math.sin(item.heading)*18},distance=Math.hypot(tip.x-cx,tip.y-cy);if(distance<headingDistance){headingDistance=distance;candidate=item;}});
      if(candidate){dragging={segment,headingKey:candidate.key};canvas.setPointerCapture(event.pointerId);return;}
    }
    state.transactionBefore=null;
  });
  canvas.addEventListener('pointermove',event=>{if(!dragging)return;const rect=canvas.getBoundingClientRect(),cx=(event.clientX-rect.left)*canvas.width/rect.width,cy=(event.clientY-rect.top)*canvas.height/rect.height;if(dragging.headingKey){const t=dragging.headingKey==='start'?0:1,point=positionAt(dragging.segment,t),cursor=canvasToField(cx,cy),heading=deg(Math.atan2(cursor.y-point.y,cursor.x-point.x));dragging.segment.heading.start=heading;if(dragging.segment.heading.mode==='constant'||dragging.headingKey==='end')dragging.segment.heading.end=heading;}else{dragging.segment.points[dragging.pointIndex]=canvasToField(cx,cy);}invalidateGeometry();renderField();id('jsonOutput').value=prettyDocument();updateSavedState();});
  function finishDrag(cancelled){if(!dragging)return;dragging=null;if(cancelled)cancelTransaction();else commitTransaction();}
  canvas.addEventListener('pointerup',()=>finishDrag(false));canvas.addEventListener('pointercancel',()=>finishDrag(true));

  id('addLine').onclick=()=>{beginTransaction();const end=state.segments.length?state.segments[state.segments.length-1].points.slice(-1)[0]:state.startPose;state.segments.push(defaultLine(end));state.selected=state.segments.length-1;commitTransaction();};
  id('addBezier').onclick=()=>{beginTransaction();const end=state.segments.length?state.segments[state.segments.length-1].points.slice(-1)[0]:state.startPose;state.segments.push(defaultBezier(end));state.selected=state.segments.length-1;commitTransaction();};
  id('deleteSegment').onclick=()=>{if(!state.segments.length)return;beginTransaction();state.segments.splice(state.selected,1);state.selected=clamp(state.selected,0,Math.max(0,state.segments.length-1));commitTransaction();};
  id('segmentSelect').onchange=event=>{state.selected=clamp(Number(event.target.value),0,Math.max(0,state.segments.length-1));renderAll();};
  ['headingMode','headingStart','headingEnd','maxVelocity','endVelocity'].forEach(name=>{id(name).addEventListener('focus',beginTransaction);id(name).addEventListener('input',()=>{if(updateForm()){renderField();id('jsonOutput').value=prettyDocument();updateSavedState();}});id(name).addEventListener('change',()=>{updateForm();commitTransaction();});id(name).addEventListener('blur',()=>{updateForm();commitTransaction();});});
  id('addEvent').onclick=()=>{const name=id('eventName').value.trim();if(!name)return;beginTransaction();state.events.push({name,distanceInches:Math.max(0,finite(id('eventDistance').value,0))});id('eventName').value='';commitTransaction();};
  id('undo').onclick=undo;id('redo').onclick=redo;
  id('copyJson').onclick=async()=>{const exportedJson=serializeDocument();try{await navigator.clipboard.writeText(exportedJson);if(serializeDocument()===exportedJson)state.savedBaselineJson=exportedJson;updateSavedState();setStatus('JSON 已複製到剪貼簿。');}catch(error){setStatus('瀏覽器不允許自動複製 JSON。');}};
  id('downloadJson').onclick=()=>{const exportedJson=serializeDocument(),blob=new Blob([exportedJson],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='swerve-path-v2.json';a.click();URL.revokeObjectURL(url);state.savedBaselineJson=exportedJson;updateSavedState();setStatus('JSON 下載流程已啟動。');};
  id('loadJson').onclick=()=>{try{loadDocument(JSON.parse(id('jsonOutput').value));}catch(error){setStatus('JSON 載入失敗：'+error.message);}};
  id('loadJsonFile').onclick=()=>id('jsonFile').click();id('jsonFile').onchange=event=>{const file=event.target.files&&event.target.files[0];if(!file)return;const reader=new FileReader();reader.onload=()=>{try{loadDocument(JSON.parse(String(reader.result)));}catch(error){setStatus('JSON 載入失敗：'+error.message);}};reader.onerror=()=>setStatus('JSON 檔讀取失敗。');reader.readAsText(file);event.target.value='';};
  id('copyJava').onclick=async()=>{updateValidation();if(state.validation.errors.length){setStatus('存在阻擋性 Error，不能 Java Export。');return;}try{await navigator.clipboard.writeText(generateJava());setStatus('Java 已複製到剪貼簿。');}catch(error){setStatus('瀏覽器不允許自動複製。');}};
  id('play').onclick=()=>{if(state.playing){stopAnimation();return;}updateValidation();if(state.validation.errors.length||!ensureCache().playableSegments.length){setStatus('Validation Error 存在，無法播放。');return;}if(state.animationDistance>=ensureCache().totalLength-1e-9)state.animationDistance=0;state.playing=true;state.animationLastTimestamp=null;id('play').textContent='暫停';scheduleFrame();};
  id('resetAnimation').onclick=()=>{state.playing=false;state.animationLastTimestamp=null;state.animationDistance=0;id('play').textContent='播放';renderField();};
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&state.playing){state.playing=false;state.animationLastTimestamp=null;id('play').textContent='播放';renderField();setStatus('頁面進入背景，播放已暫停。');}});

  state.segments = [defaultLine({x:0,y:0})];
  renderAll(); state.savedBaselineJson = serializeDocument(); updateSavedState();
})();
