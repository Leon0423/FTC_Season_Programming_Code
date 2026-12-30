// =====================================================================
// ! 蓋住畫面的東西一定要拿得掉：任何錯誤、讀不到模型、跑太久，都直接結束
// 1. 什麼時候播、播哪一招   5. 每個零件在哪裡
// 2. 時間表                 6. 畫一格
// 3. 著色器                 7. 開始與結束
// 4. 車子怎麼開、輪子朝哪裡   8. 音效
// =====================================================================
(() => {
  'use strict';
  // =====================================================================
  // 1. 什麼時候播、播哪一招
  // =====================================================================
  if (location.pathname !== '/' || window !== top || matchMedia('(prefers-reduced-motion: reduce)').matches) return;
  const memory = (key, value, box = 'sessionStorage') => { try { return value === undefined ? window[box].getItem(key) : window[box].setItem(key, value); } catch { return null; } };
  /** 只有「重新整理」和「第一次直接打開」才播；從別頁切過來、按上一頁都不播。回傳 null = 不播 */
  function choose() {
    if (memory('swerve-tuner-mode') === 'robot') return null;   // ! 正在接真的機器：不能蓋住 STOP
    const how = performance.getEntriesByType('navigation')[0]?.type, turn = memory('boot-turn');
    const fromHere = document.referrer && new URL(document.referrer).hostname === location.hostname;
    if (how !== 'reload' && (turn !== null || fromHere || how === 'back_forward')) return null;
    memory('boot-turn', +turn + 1);
    return turn === null ? 'build' : ['drift', 'spin', 'burst'][turn % 3];
  }

  // =====================================================================
  // 2. 時間表（單位 s）
  // =====================================================================
  const kMoves = {build: {from: 0, hit: 1.34}, spin: {from: 0.95, hit: 1.42}, burst: {from: 0.95, hit: 1.54}, drift: {from: 0.95, hit: 1.42}};
  const kScanSec = 0.55;
  const kLandFrom = 0.42, kLandSpread = 0.5, kLandSec = 0.42;
  const kDockFrom = 1.95, kEnd = 2.7;          // 鏡頭拉到正上方，縮小降落
  let kind = 'build', time = 0, hit = 0;
  const kPixels = 'boot-pixels', pixels = () => +memory(kPixels, undefined, 'localStorage') || 1.3e6;

  const clamp01 = v => Math.max(0, Math.min(1, v));
  const part = (from, sec) => clamp01((time - from) / sec);
  const mix = (a, b, k) => a + (b - a) * k;
  const smooth = k => k * k * (3 - 2 * k);
  const easeOut = k => 1 - (1 - k) ** 4;
  const easeInOut = k => k < 0.5 ? 8 * k ** 4 : 1 - 8 * (1 - k) ** 4;
  /** 衝過頭一點再彈回來 */
  const spring = k => 1 - Math.exp(-6 * k) * Math.cos(9 * k) * (1 - k);

  // =====================================================================
  // 3. 著色器
  // =====================================================================
  const kPartVertex = `#version 300 es
  layout(location=0) in vec3 at; layout(location=1) in vec3 normal; layout(location=2) in vec3 rgb;
  uniform mat4 model, view; uniform vec4 place; uniform vec2 rise;   // rise = 這個零件最低、最高的地方
  out vec3 world, side, paint; out float level;
  void main() {
    vec4 p = model * vec4(at * 32.767, 1.0);
    world = p.xyz; side = mat3(model) * normal; paint = rgb;
    level = (at.y * 32.767 - rise.x) / (rise.y - rise.x);
    gl_Position = view * p;
    gl_Position.xy = gl_Position.xy * place.xy + place.zw * gl_Position.w;
  }`;
  // ! 有 discard 的著色器會讓顯示卡不能提早略過被擋住的像素，內顯會慢一倍：裝好的零件用沒有 discard 的那一份（BUILT）
  const partPixel = built => `#version 300 es
  ${built ? '#define BUILT' : ''}
  precision highp float;
  in vec3 world, side, paint; in float level;
  uniform vec3 eye; uniform float solid, scan, flash, alpha; uniform int lines;      // alpha < 1 = 壓克力
  out vec4 color;
  const vec3 glow = vec3(0.97, 0.80, 0.36);
  void main() {
    float front = scan - world.y;
#ifndef BUILT
    if (front < 0.0) discard;                        // 掃描面還沒到的地方不畫
#endif
    float edge = solid * 1.08 - level;               // 實體由下往上長出來
    if (lines == 1) {
      float hot = exp(-front * 0.45), wire = 1.0 - smoothstep(-0.05, 0.05, edge);
      float k = clamp(max(wire, alpha < 1.0 ? 0.55 : 0.0) + hot + flash, 0.0, 1.0);     // 壓克力的邊像側面打光，一直是亮的
      vec3 c = mix(vec3(0.045, 0.04, 0.045), glow + hot * 0.6, k);
      float a = mix(0.45, 0.8, k);
      color = vec4(c * a, a);
      return;
    }
    vec3 n = normalize(side), toEye = normalize(eye - world);
    if (dot(n, toEye) < 0.0) n = -n;
#ifndef BUILT
    if (edge < 0.0) {                                // 還沒裝好：暗色的全息影像，擋住後面的線才不會亂成一團
      if (alpha < 1.0) discard;
      color = vec4(vec3(0.07, 0.062, 0.07) + glow * pow(1.0 - max(dot(n, toEye), 0.0), 2.0) * 0.34, 1.0);
      return;
    }
#endif
    vec3 base = pow(paint, vec3(2.2));
    float key = max(dot(n, normalize(vec3(0.45, 0.85, 0.35))), 0.0);
    float rim = pow(1.0 - max(dot(n, toEye), 0.0), 3.0);
    float shine = pow(max(dot(n, normalize(normalize(vec3(0.45, 0.85, 0.35)) + toEye)), 0.0), 40.0);
    vec3 c = base * (0.08 + 0.06 * n.y + 1.15 * key * key) + base * vec3(0.12, 0.18, 0.30) * max(-n.x, 0.0)
           + glow * rim * 0.30 + shine * 0.35;
    c = pow(c, vec3(1.0 / 2.2));
    c += glow * (exp(-edge * 26.0) * step(solid, 0.999) + flash * 0.55);
    float a = clamp(alpha + (1.0 - step(0.999, alpha)) * (rim * 0.5 + shine), 0.0, 1.0);
    color = vec4(c * a, a);
  }`;
  const kFloorVertex = `#version 300 es
  uniform mat4 view; out vec2 spot;
  void main() { spot = (vec2(gl_VertexID & 1, gl_VertexID >> 1) * 2.0 - 1.0) * 170.0; gl_Position = view * vec4(spot.x, 2.0, spot.y, 1.0); }`;
  const kFloorPixel = `#version 300 es
  precision highp float;
  in vec2 spot; uniform float wave, show; uniform vec2 car; out vec4 color;
  float grid(float size) { vec2 p = spot / size, d = abs(fract(p - 0.5) - 0.5) / fwidth(p); return 1.0 - min(min(d.x, d.y), 1.0); }
  void main() {
    float far = length(spot), fade = exp(-far * far / 5200.0) * show;
    float ring = wave * 150.0, hit = exp(-pow((far - ring) / 3.0, 2.0)) * (1.0 - wave) * step(0.001, wave);
    float line = (grid(10.0) * 0.10 + grid(60.96) * 0.34) * fade * (1.0 + hit * 5.0) + hit * 0.42;
    vec2 q = max(abs(spot - car) - 13.0, 0.0);
    float shade = exp(-dot(q, q) / 40.0) * 0.6 * show;
    color = vec4(vec3(0.97, 0.85, 0.47) * line, line + shade * (1.0 - line));
  }`;
  const kSparkVertex = `#version 300 es
  uniform mat4 view; uniform float age, swirl; out float heat;   // swirl = 往轉圈的方向甩多少 rad
  float hash(float n) { return fract(sin(n * 91.345) * 47453.5453); }
  void main() {
    float id = float(gl_VertexID / 2), tail = float(gl_VertexID & 1);
    float t = max(age - tail * 0.028, 0.0), a = hash(id) * 6.2832, speed = 60.0 + 150.0 * hash(id + 7.0);
    vec3 from = vec3(cos(a), 0.0, sin(a)) * 17.0, go = vec3(cos(a - swirl), 0.25 + 0.9 * hash(id + 3.0), sin(a - swirl)) * speed;
    vec3 p = from + vec3(0.0, 8.9, 0.0) + go * t * (1.0 - 0.45 * t) + vec3(0.0, -190.0, 0.0) * t * t;
    heat = (1.0 - tail) * max(1.0 - age / (0.3 + 0.35 * hash(id + 5.0)), 0.0);
    gl_Position = view * vec4(max(p.x, -1e3), max(p.y, 2.0), p.z, 1.0);
  }`;
  const kSparkPixel = `#version 300 es
  precision highp float;
  in float heat; out vec4 color;
  void main() { color = vec4(mix(vec3(1.0, 0.5, 0.05), vec3(1.0, 0.95, 0.75), heat) * heat, 0.0); }`;

  // =====================================================================
  // 4. 車子怎麼開、輪子朝哪裡（單位 cm、rad）
  // =====================================================================
  const kPlateCm = 33.2, kWheelCm = 2.8;
  let to;
  /** 第 t 秒車子的 [前, 左, 車頭] */
  function pose(t) {
    const at = (from, sec) => clamp01((t - from) / sec);
    if (kind === 'spin') return [0, 0, 2 * Math.PI * smooth(at(0.95, 0.98))];
    if (kind === 'drift') {
      const away = (36 * Math.max(1.6, innerWidth / innerHeight) + 30) * (1 - at(0.95, 0.62)) ** 3;
      return [away * Math.sin(0.7), -away * Math.cos(0.7), -Math.PI * (1 - smooth(at(0.95, 0.8)))];
    }
    return [0, 0, 0];
  }
  const wheels = [0, 1, 2, 3].map(() => ({}));
  /** 四顆輪子現在的方向與滾了多少：spin、drift 照 swerve 運動學，由車子怎麼動反推 */
  function moveWheels(model, dtSec) {
    const cross = Math.PI / 4 * (1 - spring(part(hit + 0.02, kind === 'build' ? 0.62 : 0.42)));   // X 字 → 轉正
    const now = pose(time), soon = pose(time + 0.004), [left, front] = model.module;
    wheels.forEach((wheel, corner) => {
      const side = corner % 2 ? -1 : 1, a = corner * Math.PI / 2;
      if (kind === 'build' || kind === 'burst') {
        wheel.steerRad = side * cross + (kind === 'build' ? Math.PI * 2 * (1 - easeOut(part(0.5, 1.0))) : 0);
        wheel.rollRad = 0.9 * time + 16 * Math.max(0, time - hit) ** 2;
        return;
      }
      const f = Math.cos(a) * front - Math.sin(a) * left, l = Math.cos(a) * left + Math.sin(a) * front;      // 這顆輪子在車上的位置
      const place = ([x, y, yaw]) => [x + Math.cos(yaw) * f - Math.sin(yaw) * l, y + Math.sin(yaw) * f + Math.cos(yaw) * l];
      const [x0, y0] = place(now), [x1, y1] = place(soon), speed = Math.hypot(x1 - x0, y1 - y0) / 0.004, trust = smooth(clamp01((speed - 10) / 50));
      const want = Math.atan2(y1 - y0, x1 - x0) - now[2];
      if (speed > 1) wheel.turn = want + Math.PI * Math.round((wheel.turn - want) / Math.PI);
      if (trust === 1) wheel.rest = Math.PI * Math.round(wheel.turn / Math.PI);
      wheel.steerRad = mix(wheel.rest + side * cross, wheel.turn, trust);
      wheel.rollRad += Math.sign(Math.cos(want - wheel.turn)) * speed * dtSec / kWheelCm;
    });
  }

  // =====================================================================
  // 5. 每個零件在哪裡（單位 cm、rad；座標 = 左、上、前）
  // =====================================================================
  const times = (a, b) => { const o = new Float32Array(16); for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) for (let k = 0; k < 4; k++) o[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k]; return o; };
  const chain = (...list) => list.reduce(times);
  const shift = (x, y, z) => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1];
  const turnX = a => [1, 0, 0, 0, 0, Math.cos(a), Math.sin(a), 0, 0, -Math.sin(a), Math.cos(a), 0, 0, 0, 0, 1];
  const turnY = a => [Math.cos(a), 0, -Math.sin(a), 0, 0, 1, 0, 0, Math.sin(a), 0, Math.cos(a), 0, 0, 0, 0, 1];

  /** 爆炸圖時離原位多遠：[往外, 往上] */
  function apart(piece) {
    const high = (piece.box[0][1] + piece.box[1][1]) / 2;
    if (piece.module) return [9 + (piece.name === '邊牆' ? 12 : 0), (high - 6.5) * 3.2];
    return [0, {'下板': -7, 'Control Hub': 2, '上板': 14, '電池座': 21, '電池': 28}[piece.name] ?? 0];
  }
  /** 裝回去的順序，0 = 最先 */
  const order = (piece, corner) => clamp01((piece.box[0][1] + piece.box[1][1]) / 2 / 13 + (piece.name === '電池' ? 0.2 : 0)) * 0.9 + corner * 0.033;

  /** 齒輪照真的齒數轉：18T→45T、12T→24T、16T→32T、傘齒輪 1:2 */
  function motion(piece, model, corner) {
    const {steerRad, rollRad} = wheels[corner];
    if (piece.how === 'fix') return times(turnY(corner * Math.PI / 2), shift(model.module[0], 0, model.module[1]));
    const base = chain(turnY(corner * Math.PI / 2), shift(model.module[0], 0, model.module[1]));
    const own = steerRad - corner * Math.PI / 2;
    const x = (piece.box[0][0] + piece.box[1][0]) / 2, z = (piece.box[0][2] + piece.box[1][2]) / 2;
    const spin = a => chain(shift(x, 0, z), turnY(a), shift(-x, 0, -z));
    switch (piece.how) {
      case 'steer': return times(base, turnY(own));
      case 'idler': return chain(base, turnY(own), spin(-2 * rollRad));
      case 'roll': return chain(base, turnY(own), shift(0, model.wheelHeight, 0), turnX(rollRad), shift(0, -model.wheelHeight, 0));
      case 'drive': return times(base, turnY(4 * rollRad));
      case 'motor': return times(base, spin(8 * rollRad));
      default: return times(base, spin(-2.5 * own));                // servo
    }
  }

  /** left = 離原位多遠（1 = 完全拆開），solid = 實體長出來多少，flash = 剛裝好的閃光 */
  function progress(piece, corner) {
    const glow = since => since > 0 ? Math.exp(-since * 9) : 0;
    if (kind === 'build') {
      const from = kLandFrom + kLandSpread * order(piece, corner), since = time - from - kLandSec * 0.8;
      return {left: 1 - easeInOut(clamp01((time - from) / kLandSec)), solid: clamp01(since / 0.2), flash: glow(since)};
    }
    if (kind === 'burst') {
      const from = 1.2 + 0.14 * order(piece, corner);
      return {left: 0.34 * easeOut(part(0.95, 0.24)) * (1 - clamp01((time - from) / 0.2) ** 3), solid: 1, flash: glow(time - from - 0.2)};
    }
    return {left: 0, solid: 1, flash: 0};
  }

  // =====================================================================
  // 6. 畫一格
  // =====================================================================
  function createStage(canvas, model, body) {
    const gl = canvas.getContext('webgl2', {alpha: true, antialias: true, powerPreference: 'high-performance'});
    if (!gl) throw new Error('沒有 WebGL2');
    const program = (vertex, pixel) => {
      const p = gl.createProgram();
      for (const [kind, text] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, pixel]]) {
        const s = gl.createShader(kind);
        gl.shaderSource(s, text); gl.compileShader(s); gl.attachShader(p, s);
      }
      gl.linkProgram(p);
      if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p) || '著色器編譯失敗');
      const at = {};
      for (let i = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i--;) { const name = gl.getActiveUniform(p, i).name; at[name] = gl.getUniformLocation(p, name); }
      return {p, at};
    };
    const parts = [false, true].map(built => program(kPartVertex, partPixel(built))), floor = program(kFloorVertex, kFloorPixel), sparks = program(kSparkVertex, kSparkPixel);
    // 6-1 頂點 16 bytes 一個：位置 int16 ×3（1/1000 cm）、法線 int8 ×3、顏色 uint8 ×3
    const points = gl.createBuffer(), index = gl.createBuffer(), empty = gl.createVertexArray();
    const vertexBytes = model.parts.reduce((sum, p) => sum + p.count * 16, 0);
    gl.bindBuffer(gl.ARRAY_BUFFER, points); gl.bufferData(gl.ARRAY_BUFFER, body.subarray(0, vertexBytes), gl.STATIC_DRAW);
    for (const piece of model.parts) {
      gl.bindVertexArray(piece.vao = gl.createVertexArray());
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, index);
      [[3, gl.SHORT, 0], [3, gl.BYTE, 8], [3, gl.UNSIGNED_BYTE, 12]].forEach(([n, type, from], i) => {
        gl.enableVertexAttribArray(i);
        gl.vertexAttribPointer(i, n, type, true, 16, piece.vertex + from);
      });
    }
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, body.subarray(vertexBytes), gl.STATIC_DRAW);
    const clear = new Set(['上板', '下板', '邊牆', '皮帶輪蓋板']);       // 壓克力：看得到裡面
    const copies = model.parts.flatMap(piece => (piece.module ? [0, 1, 2, 3] : [0]).map(corner => ({piece, corner})));
    gl.enable(gl.DEPTH_TEST);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.polygonOffset(1, 1);

    return {
      gl,
      sharp: 0,
      draw({view, eye, place, floorShow}) {
        const ratio = Math.min(devicePixelRatio || 1, Math.sqrt(this.sharp / (canvas.clientWidth * canvas.clientHeight)));
        const [front, left, yaw] = pose(time), car = times(shift(left, 0, front), turnY(yaw));
        const w = Math.round(canvas.clientWidth * ratio), h = Math.round(canvas.clientHeight * ratio);
        if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
        gl.viewport(0, 0, w, h);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        // 6-2 地板
        gl.enable(gl.BLEND); gl.depthMask(false);
        gl.bindVertexArray(empty);
        if (floorShow > 0) {
          gl.useProgram(floor.p);
          gl.uniformMatrix4fv(floor.at.view, false, view);
          gl.uniform1f(floor.at.wave, part(hit, 0.6)); gl.uniform1f(floor.at.show, floorShow); gl.uniform2f(floor.at.car, left, front);
          gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
        }
        // 6-3 零件：先不透明的，再線，最後壓克力
        for (const {p, at} of parts) {
          gl.useProgram(p);
          gl.uniformMatrix4fv(at.view, false, view); gl.uniform4fv(at.place, place); gl.uniform3fv(at.eye, eye);
          gl.uniform1f(at.scan, kind === 'build' ? mix(-6, 62, smooth(part(0, kScanSec))) : 1e3);
        }
        const states = copies.map(({piece, corner}) => {
          const {left, solid, flash} = progress(piece, corner), [out, up] = apart(piece);
          const base = piece.module ? motion(piece, model, corner) : shift(0, 0, 0), a = corner * Math.PI / 2, r = out * left * Math.SQRT1_2;
          const away = shift((Math.cos(a) + Math.sin(a)) * r, up * left, (Math.cos(a) - Math.sin(a)) * r);
          return {piece, model: chain(car, away, base), solid, flash};
        });
        const each = (list, lines, alpha) => {
          for (const built of [true, false]) {
            const {p, at} = parts[+built], some = list.filter(s => built === s.solid >= 1);
            gl.useProgram(p);
            gl.uniform1i(at.lines, lines); gl.uniform1f(at.alpha, alpha);
            for (const s of some) drawOne(s, at, lines);
          }
        };
        const drawOne = (s, at, lines) => {
          gl.bindVertexArray(s.piece.vao);
          gl.uniformMatrix4fv(at.model, false, s.model); gl.uniform1f(at.solid, s.solid); gl.uniform1f(at.flash, s.flash);
          gl.uniform2f(at.rise, s.piece.box[0][1], s.piece.box[1][1]);
          const [from, count] = lines ? s.piece.line : s.piece.face;
          gl.drawElements(lines ? gl.LINES : gl.TRIANGLES, count, gl.UNSIGNED_SHORT, from);
        };
        const full = states.filter(s => !clear.has(s.piece.name)), glass = states.filter(s => clear.has(s.piece.name));
        gl.disable(gl.BLEND); gl.depthMask(true); gl.enable(gl.POLYGON_OFFSET_FILL);
        each(full, 0, 1);
        gl.disable(gl.POLYGON_OFFSET_FILL); gl.enable(gl.BLEND); gl.depthMask(false);
        each(full, 1, 1);
        each(glass, 0, 0.07); each(glass, 1, 0.07);
        // 6-4 火花
        const age = time - hit;
        if (age > 0 && age < 0.7) {
          gl.useProgram(sparks.p); gl.bindVertexArray(empty);
          gl.uniformMatrix4fv(sparks.at.view, false, view); gl.uniform1f(sparks.at.age, age); gl.uniform1f(sparks.at.swirl, kind === 'spin' ? 1.1 : 0);
          gl.drawArrays(gl.LINES, 0, 360);
        }
        gl.depthMask(true);
      },
    };
  }

  // =====================================================================
  // 7. 開始與結束
  // =====================================================================
  const kLetters = [...'SWERVE'].map((c, i) => `<span style="--i:${i}">${c}</span>`).join('');
  const kStyle = `<style>
    #boot { position:fixed; inset:0; z-index:9999; overflow:hidden; cursor:pointer; }
    #boot i { position:absolute; inset:0; background:radial-gradient(120% 90% at 50% 42%,#4a3a08 0,#221d10 45%,#100d06 100%) #100d06; opacity:.99; }
    #boot b { position:absolute; inset:0; display:flex; align-items:center; justify-content:center; padding-bottom:22vh; white-space:nowrap; user-select:none;
      font:700 min(27vw,62vh)/1 Bahnschrift,"DIN Condensed",Impact,sans-serif; font-stretch:75%; letter-spacing:.01em; color:#2c2410; -webkit-text-stroke:4px #8a7a45; paint-order:stroke; }
    #boot b + b { color:#ffce1f; }
    #boot b + b span { opacity:.004; }
    #boot b span { display:inline-block; will-change:transform,opacity; animation:boot-in .6s calc(var(--i) * .05s) cubic-bezier(.16,1,.3,1) both; }
    #boot canvas { position:absolute; inset:0; width:100%; height:100%; opacity:0; }
    @keyframes boot-in { from { opacity:0; transform:translateY(60%); } }
  </style>`;
  let layer = null, stage = null, canvas = null, guard = 0;
  function finish() {
    if (!layer) return;
    clearTimeout(guard);
    layer.remove();
    layer = null;
    speaker?.disconnect();                       // 按掉動畫，聲音一起停
    speaker = null;
    document.body.classList.remove('booting');
    removeEventListener('keydown', finish, true);
    if (canvas) canvas.width = canvas.height = 1;   // 顯示卡的記憶體還回去
  }

  /** 降落在哪裡：畫面 px，deg = 車頭方向（逆時針，0 = 朝右） */
  function landing() {
    const found = window.bootTarget?.();
    if (found) return found;
    const box = document.querySelector('#logo, #home svg')?.getBoundingClientRect();
    return box?.width ? {x: box.left + box.width / 2, y: box.top + box.height / 2, size: box.width * 0.8, deg: 90} : null;
  }

  const kFov = 0.56;                           // 單位 rad
  function frame() {
    const w = canvas.clientWidth, h = canvas.clientHeight, tall = Math.max(1, h / w * 1.25);   // 直的螢幕要離遠一點才放得下
    const dock = easeInOut(part(kDockFrom, kEnd - kDockFrom - 0.1));
    if (to === undefined && time > kDockFrom) to = landing();
    // 7-1 鏡頭：繞著車子轉，最後到正上方，車頭對準網頁上那台車的方向
    const deg = (to ? to.deg : 90) * Math.PI / 180, last = Math.atan2(-Math.cos(deg), -Math.sin(deg));
    const orbit = mix(-1.5, 0.75, easeOut(part(0, 2.3))), home = last + 2 * Math.PI * Math.round((orbit + 0.5 - last) / (2 * Math.PI));
    const shake = time > hit ? Math.exp(-(time - hit) * 13) * Math.sin((time - hit) * 95) : 0;
    const yaw = mix(orbit, home, dock), pitch = mix(mix(0.2, 0.5, smooth(part(0.2, 1.3))), Math.PI / 2, dock);
    const near = 5, end = 600, f = 1 / Math.tan(kFov / 2), closer = easeInOut(part(0.6, 0.85));
    const far = mix(mix(150, 80, closer), 105, dock) * tall, up = mix(mix(17, 7, closer), 8.9, dock) + shake * 0.5;
    const lens = [f * h / w, 0, 0, 0, 0, f, 0, 0, 0, 0, (end + near) / (near - end), -1, 0, 0, 2 * end * near / (near - end), 0];
    const view = chain(lens, shift(0, 0, -far), turnX(pitch), turnY(-yaw), shift(0, -up, 0));
    const eye = [Math.sin(yaw) * Math.cos(pitch) * far, up + Math.sin(pitch) * far, Math.cos(yaw) * Math.cos(pitch) * far];
    // 7-2 縮小、移到目標上
    let place = [1, 1, 0, 0];
    if (to) {
      const small = mix(1, to.size / (kPlateCm * f * h / 2 / far), dock);
      place = [small, small, (2 * to.x / w - 1) * dock, (1 - 2 * to.y / h) * dock];
    }
    stage.draw({view, eye, place, floorShow: smooth(part(0, 0.4)) * (1 - smooth(part(kDockFrom, 0.3)))});
    // 7-3 背景與大字
    const open = smooth(part(kDockFrom + 0.2, 0.42));
    canvas.style.opacity = Math.min(part(kMoves[kind].from, 0.12), to || time < kDockFrom ? 1 - part(kEnd - 0.12, 0.12) : 1 - open);
    const shown = 1 - smooth(part(kDockFrom - 0.1, 0.35)), gold = time > hit ? shown * (0.22 + 0.78 * (1 - part(hit, 0.3))) : 0.004;
    layer.querySelector('i').style.opacity = 1 - open;
    layer.querySelectorAll('span').forEach((letter, i) => letter.style.opacity = i < 6 ? shown : gold);
    if (time > kDockFrom) document.body.classList.remove('booting');
    layer.style.pointerEvents = open > 0.5 ? 'none' : '';
  }

  const nextFrame = () => new Promise(requestAnimationFrame);
  const load = async () => {
    const reply = await fetch('/boot.bin.gz');
    if (!reply.ok) throw new Error('讀不到模型');
    const raw = await new Response(reply.body.pipeThrough(new DecompressionStream('gzip'))).arrayBuffer(), length = new DataView(raw).getUint32(0, true);
    return [JSON.parse(new TextDecoder().decode(new Uint8Array(raw, 4, length))), new Uint8Array(raw, 4 + length)];
  };

  async function play(next) {
    if (layer) return;
    kind = next;
    ({from: time, hit} = kMoves[kind]);
    to = undefined;
    for (const wheel of wheels) Object.assign(wheel, {turn: 0, rest: 0, steerRad: 0, rollRad: 0});
    // 7-4 先蓋住
    try { audio ??= new AudioContext(); audio.resume(); } catch { /* 沒有聲音也照播 */ }
    const mine = layer = document.createElement('div');
    layer.id = 'boot';
    layer.setAttribute('aria-hidden', 'true');
    layer.innerHTML = kStyle + `<i></i><b>${kLetters}</b><b>${kLetters}</b>`;
    document.body.prepend(layer);
    addEventListener('keydown', finish, true);
    layer.addEventListener('click', finish);      // ! 不能用 pointerdown：觸控時手指離開才會點擊，會按到底下的按鈕
    guard = setTimeout(finish, 6000);
    try {
      const [model, body] = await load();
      // 7-5 * 慢的事都在開始之前做完：網頁第一次排版與重畫、顯示卡第一次用著色器，各要 0.1 ~ 0.3 s
      const until = performance.now() + 800;
      do await nextFrame(); while ((document.readyState !== 'complete' || !landing()) && performance.now() < until);
      await nextFrame();
      if (layer !== mine) return;
      document.body.classList.add('booting');
      if (!stage || stage.gl.isContextLost()) stage = createStage(canvas = document.createElement('canvas'), model, body);
      layer.append(canvas);
      stage.sharp = pixels();
      const from = time;
      for (time of [hit + 0.1, from]) { moveWheels(model, 0); frame(); }
      stage.gl.readPixels(0, 0, 1, 1, stage.gl.RGBA, stage.gl.UNSIGNED_BYTE, new Uint8Array(4));   // 等顯示卡真的畫完
      time = from;
      for (const wheel of wheels) Object.assign(wheel, {turn: 0, rest: 0, rollRad: 0});
      canvas.style.opacity = 0;
      // 7-6 開始
      playSound();
      let last = 0, before = 0, drawn = 0;
      requestAnimationFrame(function step(now) {
        if (layer !== mine) return;
        requestAnimationFrame(step);
        const gap = now - before;
        before = now;
        if (gap < 9 && now - last < 10.5) return;
        const dtSec = last ? Math.min(now - last, 100) / 1000 : 0;   // 卡一下的時候不要整段跳過去
        last = now;
        time += dtSec;
        if (time >= kEnd) {
          const frameMs = (time - from) * 1000 / drawn, most = frameMs < 14.5 ? 2.6e6 : 1.3e6;
          memory(kPixels, frameMs > 18.5 ? Math.max(stage.sharp * 0.6, 6e5) : frameMs < 17.5 ? Math.max(stage.sharp, Math.min(stage.sharp * 1.6, most)) : stage.sharp, 'localStorage');
          return finish();
        }
        drawn++;
        try { moveWheels(model, dtSec); frame(); } catch (e) { console.warn('開機動畫', e); finish(); }
      });
    } catch (e) { console.warn('開機動畫', e); if (layer === mine) finish(); }
  }

  // =====================================================================
  // 8. 音效（時間單位 s，跟著第 2 區的時間表）
  //    全部用 WebAudio 現場合成，沒有用到別人的錄音：零件扣上、齒輪咬合、撞到底、馬達拉高轉速
  // =====================================================================
  let audio = null, speaker = null;
  function playSound() {
    // ! 瀏覽器不准自動播放時（剛打開網頁、還沒點過）就靜音，不要排進去，不然之後會一次爆出來
    if (audio?.state !== 'running') return;
    speaker = audio.createGain();
    speaker.connect(audio.destination);
    compose(audio, speaker, audio.currentTime - time);
  }
  /** 照現在這一招排好整段聲音；start = 時間表的 0 秒在 ctx 的第幾秒 */
  function compose(ctx, out, start) {
    // 8-1 總輸出：壓住最大聲的地方，再加一點空間感
    const master = ctx.createGain(), squeeze = ctx.createDynamicsCompressor(), room = ctx.createConvolver(), wet = ctx.createGain(), rate = ctx.sampleRate;
    const noise = ctx.createBuffer(1, rate * 2, rate), echo = ctx.createBuffer(2, rate * 0.7, rate);
    noise.getChannelData(0).forEach((_, i, data) => { data[i] = Math.random() * 2 - 1; });
    for (const ch of [0, 1]) echo.getChannelData(ch).forEach((_, i, data) => { data[i] = (Math.random() * 2 - 1) * Math.exp(-i / rate / 0.11); });
    room.buffer = echo;
    master.gain.value = 0.55;                    // 總音量，範圍 0 ~ 1
    wet.gain.value = 0.16;
    master.connect(squeeze).connect(out);
    master.connect(room).connect(wet).connect(squeeze);
    // 8-2 一個聲音 = 音源 → 濾波 → 音量曲線 → 左右
    const play = (source, at, sec, {peak, attack = 0.005, filter, pan = 0, curve}) => {
      const from = Math.max(start + at, ctx.currentTime), gain = ctx.createGain(), side = ctx.createStereoPanner();
      gain.gain.setValueAtTime(0.0001, from);
      gain.gain.exponentialRampToValueAtTime(peak, from + attack);
      if (curve === 'hold') gain.gain.setValueAtTime(peak, from + sec * 0.8);
      gain.gain.exponentialRampToValueAtTime(0.0001, from + sec);
      side.pan.value = pan;
      let last = source;
      if (filter) {
        const [type, a, b = a, q = 1] = filter, node = ctx.createBiquadFilter();
        node.type = type; node.Q.value = q;
        node.frequency.setValueAtTime(a, from); node.frequency.exponentialRampToValueAtTime(b, from + sec);
        last = last.connect(node);
      }
      last.connect(gain).connect(side).connect(master);
      source.start(from); source.stop(from + sec + 0.02);
    };
    const tone = (type, at, sec, a, b, more) => {
      const osc = ctx.createOscillator(), from = Math.max(start + at, ctx.currentTime);
      osc.type = type;
      osc.frequency.setValueAtTime(a, from); osc.frequency.exponentialRampToValueAtTime(b, from + sec);
      play(osc, at, sec, more);
    };
    const hiss = (at, sec, more) => { const source = ctx.createBufferSource(); source.buffer = noise; source.loop = true; play(source, at, sec, more); };
    // 8-3 金屬：幾個不成倍數的音一起響，越高的越快消失
    const metal = (at, hz, peak, ringSec, pan = 0) => {
      [1, 2.76, 5.4, 8.93].forEach((n, i) => tone('sine', at, ringSec / (1 + i * 0.7), hz * n, hz * n * 0.995, {peak: peak / (1 + i * 0.8), attack: 0.001, pan}));
      hiss(at, 0.035, {peak: peak * 0.9, attack: 0.001, filter: ['highpass', 2600], pan});
    };
    /** 零件飛過來扣上：咻 → 喀、喀 */
    const snap = (at, i) => {
      const pan = i % 2 ? 0.55 : -0.55;
      hiss(at - 0.2, 0.22, {peak: 0.1, attack: 0.16, filter: ['bandpass', 500, 2600, 1.4], pan});
      metal(at, 620 + i * 70, 0.13, 0.12, pan);
      metal(at + 0.045, 940 + i * 90, 0.17, 0.16, pan);
    };
    /** 齒輪：齒頻的方波加上它的倍頻，轉速從 a 到 b（齒 / 秒） */
    const mesh = (at, sec, a, b, peak) => {
      tone('square', at, sec, a, b, {peak: peak * 0.5, attack: sec * 0.25, filter: ['bandpass', a * 3, b * 3, 0.9], curve: 'hold'});
      tone('sawtooth', at, sec, a * 2.01, b * 2.01, {peak: peak * 0.3, attack: sec * 0.3, filter: ['bandpass', a * 5, b * 5, 1.6], curve: 'hold', pan: 0.25});
      hiss(at, sec, {peak: peak * 0.35, attack: sec * 0.3, filter: ['bandpass', a * 7, b * 7, 2.5], curve: 'hold', pan: -0.25});
    };
    /** 馬達：低頻的嗡聲、兩個差一點點的鋸齒波、最上面的高頻嘯聲 */
    const motor = (at, sec, a, b, peak, attack) => {
      for (const [n, pan] of [[1, -0.35], [1.012, 0.35]]) tone('sawtooth', at, sec, a * n, b * n, {peak: peak * 0.34, attack, filter: ['lowpass', a * 5, b * 5, 2], curve: 'hold', pan});
      tone('triangle', at, sec, a * 0.5, b * 0.5, {peak: peak * 0.5, attack, curve: 'hold'});
      tone('sine', at, sec, a * 7.1, b * 7.1, {peak: peak * 0.07, attack, curve: 'hold'});
    };
    // 8-4 依照動畫排：零件合體（或開進來）→ 咬合 → 馬達拉高轉速 → 降落收尾
    const {from} = kMoves[kind];
    if (kind === 'build') {
      for (let i = 0; i < 6; i++) snap(kLandFrom + kLandSec * 0.8 + kLandSpread * i / 5, i);
      mesh(0.45, hit - 0.45, 420, 130, 0.16);    // 四顆輪子轉回正
    } else if (kind === 'burst') {
      hiss(from, 0.3, {peak: 0.3, attack: 0.03, filter: ['bandpass', 2400, 400, 0.8]});
      for (let i = 0; i < 4; i++) snap(from + 0.3 + i * 0.06, i);
    } else {
      motor(from, hit - from, 90, kind === 'drift' ? 260 : 420, 0.3, 0.12);
      hiss(from, hit - from, {peak: 0.16, attack: 0.2, filter: ['bandpass', 1800, 900, 1.2]});   // 輪胎
    }
    tone('sine', hit, 0.55, 130, 36, {peak: 0.8, attack: 0.002});                                // 撞到底
    hiss(hit, 0.18, {peak: 0.4, attack: 0.001, filter: ['lowpass', 3200, 300]});
    metal(hit, 330, 0.3, 0.5);
    mesh(hit + 0.06, kDockFrom - hit, 240, 900, 0.2);
    motor(hit + 0.06, kDockFrom - hit + 0.02, 85, 540, 0.34, 0.25);
    motor(kDockFrom + 0.06, kEnd - kDockFrom - 0.12, 540, 95, 0.26, 0.02);
    mesh(kDockFrom + 0.06, kEnd - kDockFrom - 0.12, 900, 160, 0.12);
    metal(kEnd - 0.1, 1250, 0.12, 0.2);                                                         // 停好，鎖上
  }

  const chosen = choose();
  if (chosen) play(chosen);
})();
