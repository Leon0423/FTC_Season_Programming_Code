const fs = require('fs'), path = require('path'), assert = require('assert');
// 偏差頁：放進已知的錯誤，看結論對不對（角度往左為正）
const web = fs.readFileSync(path.join(__dirname, 'web/index.html'), 'utf8'), from = web.indexOf('const kMissSpots');
const fixLine = web.match(/const fix = .*/)[0], diagnoseMiss = eval(`(() => { ${fixLine}\n${web.slice(from, web.indexOf('/** 現在能不能點', from))}\n return diagnoseMiss; })()`);
const shotsAt = (deg, half = .5) => [-1, -.5, .5, 1].map(n => deg + n * half), car = { distCm: 128, axisCm: [-3.8, 0] };
const miss = (degs, half, more) => diagnoseMiss(degs.map(d => d == null ? [] : shotsAt(d, half)), { ...car, ...more });
assert(/射 4 球/.test(miss([null, null, null]).text));
assert.equal(miss([2, null, null]).step, -2, '偏左 → 修正減');
assert.equal(miss([-2, null, null]).step, 2, '偏右 → 修正加');
assert(/砲台朝左 90°/.test(miss([.5, null, null]).text), '不到 1° 不算偏');
assert(/太散/.test(miss([2, null, null], 4).text) && !miss([2, null, null], 4).item, '球太散不能叫人調');
assert(/太散/.test(miss([1.3, null, null], 1).text) && miss([1.5, null, null], 1).step === -1.5, '4 球：平均要超過全距的 0.717 倍');
assert(/都準/.test(miss([.2, -.5, .6]).text));
// 轉軸真的在 (ax, ay)、程式以為在 (-3.8, 0)，正前方已經用修正調準
const axis = (ax, ay) => [0, 90, -90].map(deg => { const r = deg * Math.PI / 180; return (-(ax + 3.8) * Math.sin(r) + ay * (Math.cos(r) - 1)) / 128 * 180 / Math.PI; });
assert(/前後 1\.\d cm/.test(miss(axis(1.2, 0)).checks.join()) && !/左右 /.test(miss(axis(1.2, 0)).checks.join()), '前後量錯 5 cm');
assert(/左右 5\.\d cm/.test(miss(axis(-3.8, 5)).checks.join()) && !/前後 /.test(miss(axis(-3.8, 5)).checks.join()), '左右量錯 5 cm');
const oneSide = miss([0, -3, 0]);   // 使用者遇到的：只有左邊偏右
assert(oneSide.checks.length === 4 && /硬體/.test(oneSide.checks[3]) && !oneSide.item, '只有一邊偏：硬體排最後');
const wide = miss([0, 3, -3], .5, { rangeDeg: 350 });
assert(wide.item === 'turretRange' && wide.step === 12, 'SERVO 型轉過頭 → 全程加');
console.log('偏差頁 OK');

const html = fs.readFileSync(path.join(__dirname, '../../TeamCode/src/main/assets/swerve_tuner/index.html'), 'utf8').replace(/\r\n/g, '\n');
const part = name => { const i = html.indexOf(`const ${name} = (() => {`); return html.slice(i, html.indexOf('\n})();', i) + 6); };
const { Metrics, Tune, Steps } = eval(`(() => { ${['Metrics', 'Tune', 'Steps'].map(part).join('\n')}\n return { Metrics, Tune, Steps }; })()`);

// 0. 畫面一律公制：存的值是 in，顯示 cm 與 %
assert.equal(Steps.shownText('pedroTranslationToleranceIn', 2), '5.1 cm');
assert.equal(Steps.shownText('pedroMaxSpeedInPerSec', 65), '76 %');

// 1. 計算：假的輪子平順轉到目標
function overshoot(extra) {
  const rows = [];
  let start = 0, prev = 0;
  Metrics.PID_STEPS.forEach(([target, sec], i) => {
    for (let t = 0; t < sec; t += .02) { const deg = target + (prev - target) * Math.exp(-t / .04) + extra(i, t); rows.push([start + t, target, deg, deg, deg, deg, 0, 0, 0, 0]); }
    start += sec;
    prev = target;
  });
  return Metrics.pid({ params: { steps: Metrics.PID_STEPS }, rows }).FL;
}
const spike = overshoot((i, t) => i === 3 && Math.abs(t - .4) < .005 ? 120 : 0);
assert(spike.overshootDeg < 1 && spike.missed === 0, '編碼器只跳一筆，不能算成衝過頭、沒到位');
assert(overshoot((i, t) => i === 13 && t > .1 && t < .3 ? 20 : 0).overshootDeg > 14, '快速反轉後每次都衝過頭，要看得出來');

// 2. 自動調參
const gains = { kP: .2, kD: .005, kF: .1 }, turn = Steps.STEPS.find(s => s.id === 'turn');
const ctx = { state: { pods: Metrics.PODS.map(name => ({ name, ...gains })), halfPower: Object.fromEntries(Metrics.PODS.map(p => [p, .2])), constants: {} }, memo: { start: { FL: .07, FR: .07, BL: .07, BR: .07 } }, history: [] };
const make = () => Tune.create(turn.tune.lanes(ctx), turn.tune.size), read = score => Metrics.PODS.map(() => ({ score, ok: true, safe: true }));
const tuner = make(), at = values => tuner.lanes.map(l => l.toX(values));
for (let i = 0; i < 2; i++) { assert(!tuner.open); tuner.next(); tuner.tell(read(500)); }
assert(tuner.open, '量完現在的值，就可以問 Claude');
tuner.force(at({ FL: { kP: .7, kD: .03, kF: .02 } }));
assert.deepEqual(tuner.next().values[0].FL, { kP: .7, kD: .03, kF: .02 }, '人改的數字要原封不動拿去測');
tuner.tell(read(100));
tuner.suggest(at({ FL: { kP: .25 } }));
assert.equal(tuner.next().values[0].FL.kP, .25);
tuner.tell(read(500));
tuner.enough(at({ FL: { kP: .25 } }));
while (tuner.next()) tuner.tell(read(500));
assert.equal(tuner.result()[0].FL.kP, .7, '人改的比較好，就要用人改的');
const again = make();
for (let i = 0; i < 3; i++) { again.next(); again.tell(read(500)); }
assert(again.lanes[0].points.some(p => again.lanes[0].near(p.x, again.lanes[0].toX(again.log[2].values[0]))), '測過的數字再測一次，要算同一組');

// 3. 硬體確認：送到機器的格式、寫回 Constants 的那一行（方向、電壓、零點、里程計）
assert.deepEqual(Steps.toRequest({ 'driveReversed.FL': false, 'minVolts.BR': .01, ksPower: .1, xPodReversed: true }), { driveReversed: { FL: false }, minVolts: { BR: .01 }, ksPower: .1, xPodReversed: true });
const podsNow = Object.fromEntries(Metrics.PODS.map(p => [p, gains])), each = (...v) => Object.fromEntries(Metrics.PODS.map((p, i) => [p, v[i]]));
const inCode = { pods: podsNow, driveReversed: each(true, false, true, false), servoReversed: each(true, true, true, true), minVolts: each(0, 0, 0, 0), maxVolts: each(3.2, 3.2, 3.2, 3.2), offsetDeg: each(0, 0, 0, 0), xPodReversed: false, xPodOffsetMm: -150.04 };
const lines = Steps.copyLines({ memo: {}, state: { ...inCode, pods: ctx.state.pods, driveReversed: each(false, false, true, false), maxVolts: each(3.2, 3.185, 3.2, 3.2), offsetDeg: each(0, 0, 0, 244.04), xPodReversed: true, constants: inCode } }).filter(l => l.changed);
assert.deepEqual(lines.map(l => [l.name, l.value, l.old]).sort(), [['kBackRightPod.fallbackOffsetDeg', '244', '0'], ['kFrontLeftPod.driveMotorReversed', 'false', 'true'],
  ['kFrontRightPod.analogMaxVolts', '3.185', '3.2'], ['kPinpointXPodDirection', 'GoBildaPinpointDriver.EncoderDirection.REVERSED', 'FORWARD']]);

// 3-1 里程計用手推：只看方向，推歪、推短、轉不到兩圈都不能算失敗
const pushX = (forwardCm, leftCm) => Steps.judgePush('forward', { forwardCm, leftCm });
for (const cm of [80, 100, 125]) assert(pushX(cm, 25).grade === 'good' && !pushX(cm, 25).flip && pushX(-cm, 25).flip);
assert(pushX(50, 10).grade === 'ok' && pushX(3, 2).grade === 'bad' && pushX(60, 55).again && /另一個方向/.test(pushX(5, 100).text));
assert(Steps.judgePush('left', { forwardCm: 10, leftCm: -95 }).flip);
assert(Steps.judgeTurn(660).grade === 'good' && Steps.judgeTurn(400).grade === 'ok' && Steps.judgeTurn(-720).grade === 'bad' && Steps.judgeTurn(5).grade === 'bad' && Steps.judgeTurn(400, true).grade === 'bad');
assert.equal(Steps.judgeOffsets({ x: -150, y: 0 }, { x: -115, y: -7 }).grade, 'good', '手轉差幾公分是正常的');
assert.deepEqual(Steps.judgeOffsets({ x: 150, y: 0 }, { x: -145, y: 5 }).wrongSign, ['x']);
const spin = Array.from({ length: 300 }, (_, i) => { const deg = i * 2.4, a = deg * Math.PI / 180, wx = 30 * Math.sin(i / 23), wy = 30 * Math.cos(i / 31); return [i * .04 + 1, wx + 5 * Math.cos(a) + 60 * Math.sin(a), wy + 5 * Math.sin(a) - 60 * Math.cos(a), deg]; });
const found = Metrics.podOffsets({ rows: spin });
assert(Math.hypot(found.xPodMm + 60, found.yPodMm - 5) < 20, `手轉算出來的位置差太多：${JSON.stringify(found)}`);

// 3-2 轉速前饋四顆各寫各的：只有 BR 不一樣時，只改 BR 那一格
const halves = Steps.copyLines({ memo: {}, state: { ...inCode, pods: ctx.state.pods, halfPower: each(.2, .2, .2, .26), constants: { ...inCode, halfPower: each(.2, .2, .2, .2) } } }).filter(l => l.changed);
assert.deepEqual(halves.map(l => [l.name, l.value]), [['kBackRightPod.turnHalfSpeedPower', '0.26']]);

// 4. 量測類的步驟：量到就能用，不評分
const step = id => Steps.STEPS.find(s => s.id === id), history = (...list) => ({ ...ctx, history: list.map(measured => ({ extra: { measured } })) });
const push = result => step('breakaway').analyze([{ result: { breakaway: result } }], history({ breakaway: .1 }, { breakaway: .3 }));
assert.equal(push([.11, .12, 0, .12]).memo.breakaway, round3((.115 + .1) / 2), '0 是沒量到，要丟掉；差很多的舊紀錄不能算進平均');
assert(push([.4, .4, .4, .4]).done, '阻力大也是量到了，不能卡住');
assert(!push([0, 0, 0, 0]).done && !push([0, 0, 0, 0]).broken, '完全沒資料才要自動再測');
const spun = dps => step('heading').analyze([{ result: { headingKP: 5, params: { settleSec: 0, events: [{ type: 'step', deltaDeg: 90, holdSec: 1.5 }] },
  rows: Array.from({ length: 150 }, (_, i) => { const at = Math.min(90, i * .01 * dps); return [i * .01, 0, at, 90, 1, at < 90 ? 180 : 0, at < 90 ? dps : 0, 0]; }) } }], { ...ctx, state: { ...ctx.state, headingKP: 5 }, history: [] });
assert(spun(46).broken && !spun(155).broken, '四顆互相拉，再調 kP 也沒用');
const brake = Metrics.brakeFit([[50, 50 * .15 + 2500 / 900], [25, 25 * .15 + 625 / 900], [36, 36 * .15 + 1296 / 900], [30, 60]]);
assert(Math.abs(brake.delaySec - .15) < 1e-6 && Math.abs(brake.decel - 450) < .1, '煞車的延遲與減速度要算得回來，滑太遠的那筆不算');
assert(Metrics.brakeFit([[50, 5], [25, 2.5]]).decel <= 1000 && Metrics.brakeFit([[50, 0]]) === null);
const run = (power, speedMps, more) => ({ power, speedMps, power12: Math.abs(power), stillAccel: 0, fault: null, turnDeg: 0, ...more });
const drives = [.2, .4, .6, .8].map(p => run(p, (p - .07) / .43)), slipped = Metrics.driveLine([...drives, run(-.6, .3)]);
assert(Math.abs(slipped.kS - .07) < .002 && Math.abs(slipped.kV - .43) < .002, '打滑的那一次要先丟掉');
assert(Metrics.driveLine(drives.slice(0, 3)), '只有三次能用也要算得出來');
const dash = step('pedroDash').analyze([{ result: { maxSpeedInPerSec: 74.512, coastDecelInPerSec2: 24.651 } }], { ...ctx, history: [], state: { constants: {}, pedroMaxSpeedInPerSec: 65, pedroNaturalDecelInPerSec2: 30 } });
assert.deepEqual(dash.apply.changes, { pedroMaxSpeedInPerSec: 74.5, pedroNaturalDecelInPerSec2: 24.7 }, '送出的位數要跟機器回報的一樣');

// 5. 測完交給 Claude 判斷：只收看得懂的回答，結論照它說的改
const all = ['next', 'again', 'back', 'fix'], say = '可以用', review = (raw, options = all) => Steps.readReview(raw, options, ['sweep']);
assert.deepEqual(review({ verdict: 'back', step: 'sweep', say }), { verdict: 'back', step: 'sweep', say });
for (const bad of [null, {}, { verdict: 'next' }, { verdict: 'go', say }, { verdict: 'back', step: '沒有這一步', say }]) assert.equal(review(bad), null, '看不懂的回答不能照做');
assert.equal(review({ verdict: 'again', say }, ['next', 'fix']), null, '不能再測的時候，選了 again 不算');
const got = { grade: 'good', done: true, measured: true, headline: '', apply: { changes: { kF: 1 }, lines: [] } }, by = 'Claude';
assert(Steps.judged(got, { verdict: 'next', say, by }).apply.changes.kF === 1 && Steps.judged(got, { verdict: 'next', say, by }).measured);
for (const verdict of ['again', 'back', 'fix']) { const out = Steps.judged(got, { verdict, say, by }); assert(!out.done && out.grade === 'bad' && out.apply.accept, '不能用的值不可以自己套用'); }
assert(Steps.judged({ grade: 'bad', done: false }, { verdict: 'next', say, by }).done, 'Claude 說可以用，就能往下走');
assert(Steps.judged(got, { problem: '沒有網路' }).done, '問不到時照內建的標準');

// 6. Claude 說穩定了：只再測它選的那一組，不用跑滿
const quick = make();
for (let i = 0; i < 2; i++) { quick.next(); quick.tell(read(500)); }
quick.enough(at({ FL: { kP: .2 } }));
while (quick.next()) quick.tell(read(500));
assert(quick.stable && quick.round <= 6, `穩定了就該停，結果跑了 ${quick.round} 輪`);
const shaky = make();
for (let i = 0; i < 2; i++) { shaky.next(); shaky.tell(read(500)); }
shaky.enough(at({ FL: { kP: .2 } }));
while (shaky.next()) shaky.tell(Metrics.PODS.map(() => ({ score: 500, ok: false, safe: true })));
assert(!shaky.stable, '一直不能用，就不能說穩定了');
function round3(v) { return Math.round(v * 1000) / 1000; }
console.log('OK');
