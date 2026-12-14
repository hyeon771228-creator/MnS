// 사용법:  node run_experiments.js   →  results.md 생성 (보고서 표 작성용)
// 브라우저 화면과 같은 engine.js로 모든 실험을 다시 계산합니다.
const fs = require('fs');
const path = require('path');
const E = require('./engine.js');

const net = E.buildNetwork();
const out = [];
const md = (s = '') => out.push(s);
const tbl = (h, rows) => { md('| ' + h.join(' | ') + ' |'); md('|' + h.map(() => '---').join('|') + '|'); rows.forEach((r) => md('| ' + r.join(' | ') + ' |')); md(); };
const f1 = (x) => (Math.round(x * 10) / 10).toFixed(1);
const bestZ = (r) => r.ndp.reduce((x, p) => (!x || p.attr.Z < x.attr.Z ? p : x), null);
const REG = { enabled: true, window: [30, 120] };

md('# HAZMAT-TSN 실험 결과 (자동 생성)');
md();
md(`생성: ${new Date().toISOString()} · 네트워크 ${net.nodes.length}노드 / ${net.edges.length}링크(양방향 ${net.links.length}) · 금천(O) → 노원(D) · 07:00 출발 · K=300 · θ=(0.3, 0.4, 0.3)`);
md();

// ---------------- 0. self test
md('## 0. 알고리즘 자기검증');
tbl(['테스트', '결과', '내용'], E.selfTest().map((l) => [l.name, l.pass ? 'PASS' : 'FAIL', l.detail]));

// ---------------- 1. reproduction
md('## 1. 논문 재현: 도심 비규제 vs 규제(07:30~09:00)');
const runs = { 비규제: E.solve(net, {}), 규제: E.solve(net, { stw: REG }) };
tbl(['구분', 'TSN 노드', 'TSN 링크', '확장노드', '탐색경로', 'NDP', '도심통과 NDP', 'NDP 평균시간', '최소시간', 'NDP 평균노출', '계산(ms)'],
  Object.entries(runs).map(([k, r]) => {
    const n = r.ndp, avg = (key) => n.reduce((s, p) => s + p.attr[key], 0) / n.length;
    return [k, r.stats.tsnStates, r.stats.tsnArcs, r.stats.copies, r.stats.found, n.length, n.filter((p) => p.attr.zone).length,
      f1(avg('time')), Math.min(...n.map((p) => p.attr.time)), f1(avg('exposure')), r.stats.msBuild + r.stats.msSearch];
  }));
for (const [k, r] of Object.entries(runs)) {
  md(`### ${k} — NDP 목록 (논문 표2·표5 형식)`);
  tbl(['k', 'Z', '평균노출(천인/㎢)', '통행시간(분)', '거리(km)', '경로변경', '도심', '통행도로'],
    r.ndp.map((p) => [p.k, f1(p.attr.Z), f1(p.attr.exposure), p.attr.time, f1(p.attr.dist), p.attr.changes, p.attr.zone ? '통과' : '우회', p.attr.roads.join('→')]));
}

// ---------------- X2 departure sweep
md('## X2. 출발시각 스윕 (규제 + 허가지점 대기 허용)');
const rows2 = [];
for (let d = 0; d <= 150; d += 10) {
  const r = E.solve(net, { dtw: [d, d], stw: REG, wtw: { enabled: true }, K: 100 });
  const b = bestZ(r);
  rows2.push([E.clock(d), r.ndp.length, b.attr.time, b.attr.waits, f1(b.attr.exposure), b.attr.changes, b.attr.zone ? '통과' : '우회', E.clock(b.route.arr), f1(b.attr.Z)]);
}
tbl(['출발', 'NDP', '통행시간', '대기', '평균노출', '변경', '도심', '도착', 'Z'], rows2);

// ---------------- X3 weights
md('## X3. 가중치 θ₁ 민감도 (θ₂:θ₃ = 4:3)');
const rows3 = [];
for (let i = 0; i <= 8; i++) {
  const w1 = i / 10, rest = 1 - w1, ws = [w1, rest * 4 / 7, rest * 3 / 7];
  const r = E.solve(net, { weights: ws, K: 150 }); const p = r.paths.reduce((x, q) => (!x || q.attr.Z < x.attr.Z ? q : x), null);
  rows3.push([ws.map((x) => x.toFixed(2)).join('/'), f1(p.attr.exposure), p.attr.time, f1(p.attr.dist), p.attr.changes, p.attr.zone ? '통과' : '우회', p.attr.roads.join('→')]);
}
tbl(['θ₁/θ₂/θ₃', '평균노출', '시간', '거리', '변경', '도심', 'Z 최소 경로'], rows3);

// ---------------- X4 buffer
md('## X4. 노출반경 민감도 (논문 200m vs FHWA 800m)');
tbl(['반경', 'NDP', 'Z최소 노출', 'Z최소 시간', '최소노출', '최소노출 시간', '최소노출 경로'], [0.2, 0.5, 0.8].map((b) => {
  const r = E.solve(net, { bufferOverride: b, K: 150 });
  const p = bestZ(r), lr = r.ndp.reduce((x, q) => (!x || q.attr.exposure < x.attr.exposure ? q : x), null);
  return [b * 1000 + 'm', r.ndp.length, f1(p.attr.exposure), p.attr.time, f1(lr.attr.exposure), lr.attr.time, lr.attr.roads.join('→')];
}));

// ---------------- E1 classes
md('## E1. 품목별 위험도 차등 (유동인구 반영)');
tbl(['품목', '반경(m)', '심각도', 'NDP', 'Z최소 위험지수', 'Z최소 시간', '최소위험 NDP 위험', '최소위험 NDP 시간'], ['flammable', 'gas', 'toxic', 'oxidizer', 'corrosive'].map((c) => {
  const r = E.solve(net, { hazClass: c, dynamicPop: true, K: 150 });
  const b = bestZ(r), mr = r.ndp.reduce((x, p) => (!x || p.attr.risk < x.attr.risk ? p : x), null);
  return [E.HAZMAT[c].name, E.HAZMAT[c].buffer * 1000, E.HAZMAT[c].severity, r.ndp.length, b.attr.risk, b.attr.time, mr.attr.risk, mr.attr.time];
}));
md('### 정적(거주인구) vs 동적(거주+유동인구) 위험도');
tbl(['위험도', 'NDP', 'Z최소 경로', '평균노출', '시간'], [false, true].map((dyn) => {
  const r = E.solve(net, { dynamicPop: dyn });
  const b = bestZ(r);
  return [dyn ? '동적' : '정적', r.ndp.length, b.attr.roads.join('→'), f1(b.attr.exposure), b.attr.time];
}));

// ---------------- E2 fleet
md('## E2. 다차량 시공간 위험도 상충 (5대, 이격 5분, 벌점 15)');
const fleet = E.presetFleet(net);
const ind = E.runFleet(net, {}, fleet, { coordinated: false });
const coo = E.runFleet(net, {}, fleet, { coordinated: true });
tbl(['방식', '접촉', '혼재금지 접촉', '상충지수', '총시간', '총거리', '총위험', '총비용(원)'], [['독립 탐색', ind], ['관리센터 조정', coo]].map(([k, x]) =>
  [k, x.totals.contacts, x.totals.severeContacts, x.totals.conflictIndex, x.totals.time, x.totals.dist, x.totals.risk, x.totals.won]));
tbl(['차량', '품목', '시간(독립)', '시간(조정)', '조정 경로'], fleet.map((v, i) => [v.id, E.HAZMAT[v.cls].name,
  ind.vehicles[i].pick.attr.time, coo.vehicles[i].pick.attr.time, coo.vehicles[i].pick.attr.roads.join('→')]));
md('### X5. 이격시간 민감도');
tbl(['이격(분)', '접촉 독립', '접촉 조정', '혼재금지 독립', '혼재금지 조정', '총시간 독립', '총시간 조정'], [0, 2, 5, 10, 15].map((s) => {
  const a = E.runFleet(net, {}, fleet, { sepMin: s, coordinated: false }), b = E.runFleet(net, {}, fleet, { sepMin: s, coordinated: true });
  return [s, a.totals.contacts, b.totals.contacts, a.totals.severeContacts, b.totals.severeContacts, a.totals.time, b.totals.time];
}));

// ---------------- E3 modes
md('## E3. 유인 · 혼합(L3) · L4 자율주행 (ODD 제약)');
for (const dyn of [false, true]) {
  md(`### ${dyn ? '동적 위험도' : '정적 위험도'}`);
  tbl(['모드', '탐색경로', 'NDP', '시간', '거리', '위험지수', '비용(원)', 'ODD비율', 'Z최소 경로'], E.compareModes(net, { dynamicPop: dyn }).map(({ mode, result, best }) =>
    [mode.name, result.stats.found, result.ndp.length, best ? best.attr.time : '-', best ? f1(best.attr.dist) : '-', best ? best.attr.risk : '-', best ? best.attr.won : '-', best ? (best.attr.oddShare * 100).toFixed(0) + '%' : '-', best ? best.attr.roads.join('→') : '없음']));
}

const file = path.join(__dirname, 'results.md');
fs.writeFileSync(file, out.join('\n'), 'utf8');
console.log('saved', file);
