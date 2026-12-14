/* =====================================================================
 *  HAZMAT-TSN Engine
 *  신성일(2007) 「위험물 운송차량의 다목적 경로 및 스케줄 관리 방안」 재현 + 확장
 *
 *  - 동적 교통망 → 시간-공간 네트워크 변형(TSNP)  : buildTSN()
 *  - 5가지 시간창 (DTW, ATW, STW, WTW, OTW)       : scenario.dtw/atw/stw/wtw/otw
 *  - 유입링크기반 네트워크 확장 K경로 탐색           : kShortest()  (Azevedo et al. 1993 deletion algorithm)
 *  - 비지배경로(NDP) / 지배경로(DP) 분류            : classifyNDP() (논문 정의 1, 2)
 *  - 통행속성 Z = θ1·위험도 + θ2·통행시간 + θ3·경로변경횟수  (논문 식 (1), θ=0.3/0.4/0.3)
 *
 *  확장
 *  - E1 품목별 위험도 차등(노출반경·심각도) + 시간대별 유동인구(동적 위험도)
 *  - E2 다차량 시공간 위험도 상충(관리센터 순차 배정)
 *  - E3 자율주행 ODD(운행가능 구간·시간대) 제약, 유인/혼합/L4 비교
 *
 *  브라우저(window.HazmatEngine)와 Node(require) 양쪽에서 동작.
 * ===================================================================== */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.HazmatEngine = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  /* ------------------------------------------------------------------ utils */
  function mulberry32(a) {
    return function () {
      a |= 0; a = (a + 0x6D2B79F5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
  const pad = (n) => String(n).padStart(2, '0');
  const START_HOUR = 7; // 분석시간대 07:00 ~ 12:00
  function clock(min) {
    const m = START_HOUR * 60 + Math.round(min);
    return pad(Math.floor(m / 60)) + ':' + pad(m % 60);
  }
  const overlap = (a0, a1, b0, b1) => a0 < b1 && b0 < a1;
  const round1 = (x) => Math.round(x * 10) / 10;

  /* --------------------------------------------------------- hazmat classes */
  // 품목별 노출반경(km)·심각도 가중치 — 논문(200m)·FHWA(800m) 및 ERG 이격거리를 참고한 '가정값'
  const HAZMAT = {
    paper:     { id: 'paper',     name: '논문 기준(품목 구분 없음)', un: '-',         buffer: 0.2, severity: 1.0, color: '#ff7043' },
    flammable: { id: 'flammable', name: '인화성 액체(휘발유·경유)',   un: 'Class 3',   buffer: 0.2, severity: 1.0, color: '#ff8f00' },
    gas:       { id: 'gas',       name: '가연성 고압가스(LPG)',       un: 'Class 2.1', buffer: 0.5, severity: 1.5, color: '#fdd835' },
    toxic:     { id: 'toxic',     name: '독성가스(염소·암모니아)',     un: 'Class 2.3', buffer: 0.8, severity: 2.0, color: '#ab47bc' },
    oxidizer:  { id: 'oxidizer',  name: '산화성 물질(과산화수소)',     un: 'Class 5.1', buffer: 0.3, severity: 1.0, color: '#29b6f6' },
    corrosive: { id: 'corrosive', name: '부식성 물질(황산)',           un: 'Class 8',   buffer: 0.2, severity: 0.8, color: '#66bb6a' },
  };
  // 혼재(상충) 계수: 1.0 = 혼재금지(복합작용 위험), 0.3 = 혼재가능하나 위험 집중
  const INCOMPATIBLE = new Set(['flammable|oxidizer', 'gas|oxidizer', 'gas|toxic', 'flammable|toxic', 'oxidizer|corrosive']);
  function conflictFactor(a, b) {
    const k1 = a + '|' + b, k2 = b + '|' + a;
    return INCOMPATIBLE.has(k1) || INCOMPATIBLE.has(k2) ? 1.0 : 0.3;
  }

  /* ------------------------------------------------- operating modes (E3) */
  const MODES = {
    manned: { id: 'manned', name: '유인 운전',              riskOdd: 1.0, riskOther: 1.0, wage: 420, remote: 0,   handover: 0, oddOnly: false },
    mixed:  { id: 'mixed',  name: '혼합(L3: ODD 구간 자율)', riskOdd: 0.7, riskOther: 1.0, wage: 420, remote: 60,  handover: 2, oddOnly: false },
    auto:   { id: 'auto',   name: 'L4 자율(ODD 한정)',       riskOdd: 0.5, riskOther: 1.0, wage: 0,   remote: 120, handover: 0, oddOnly: true },
  };
  const FUEL_WON_PER_KM = 460;

  /* ------------------------------------------------------ synthetic network */
  const COLS = 12, ROWS = 11, DX = 2.4, DY = 2.2, RIVER_SHIFT = 0.8;
  const ROW_NAMES = ['독산로', '남부순환로', '봉천로', '사평로', '올림픽로', '강변북로', '원효로', '종로', '율곡로', '북부간선로', '노원로'];
  const COL_NAMES = ['양천로', '신정로', '시흥대로', '여의대방로', '동작대로', '흑석로', '반포대로', '강남대로', '언주로', '동일로', '송파대로', '천호대로'];
  const REMOVED_NODES = new Set(['0,0', '11,0', '0,10', '0,9', '11,10']);
  const BRIDGES = new Set([1, 3, 6, 9, 10]);
  const RADIAL = [
    { name: '대방로',   cells: [[2, 0], [3, 1], [4, 2], [5, 3], [6, 4]] },
    { name: '한강로',   cells: [[6, 4], [6, 5], [6, 6], [6, 7]] },
    { name: '고산자로', cells: [[6, 7], [7, 8], [8, 9], [9, 10]] },
  ];
  // E3: 자율주행 ODD 노선 (상시) / 비첨두 한정 ODD 노선
  const ODD_ALWAYS = new Set(['독산로', '시흥대로', '송파대로', '동일로', '남부순환로', '대방로', '고산자로']);
  const ODD_OFFPEAK = new Set(['강변북로', '언주로']);
  const CBD = { x: 14.4, y: 16.3, rx: 2.7, ry: 2.3, name: '도심(4대문 안)' };
  const RESIDENT = [ // x, y, sigma, peak (천인/㎢)
    [6, 2.5, 3.0, 17], [1.5, 7, 3.0, 15], [17, 5.5, 3.0, 13], [24, 4.5, 3.2, 19], [22, 22, 3.3, 23],
    [3, 20, 3.0, 15], [18, 17.5, 2.8, 17], [14.4, 16.3, 1.6, 5], [8, 14, 2.5, 12],
  ];
  const FLOATING = [
    [14.4, 16.3, 1.8, 38], [17.5, 6.5, 2.0, 30], [7.5, 12.6, 1.2, 24], [5, 4, 1.5, 12],
  ];
  const DISTRICTS = [
    { name: '금천', x: 4.0, y: -0.8 }, { name: '관악', x: 8.5, y: 2.2 }, { name: '강남', x: 17.5, y: 4.2 },
    { name: '송파', x: 23.5, y: 3.0 }, { name: '여의도', x: 7.5, y: 12.9 }, { name: '은평', x: 2.5, y: 20.5 },
    { name: '성북', x: 18.5, y: 19.0 }, { name: '노원', x: 22.5, y: 23.6 }, { name: '강서', x: 0.8, y: 5.5 },
  ];
  const riverY = (x) => 10.35 + 0.45 * Math.sin(x / 3.7);
  const RIVER_HALF = 0.5;
  const gauss = (x, y, c) => c[3] * Math.exp(-((x - c[0]) ** 2 + (y - c[1]) ** 2) / (2 * c[2] * c[2]));
  function residentField(x, y) {
    if (Math.abs(y - riverY(x)) < RIVER_HALF) return 0;
    let v = 2;
    for (const c of RESIDENT) v += gauss(x, y, c);
    return v;
  }
  function floatingField(x, y) {
    if (Math.abs(y - riverY(x)) < RIVER_HALF) return 0;
    let v = 0;
    for (const c of FLOATING) v += gauss(x, y, c);
    return v;
  }
  // 시간대별 인구 계수 (분: 0 = 07:00) — 출근에 따라 거주인구는 감소, 유동인구는 증가
  function residentShare(t) { return Math.max(0.6, 1 - 0.4 * Math.min(1, t / 180)); }
  function floatingShare(t) { return 0.25 + 0.75 * Math.min(1, t / 120); }
  function densityAt(x, y, t, dynamic) {
    return dynamic ? residentField(x, y) * residentShare(t) + floatingField(x, y) * floatingShare(t) : residentField(x, y);
  }
  const inCBD = (x, y) => ((x - CBD.x) / CBD.rx) ** 2 + ((y - CBD.y) / CBD.ry) ** 2 <= 1;

  function buildNetwork(opts = {}) {
    const seed = opts.seed ?? 20071015;
    const targetEdges = opts.targetEdges ?? 207;
    const rnd = mulberry32(seed);
    const nodes = [];
    const gridId = new Map();
    for (let r = 0; r < ROWS; r++) {
      for (let c = 0; c < COLS; c++) {
        const jx = (rnd() - 0.5) * 0.4, jy = (rnd() - 0.5) * 0.4;
        if (REMOVED_NODES.has(c + ',' + r)) continue;
        const id = nodes.length;
        nodes.push({ id, c, r, x: c * DX + jx, y: r * DY + (r >= 5 ? RIVER_SHIFT : 0) + jy });
        gridId.set(c + ',' + r, id);
      }
    }
    const gid = (c, r) => gridId.get(c + ',' + r);
    // undirected edges
    const edges = [];
    const ekey = (a, b) => (a < b ? a + '-' + b : b + '-' + a);
    const emap = new Map();
    function addEdge(a, b, road, kind, prot) {
      if (a === undefined || b === undefined) return;
      const k = ekey(a, b);
      if (emap.has(k)) { const e = emap.get(k); e.road = road; e.kind = kind; e.protected = e.protected || prot; return; }
      const e = { id: edges.length, a, b, road, kind, protected: !!prot };
      edges.push(e); emap.set(k, e);
    }
    for (let r = 0; r < ROWS; r++) for (let c = 0; c + 1 < COLS; c++)
      addEdge(gid(c, r), gid(c + 1, r), ROW_NAMES[r], 'h', ODD_ALWAYS.has(ROW_NAMES[r]));
    for (let c = 0; c < COLS; c++) for (let r = 0; r + 1 < ROWS; r++) {
      if (r === 4 && !BRIDGES.has(c)) continue;
      addEdge(gid(c, r), gid(c, r + 1), COL_NAMES[c], r === 4 ? 'bridge' : 'v', ODD_ALWAYS.has(COL_NAMES[c]) || r === 4);
    }
    for (const rd of RADIAL) for (let i = 0; i + 1 < rd.cells.length; i++) {
      const [c1, r1] = rd.cells[i], [c2, r2] = rd.cells[i + 1];
      addEdge(gid(c1, r1), gid(c2, r2), rd.name, 'radial', true);
    }
    // 무작위 링크 제거(연결성·최소차수 유지) → 서울 주간선도로망(127노드, 207링크) 규모로 조정
    const deg = new Array(nodes.length).fill(0);
    let alive = edges.map(() => true);
    for (const e of edges) { deg[e.a]++; deg[e.b]++; }
    const connected = () => {
      const adj = nodes.map(() => []);
      edges.forEach((e, i) => { if (alive[i]) { adj[e.a].push(e.b); adj[e.b].push(e.a); } });
      const seen = new Uint8Array(nodes.length); const st = [0]; seen[0] = 1; let n = 1;
      while (st.length) { const v = st.pop(); for (const w of adj[v]) if (!seen[w]) { seen[w] = 1; n++; st.push(w); } }
      return n === nodes.length;
    };
    let count = edges.length;
    const order = edges.map((e, i) => i); // Fisher–Yates (엔진 간 결정적)
    for (let i = order.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [order[i], order[j]] = [order[j], order[i]]; }
    for (const i of order) {
      if (count <= targetEdges) break;
      const e = edges[i];
      if (e.protected || e.kind === 'bridge') continue;
      if (deg[e.a] <= 2 || deg[e.b] <= 2) continue;
      alive[i] = false;
      if (!connected()) { alive[i] = true; continue; }
      deg[e.a]--; deg[e.b]--; count--;
    }
    const uedges = edges.filter((e, i) => alive[i]).map((e, i) => ({ ...e, id: i }));
    // directed links
    const links = [];
    const out = nodes.map(() => []);
    const inl = nodes.map(() => []);
    for (const e of uedges) {
      const A = nodes[e.a], B = nodes[e.b];
      const len = Math.hypot(A.x - B.x, A.y - B.y);
      const mx = (A.x + B.x) / 2, my = (A.y + B.y) / 2;
      const zone = inCBD(A.x, A.y) || inCBD(B.x, B.y) || inCBD(mx, my);
      const odd = ODD_ALWAYS.has(e.road) ? 'always' : ODD_OFFPEAK.has(e.road) ? 'offpeak' : null;
      const dense = zone || Math.hypot(mx - 17.5, my - 6.5) < 3; // 혼잡 지역(도심·강남)
      for (const [f, t] of [[e.a, e.b], [e.b, e.a]]) {
        const id = links.length;
        links.push({ id, from: f, to: t, edge: e.id, road: e.road, kind: e.kind, len, zone, odd, dense, rev: -1 });
        out[f].push(id); inl[t].push(id);
      }
      links[links.length - 1].rev = links.length - 2;
      links[links.length - 2].rev = links.length - 1;
    }
    const net = {
      nodes, edges: uedges, links, out, inl, gid,
      origin: gid(2, 0), dest: gid(9, 10),
      waitNodes: [gid(5, 3), gid(8, 3), gid(3, 6), gid(10, 6)].filter((v) => v !== undefined),
      cbd: CBD, districts: DISTRICTS, riverY, riverHalf: RIVER_HALF,
      bounds: { x0: -1.5, x1: COLS * DX - DX + 1.5, y0: -1.5, y1: (ROWS - 1) * DY + RIVER_SHIFT + 1.5 },
      _expCache: new Map(),
    };
    return net;
  }

  /* ------------------------------------------------ link exposure (risk) */
  // 링크 중심 반경 b(km) 버퍼 내 평균 인구밀도 = 논문의 '200m 버퍼 평균인구밀도' 정의
  function linkExposureTable(net, buffer) {
    const key = buffer.toFixed(3);
    if (net._expCache.has(key)) return net._expCache.get(key);
    const L = net.links.length;
    const R = new Float64Array(L), F = new Float64Array(L);
    const lat = 5;
    for (const e of net.edges) {
      const A = net.nodes[e.a], B = net.nodes[e.b];
      const len = Math.hypot(A.x - B.x, A.y - B.y);
      const ux = (B.x - A.x) / len, uy = (B.y - A.y) / len; // unit dir
      const nx = -uy, ny = ux;
      const ns = Math.max(6, Math.ceil(len / 0.15));
      let sr = 0, sf = 0, n = 0;
      for (let i = 0; i <= ns; i++) {
        const s = i / ns;
        const px = A.x + (B.x - A.x) * s, py = A.y + (B.y - A.y) * s;
        for (let j = 0; j < lat; j++) {
          const u = -buffer + (2 * buffer * j) / (lat - 1);
          const qx = px + nx * u, qy = py + ny * u;
          sr += residentField(qx, qy); sf += floatingField(qx, qy); n++;
        }
      }
      for (const l of net.links) if (l.edge === e.id) { R[l.id] = sr / n; F[l.id] = sf / n; }
    }
    const tab = { R, F };
    net._expCache.set(key, tab);
    return tab;
  }

  /* --------------------------------------------------------- scenario */
  function defaultScenario(net) {
    return {
      origin: net.origin, dest: net.dest,
      T: 300,                     // 분석시간대 07:00~12:00 (1분 단위)
      speed: 30,                  // km/h (= 500 m/분)
      weights: [0.3, 0.4, 0.3],   // θ1 위험도, θ2 통행시간, θ3 경로변경횟수
      K: 300,
      dtw: [0, 0],                // 출발시간시간창 (07:00 정각 출발)
      atw: [0, 300],              // 도착시간시간창
      otw: 300,                   // 운행시간시간창(최대 통행시간)
      stw: { enabled: false, window: [30, 120] },          // 서비스시간창: 도심 07:30~09:00 통행규제
      wtw: { enabled: false, nodes: net.waitNodes.slice(), window: [0, 300], costPerMin: 0.1 },
      hazClass: 'paper', bufferOverride: null,
      dynamicPop: false, congestion: false,
      mode: 'manned', oddPeak: [30, 150],                 // L4 ODD: 비첨두 노선은 07:30~09:30 제외
      conflict: null,             // { occupancy, penalty, sepMin, hard, cls }
      objectives: ['exposure', 'time', 'changes'],
      allowUturn: false,
    };
  }
  function normalizeScenario(net, sc) {
    const d = defaultScenario(net);
    const s = Object.assign({}, d, sc || {});
    s.stw = Object.assign({}, d.stw, (sc && sc.stw) || {});
    s.wtw = Object.assign({}, d.wtw, (sc && sc.wtw) || {});
    const hz = HAZMAT[s.hazClass] || HAZMAT.paper;
    s.buffer = s.bufferOverride != null ? s.bufferOverride : hz.buffer;
    s.severity = hz.severity;
    s.modeDef = MODES[s.mode] || MODES.manned;
    s.oddExtra = s.oddExtra instanceof Set ? s.oddExtra : new Set(s.oddExtra || []);
    s.exp = linkExposureTable(net, s.buffer);
    return s;
  }
  function linkExposure(sc, lid, t) {
    return sc.dynamicPop ? sc.exp.R[lid] * residentShare(t) + sc.exp.F[lid] * floatingShare(t) : sc.exp.R[lid];
  }
  function oddAllowed(sc, link, t0, t1) {
    if (sc.oddExtra && sc.oddExtra.has(link.road)) return true; // 정책적 ODD 확대 노선
    if (!link.odd) return false;
    if (link.odd === 'always') return true;
    return !overlap(t0, t1, sc.oddPeak[0], sc.oddPeak[1]);
  }
  function modeRiskFactor(sc, link, t0, t1) {
    const m = sc.modeDef;
    return oddAllowed(sc, link, t0, t1) ? m.riskOdd : m.riskOther;
  }
  function travelTime(net, sc, link, t) {
    let v = sc.speed;
    if (sc.congestion && link.dense && t >= 30 && t < 150) v *= 0.7; // 첨두시 혼잡
    return Math.max(1, Math.round((link.len / v) * 60));
  }
  function closedLink(sc, link, t0, t1) {
    if (!sc.closures) return false;
    for (const c of sc.closures) if (c.edge === link.edge && overlap(t0, t1, c.t0, c.t1)) return true;
    return false;
  }
  function regulated(sc, link, t0, t1) {
    return sc.stw.enabled && link.zone && overlap(t0, t1, sc.stw.window[0], sc.stw.window[1]);
  }

  // 정적 하한 시간(목적지까지 최소 분) — TSN 가지치기용
  function lowerBoundTimes(net, sc) {
    const n = net.nodes.length;
    const d = new Float64Array(n).fill(Infinity);
    d[sc.dest] = 0;
    const done = new Uint8Array(n);
    for (;;) {
      let v = -1, best = Infinity;
      for (let i = 0; i < n; i++) if (!done[i] && d[i] < best) { best = d[i]; v = i; }
      if (v < 0) break;
      done[v] = 1;
      for (const lid of net.inl[v]) {
        const l = net.links[lid];
        const tt = Math.max(1, Math.round((l.len / sc.speed) * 60));
        if (d[v] + tt < d[l.from]) d[l.from] = d[v] + tt;
      }
    }
    return d;
  }
  function shortestDistance(net, o, dst) {
    const n = net.nodes.length;
    const d = new Float64Array(n).fill(Infinity); d[o] = 0;
    const done = new Uint8Array(n);
    for (;;) {
      let v = -1, best = Infinity;
      for (let i = 0; i < n; i++) if (!done[i] && d[i] < best) { best = d[i]; v = i; }
      if (v < 0 || v === dst) break;
      done[v] = 1;
      for (const lid of net.out[v]) { const l = net.links[lid]; if (d[v] + l.len < d[l.to]) d[l.to] = d[v] + l.len; }
    }
    return d[dst];
  }

  /* ------------------------------------------- conflict occupancy (E2) */
  function makeOccupancy() { return { byEdge: new Map(), byNode: new Map(), list: [] }; }
  function occupyRoute(occ, net, route, vid, cls) {
    for (const m of route.moves) {
      const e = net.links[m.link].edge;
      if (!occ.byEdge.has(e)) occ.byEdge.set(e, []);
      occ.byEdge.get(e).push({ vid, cls, t0: m.t0, t1: m.t1 });
    }
    for (const v of route.visits) {
      if (!occ.byNode.has(v.node)) occ.byNode.set(v.node, []);
      occ.byNode.get(v.node).push({ vid, cls, t0: v.t0, t1: v.t1 });
    }
    occ.list.push({ vid, cls });
  }
  function conflictCost(sc, link, t0, t1) {
    const cf = sc.conflict;
    if (!cf || !cf.occupancy) return 0;
    let pen = 0;
    const lst = cf.occupancy.byEdge.get(link.edge);
    if (lst) for (const o of lst) if (overlap(t0 - cf.sepMin, t1 + cf.sepMin, o.t0, o.t1)) pen += conflictFactor(cf.cls, o.cls);
    const nl = cf.occupancy.byNode.get(link.to);
    if (nl) for (const o of nl) if (overlap(t1 - cf.sepMin, t1 + cf.sepMin, o.t0, o.t1 + 0.001)) pen += 0.5 * conflictFactor(cf.cls, o.cls);
    return pen;
  }

  /* ------------------------------------- Time-Space Network transformation */
  // 상태(TSN 노드) = (유입링크 a, 시각 t). 유입링크가 노드를 결정하므로 경로변경(도로명 변경)을
  // 링크 간 회전비용으로 표현할 수 있다 → 논문의 '유입링크기반' 탐색과 동일한 구조.
  function buildTSN(net, sc) {
    const T = sc.T, NL = net.links.length;
    const [w1, w2, w3] = sc.weights;
    const lb = lowerBoundTimes(net, sc);
    const Lref = Math.max(1, shortestDistance(net, sc.origin, sc.dest));
    const sNode = [-1], sTime = [-1], sIn = [-2];
    const map = new Map();
    const buckets = Array.from({ length: T + 2 }, () => []);
    const aFrom = [], aTo = [], aCost = [], aKind = [], aLink = [];
    const KIND_SRC = 0, KIND_MOVE = 1, KIND_WAIT = 2, KIND_SNK = 3;
    function state(node, t, inLink) {
      const k = t * (NL + 1) + (inLink + 1);
      let id = map.get(k);
      if (id === undefined) {
        id = sNode.length; sNode.push(node); sTime.push(t); sIn.push(inLink);
        map.set(k, id); buckets[t].push(id);
      }
      return id;
    }
    function arc(f, t, c, kind, link) { aFrom.push(f); aTo.push(t); aCost.push(c); aKind.push(kind); aLink.push(link); }
    const dtw0 = Math.max(0, sc.dtw[0]), dtw1 = Math.min(T, sc.dtw[1]);
    const atw0 = sc.atw[0], atw1 = Math.min(T, sc.atw[1]);
    const waitSet = new Set(sc.wtw.enabled ? sc.wtw.nodes : []);
    for (let t = dtw0; t <= dtw1; t++) arc(0, state(sc.origin, t, sc.startLink != null ? sc.startLink : -1), 0, KIND_SRC, -1);
    const sinkArcs = [];
    let pruned = 0;
    for (let t = 0; t <= T; t++) {
      const bucket = buckets[t];
      for (let bi = 0; bi < bucket.length; bi++) {
        const s = bucket[bi];
        const i = sNode[s], inLink = sIn[s];
        if (i === sc.dest) {
          if (t >= atw0 && t <= atw1) sinkArcs.push(s);
          if (!waitSet.has(i)) continue; // 도착지에서는 더 진행하지 않음
        }
        if (i !== sc.dest) for (const lid of net.out[i]) {
          const l = net.links[lid];
          if (!sc.allowUturn && inLink >= 0 && net.links[inLink].rev === lid) continue;
          let tt = travelTime(net, sc, l, t);
          const md = sc.modeDef;
          if (md.handover && inLink >= 0) {
            const a = !!oddAllowed(sc, net.links[inLink], t - 1, t), b = !!oddAllowed(sc, l, t, t + tt);
            if (a !== b) tt += md.handover; // 운전 제어권 전환
          }
          const t2 = t + tt;
          if (t2 > T) continue;
          if (t2 + lb[l.to] > atw1 || t2 + lb[l.to] - dtw1 > sc.otw) { pruned++; continue; }
          if (regulated(sc, l, t, t2)) continue;
          if (closedLink(sc, l, t, t2)) continue;                    // 사고·통제 링크                       // STW
          if (md.oddOnly && !oddAllowed(sc, l, t, t2)) continue;       // ODD
          const cpen = conflictCost(sc, l, t, t2);
          if (cpen > 0 && sc.conflict.hard) continue;
          const tm = (t + t2) / 2;
          const risk = sc.severity * modeRiskFactor(sc, l, t, t2) * linkExposure(sc, lid, tm);
          const change = inLink >= 0 && net.links[inLink].road !== l.road ? 1 : 0;
          const cost = w1 * risk * l.len / Lref + w2 * tt + w3 * change + (sc.conflict ? sc.conflict.penalty * cpen : 0);
          arc(s, state(l.to, t2, lid), cost, KIND_MOVE, lid);
        }
        // WTW: 허가 지점 대기 (선형 대기비용)
        if (waitSet.has(i) && t + 1 <= T && t >= sc.wtw.window[0] && t + 1 <= sc.wtw.window[1]) {
          const inZone = sc.stw.enabled && inCBD(net.nodes[i].x, net.nodes[i].y) && overlap(t, t + 1, sc.stw.window[0], sc.stw.window[1]);
          if (!inZone) arc(s, state(i, t + 1, inLink), w2 * 1 + sc.wtw.costPerMin, KIND_WAIT, -1);
        }
      }
    }
    const S = sNode.length;
    sNode.push(-2); sTime.push(T + 1); sIn.push(-2);
    for (const s of sinkArcs) arc(s, S, 0, KIND_SNK, -1);
    const N = S + 1;
    // topological order (시간 오름차순)
    const order = new Int32Array(N);
    { let k = 0; order[k++] = 0; for (let t = 0; t <= T; t++) for (const s of buckets[t]) order[k++] = s; order[k++] = S; }
    return { N, S, sNode, sTime, sIn, aFrom, aTo, aCost, aKind, aLink, order, Lref, pruned,
      nStates: N - 2, nArcs: aFrom.length };
  }

  /* ------------------------------------------------ K shortest paths */
  // Azevedo et al.(1993) / Martins 계열 '유입링크기반 네트워크 확장(deletion)' 알고리즘.
  // k번째 경로 p_k 를 찾은 뒤, p_k 상에서 유입링크가 2개 이상인 첫 노드부터 마지막까지
  // 노드 사본(x')을 만들고 p_k 의 유입링크를 제외한 모든 유입링크를 복사한다.
  // 새 종점(t')까지의 최단경로 = 원 네트워크의 (k+1)번째 최단경로.
  function kShortest(g, K, accept, maxIter) {
    const pFrom = [], pCost = [], pKind = [], pLink = [];
    const inStart = [], inLen = [];
    const N = g.N;
    // CSR by head
    const cnt = new Int32Array(N);
    for (let a = 0; a < g.aTo.length; a++) cnt[g.aTo[a]]++;
    let acc = 0;
    for (let v = 0; v < N; v++) { inStart[v] = acc; inLen[v] = cnt[v]; acc += cnt[v]; }
    pFrom.length = pCost.length = pKind.length = pLink.length = acc;
    const fill = new Int32Array(N);
    for (let a = 0; a < g.aTo.length; a++) {
      const v = g.aTo[a], q = inStart[v] + fill[v]++;
      pFrom[q] = g.aFrom[a]; pCost[q] = g.aCost[a]; pKind[q] = g.aKind[a]; pLink[q] = g.aLink[a];
    }
    const pi = new Array(N).fill(Infinity), pred = new Array(N).fill(-1), orig = new Array(N);
    for (let v = 0; v < N; v++) orig[v] = v;
    pi[0] = 0;
    for (let oi = 1; oi < N; oi++) {
      const v = g.order[oi];
      let best = Infinity, bq = -1;
      for (let q = inStart[v], e = q + inLen[v]; q < e; q++) {
        const c = pi[pFrom[q]] + pCost[q];
        if (c < best) { best = c; bq = q; }
      }
      pi[v] = best; pred[v] = bq;
    }
    const results = [];
    let term = g.S, iter = 0, copies = 0;
    while (results.length < K && iter < maxIter) {
      if (!(pi[term] < Infinity)) break;
      iter++;
      // trace path
      const pathN = [term], pathA = [];
      let v = term;
      while (v !== 0) { const q = pred[v]; pathA.push(q); v = pFrom[q]; pathN.push(v); }
      pathN.reverse(); pathA.reverse(); // pathA[j-1] = arc into pathN[j]
      const origStates = pathN.map((x) => orig[x]);
      const accepted = accept(origStates, pi[term], iter);
      if (accepted) results.push(accepted);
      // network deletion (유입링크기반 확장)
      const m = pathN.length - 1;
      let i = 1;
      while (i <= m && inLen[pathN[i]] <= 1) i++;
      if (i > m) break;
      let prevCopy = -1;
      for (let j = i; j <= m; j++) {
        const x = pathN[j], qPath = pathA[j - 1];
        const c = pi.length;
        orig[c] = orig[x];
        const st = pFrom.length;
        let best = Infinity, bq = -1, n = 0;
        for (let q = inStart[x], e = q + inLen[x]; q < e; q++) {
          if (q === qPath) continue;
          const f = pFrom[q], cost = pCost[q];
          pFrom.push(f); pCost.push(cost); pKind.push(pKind[q]); pLink.push(pLink[q]); n++;
          const val = pi[f] + cost;
          if (val < best) { best = val; bq = st + n - 1; }
        }
        if (j > i) {
          pFrom.push(prevCopy); pCost.push(pCost[qPath]); pKind.push(pKind[qPath]); pLink.push(pLink[qPath]); n++;
          const val = pi[prevCopy] + pCost[qPath];
          if (val < best) { best = val; bq = st + n - 1; }
        }
        inStart[c] = st; inLen[c] = n; pi[c] = best; pred[c] = bq;
        prevCopy = c; copies++;
      }
      term = prevCopy;
    }
    return { results, iter, copies, poolSize: pFrom.length };
  }

  /* ---------------------------------------------- path decode / evaluate */
  function decodeRoute(g, states) {
    const st = states.slice(1, -1); // drop R and S
    const moves = [], visits = [];
    let waits = 0;
    const seen = new Set();
    let curNode = g.sNode[st[0]], arriveT = g.sTime[st[0]];
    seen.add(curNode);
    let loop = false;
    for (let k = 1; k < st.length; k++) {
      const a = st[k - 1], b = st[k];
      if (g.sNode[a] === g.sNode[b]) { waits += g.sTime[b] - g.sTime[a]; continue; }
      visits.push({ node: curNode, t0: arriveT, t1: g.sTime[a] });
      moves.push({ link: g.sIn[b], from: g.sNode[a], to: g.sNode[b], t0: g.sTime[a], t1: g.sTime[b] });
      curNode = g.sNode[b]; arriveT = g.sTime[b];
      if (seen.has(curNode)) loop = true;
      seen.add(curNode);
    }
    visits.push({ node: curNode, t0: arriveT, t1: arriveT });
    return { dep: g.sTime[st[0]], arr: g.sTime[st[st.length - 1]], moves, visits, waits, loop };
  }

  function evaluateRoute(net, sc, route) {
    let len = 0, expLen = 0, risk = 0, changes = 0, zone = false, oddKm = 0;
    const roads = [];
    for (let k = 0; k < route.moves.length; k++) {
      const m = route.moves[k], l = net.links[m.link];
      const e = linkExposure(sc, m.link, (m.t0 + m.t1) / 2);
      len += l.len; expLen += e * l.len;
      const mf = modeRiskFactor(sc, l, m.t0, m.t1);
      risk += sc.severity * mf * e * l.len;
      if (oddAllowed(sc, l, m.t0, m.t1)) oddKm += l.len;
      if (k > 0 && net.links[route.moves[k - 1].link].road !== l.road) changes++;
      if (!roads.length || roads[roads.length - 1] !== l.road) roads.push(l.road);
      if (l.zone) zone = true;
    }
    const time = route.arr - route.dep;
    const exposure = len > 0 ? expLen / len : 0;
    const [w1, w2, w3] = sc.weights;
    const md = sc.modeDef;
    const won = (md.wage + md.remote) * time + FUEL_WON_PER_KM * len;
    return {
      exposure: round1(exposure),            // 평균 노출인구밀도 (천인/㎢)  — 논문 표2의 '평균 노출인구'
      exposureRaw: exposure,
      risk: Math.round(risk),                // 품목·운행모드 반영 위험지수 Σ(심각도·모드계수·노출·거리)
      time, dist: Math.round(len * 10) / 10, changes, waits: route.waits,
      Z: w1 * exposure + w2 * time + w3 * changes, // 논문 식(1) 통행속성
      won: Math.round(won), zone, oddShare: len > 0 ? oddKm / len : 0, roads,
    };
  }

  /* ------------------------------------------------- NDP classification */
  // 논문 정의 1·2: 모든 속성에서 ≤ 이고 하나 이상에서 < 이면 지배.  (동일 속성 벡터는 서로 지배하지 않음)
  function dominates(a, b, keys) {
    let strict = false;
    for (const k of keys) { if (a[k] > b[k] + 1e-9) return false; if (a[k] < b[k] - 1e-9) strict = true; }
    return strict;
  }
  function classifyNDP(items, keys) {
    for (const p of items) {
      p.ndp = true;
      for (const q of items) if (q !== p && dominates(q.attr || q, p.attr || p, keys)) { p.ndp = false; break; }
    }
    return items.filter((p) => p.ndp);
  }

  /* ---------------------------------------------------------------- solve */
  function solve(net, scIn) {
    const sc = normalizeScenario(net, scIn);
    const t0 = now();
    const g = buildTSN(net, sc);
    const t1 = now();
    const ks = kShortest(g, sc.K, (states, cost, iter) => {
      const route = decodeRoute(g, states);
      if (route.loop) return null;                       // 링크비루프 경로만 (논문: 비루프 최적경로탐색)
      if (route.arr - route.dep > sc.otw) return null;   // OTW
      return { route, cost, iter };
    }, sc.K * 8);
    const t2 = now();
    const paths = ks.results.map((r, idx) => {
      const attr = evaluateRoute(net, sc, r.route);
      return { k: idx + 1, cost: r.cost, route: r.route, attr };
    });
    classifyNDP(paths, sc.objectives);
    const ndp = paths.filter((p) => p.ndp);
    return {
      scenario: sc, paths, ndp,
      stats: {
        tsnStates: g.nStates, tsnArcs: g.nArcs, pruned: g.pruned, Lref: g.Lref,
        iterations: ks.iter, copies: ks.copies, poolArcs: ks.poolSize,
        found: paths.length, ndpCount: ndp.length,
        msBuild: Math.round(t1 - t0), msSearch: Math.round(t2 - t1),
      },
    };
  }
  function bestBy(paths, key) { return paths.reduce((b, p) => (!b || p.attr[key] < b.attr[key] ? p : b), null); }

  /* ------------------------------------------------- E2: fleet routing */
  function evaluateContacts(net, vehicles, routes, sepMin) {
    const contacts = [];
    for (let i = 0; i < routes.length; i++) for (let j = i + 1; j < routes.length; j++) {
      const A = routes[i], B = routes[j];
      if (!A || !B) continue;
      const f = conflictFactor(vehicles[i].cls, vehicles[j].cls);
      for (const ma of A.moves) for (const mb of B.moves) {
        if (net.links[ma.link].edge !== net.links[mb.link].edge) continue;
        if (overlap(ma.t0 - sepMin, ma.t1 + sepMin, mb.t0, mb.t1))
          contacts.push({ i, j, edge: net.links[ma.link].edge, t: Math.max(ma.t0, mb.t0), factor: f, type: 'link' });
      }
      for (const va of A.visits) for (const vb of B.visits) {
        if (va.node !== vb.node) continue;
        if (overlap(va.t0 - sepMin, va.t1 + sepMin + 0.001, vb.t0, vb.t1 + 0.001))
          contacts.push({ i, j, node: va.node, t: Math.max(va.t0, vb.t0), factor: f, type: 'node' });
      }
    }
    return contacts;
  }
  function presetFleet(net) {
    const g = net.gid;
    return [
      { id: 'V1', name: '휘발유 탱크로리', cls: 'flammable', o: g(2, 0), d: g(9, 10), dep: 0 },
      { id: 'V2', name: 'LPG 벌크로리',   cls: 'gas',       o: g(1, 1), d: g(10, 9), dep: 2 },
      { id: 'V3', name: '염소 운반차',     cls: 'toxic',     o: g(3, 0), d: g(8, 10), dep: 0 },
      { id: 'V4', name: '과산화수소 운반', cls: 'oxidizer',  o: g(2, 2), d: g(9, 9),  dep: 4 },
      { id: 'V5', name: '황산 운반차',     cls: 'corrosive', o: g(4, 0), d: g(7, 10), dep: 1 },
    ];
  }
  // coordinated=false : 각 차량 독립 탐색(현행: 운송업자 개별 경로)
  // coordinated=true  : 관리센터가 신고 순서대로 기배정 차량의 시공간 점유를 반영해 탐색(위험도 상충 회피)
  function runFleet(net, base, fleet, opts = {}) {
    const coordinated = !!opts.coordinated;
    const sepMin = opts.sepMin ?? 5, penalty = opts.penalty ?? 15, K = opts.K ?? 60;
    const occ = makeOccupancy();
    const out = [];
    for (const v of fleet) {
      const sc = Object.assign({}, base, {
        origin: v.o, dest: v.d, dtw: [v.dep, v.dep], hazClass: v.cls, K, mode: v.mode || base.mode || 'manned',
        conflict: coordinated ? { occupancy: occ, penalty, sepMin, hard: !!opts.hard, cls: v.cls } : null,
      });
      const res = solve(net, sc);
      // 운송업자 선택 규칙: 제시된 NDP 중 통행속성 Z 최소
      const pick = res.ndp.length ? res.ndp.reduce((b, p) => (p.attr.Z < b.attr.Z ? p : b)) : null;
      if (pick) occupyRoute(occ, net, pick.route, v.id, v.cls);
      out.push({ vehicle: v, result: res, pick });
    }
    const routes = out.map((o) => (o.pick ? o.pick.route : null));
    const contacts = evaluateContacts(net, fleet, routes, sepMin);
    const sum = (f) => out.reduce((s, o) => s + (o.pick ? f(o.pick.attr) : 0), 0);
    return {
      coordinated, vehicles: out, contacts, occupancy: occ,
      totals: {
        contacts: contacts.length,
        severeContacts: contacts.filter((c) => c.factor >= 1).length,
        conflictIndex: Math.round(contacts.reduce((s, c) => s + c.factor, 0) * 10) / 10,
        time: sum((a) => a.time), risk: sum((a) => a.risk), dist: Math.round(sum((a) => a.dist) * 10) / 10,
        won: sum((a) => a.won), feasible: out.filter((o) => o.pick).length,
      },
    };
  }

  /* -------------------------------------------- E3: mode comparison */
  function compareModes(net, base) {
    return Object.keys(MODES).map((m) => {
      const res = solve(net, Object.assign({}, base, { mode: m }));
      const best = res.ndp.length ? res.ndp.reduce((b, p) => (p.attr.Z < b.attr.Z ? p : b)) : null;
      return { mode: MODES[m], result: res, best };
    });
  }

  /* ---------------------------------------------------------- self tests */
  function selfTest() {
    const log = [];
    const ok = (name, pass, detail) => log.push({ name, pass: !!pass, detail: detail || '' });
    // T1 논문 <그림 6>: 5개 경로 [5,6],[6,6],[6,7],[7,6],[6,5] → NDP = 1번, 5번
    {
      const P = [[5, 6], [6, 6], [6, 7], [7, 6], [6, 5]].map((v, i) => ({ id: i + 1, c: v[0], r: v[1] }));
      const nd = classifyNDP(P, ['c', 'r']).map((p) => p.id);
      ok('논문 그림6 비지배경로 판별', nd.join(',') === '1,5', 'NDP = 경로 ' + nd.join(', ') + ' (논문: 1번·5번)');
    }
    // T2 논문 식(1) 통행속성 Z 재계산 (표2 일부 행)
    {
      const rows = [[48.3, 54.2, 73.4, 9], [48.8, 49.3, 77.5, 10], [50.9, 34.6, 92.4, 12], [52.0, 67.2, 73.6, 8], [54.6, 47.6, 92.6, 11]];
      const errs = rows.map((r) => Math.abs(0.3 * r[1] + 0.4 * r[2] + 0.3 * r[3] - r[0]));
      ok('논문 식(1) Z=0.3·위험+0.4·시간+0.3·변경 검증', Math.max(...errs) < 0.06, '표2 5개 행 최대오차 ' + Math.max(...errs).toFixed(3));
      // 표2의 지배관계 점검: k=7 (55.6, 73.4, 11) 은 k=1 (54.2, 73.4, 9) 에 지배됨
      const k1 = { e: 54.2, t: 73.4, c: 9 }, k7 = { e: 55.6, t: 73.4, c: 11 };
      ok('논문 표2 지배관계 점검(참고)', true, dominates(k1, k7, ['e', 't', 'c'])
        ? 'k=7(55.6/73.4/11)은 k=1(54.2/73.4/9)에 지배됨 → 논문 표2의 NDP 판정에 불일치 존재' : '불일치 없음');
    }
    // T3 K경로 알고리즘 vs 전수열거 (무작위 DAG 30개)
    {
      const rnd = mulberry32(7);
      let allPass = true, checked = 0;
      for (let trial = 0; trial < 30; trial++) {
        const layers = 5 + Math.floor(rnd() * 3), width = 2 + Math.floor(rnd() * 3);
        const aFrom = [], aTo = [], aCost = [], aKind = [], aLink = [];
        const ids = [[0]]; let n = 1;
        for (let l = 0; l < layers; l++) { const L = []; for (let w = 0; w < width; w++) L.push(n++); ids.push(L); }
        const S = n++; ids.push([S]);
        for (let l = 0; l + 1 < ids.length; l++) for (const a of ids[l]) for (const b of ids[l + 1])
          if (rnd() < 0.7 || l === 0 || l + 2 === ids.length) { aFrom.push(a); aTo.push(b); aCost.push(Math.round(rnd() * 9) + 1); aKind.push(1); aLink.push(-1); }
        // skip-layer arcs
        for (let l = 0; l + 2 < ids.length; l++) for (const a of ids[l]) if (rnd() < 0.3) {
          const b = ids[l + 2][Math.floor(rnd() * ids[l + 2].length)];
          aFrom.push(a); aTo.push(b); aCost.push(Math.round(rnd() * 15) + 2); aKind.push(1); aLink.push(-1);
        }
        const order = Int32Array.from(ids.flat());
        const g = { N: n, S, aFrom, aTo, aCost, aKind, aLink, order };
        // brute force
        const adj = Array.from({ length: n }, () => []);
        aFrom.forEach((f, i) => adj[f].push(i));
        const all = [];
        (function dfs(v, c) { if (v === S) { all.push(c); return; } for (const a of adj[v]) dfs(aTo[a], c + aCost[a]); })(0, 0);
        all.sort((a, b) => a - b);
        const K = Math.min(all.length, 25);
        const ks = kShortest(g, K, (st, cost) => cost, 1e6).results;
        const pass = ks.length === K && ks.every((c, i) => Math.abs(c - all[i]) < 1e-9);
        if (!pass) allPass = false;
        checked += K;
      }
      ok('K경로(유입링크기반 확장) vs 전수열거', allPass, '무작위 DAG 30개, 순위 ' + checked + '개 비용 일치');
    }
    // T4 시간창 제약 위반 검사 (실 네트워크)
    {
      const net = buildNetwork();
      const sc = { K: 80, dtw: [5, 15], atw: [0, 200], otw: 140, stw: { enabled: true, window: [30, 120] },
        wtw: { enabled: true, window: [0, 300] } };
      const res = solve(net, sc);
      const s = res.scenario;
      let v = 0;
      for (const p of res.paths) {
        const r = p.route;
        if (r.dep < 5 || r.dep > 15) v++;
        if (r.arr > 200) v++;
        if (r.arr - r.dep > 140) v++;
        for (const m of r.moves) if (regulated(s, net.links[m.link], m.t0, m.t1)) v++;
        if (r.loop) v++;
      }
      ok('5가지 시간창(DTW·ATW·STW·WTW·OTW) 제약 위반', v === 0 && res.paths.length > 0, res.paths.length + '개 경로 검사, 위반 ' + v + '건');
      // 비용 비감소(순위) 확인
      let mono = true;
      for (let i = 1; i < res.paths.length; i++) if (res.paths[i].cost < res.paths[i - 1].cost - 1e-9) mono = false;
      ok('탐색 순위의 비용 비감소성', mono, 'k번째 경로 비용이 단조 증가');
    }
    return log;
  }

  /* =====================================================================
   *  E4. 자율주행 위험물 화물차 통합운송관리센터 (본 논문 아이디어)
   *   ① 실시간 사고 대응(동적 재탐색·MRM)  ② ODD 확대 정책 평가
   *   ③ 혼합 차량단 통합 배정            ④ 이해관계자별 가중치
   * ===================================================================== */
  const minZ = (arr) => arr.reduce((b, p) => (!b || p.attr.Z < b.attr.Z ? p : b), null);
  function presetMixedFleet(net) {
    return presetFleet(net).map((v) => Object.assign({}, v, { mode: v.id === 'V2' || v.id === 'V4' ? 'auto' : 'manned' }));
  }
  const INCIDENTS = [
    { id: 'hangang', name: '한강로 교량 사고(도심 관통축)', cells: [[6, 4], [6, 5]] },
    { id: 'daebang', name: '대방로 다중추돌(남서 방사축)', cells: [[5, 3], [6, 4]] },
    { id: 'dongil',  name: '동일로 교량 통제(ODD 상시노선)', cells: [[9, 4], [9, 5]] },
  ];
  function incidentEdge(net, id) {
    const inc = INCIDENTS.find((x) => x.id === id) || INCIDENTS[0];
    const a = net.gid(...inc.cells[0]), b = net.gid(...inc.cells[1]);
    const e = net.edges.find((x) => (x.a === a && x.b === b) || (x.a === b && x.b === a));
    return { inc, edge: e ? e.id : -1 };
  }
  function rebuildRoute(dep, moves) {
    if (!moves.length) return { dep, arr: dep, moves, visits: [], waits: 0, loop: false };
    const visits = [];
    let waits = 0, t = dep, arriveT = dep;
    for (const m of moves) {
      if (m.t0 > t) waits += m.t0 - t;
      visits.push({ node: m.from, t0: arriveT, t1: m.t0 });
      arriveT = m.t1; t = m.t1;
    }
    visits.push({ node: moves[moves.length - 1].to, t0: arriveT, t1: arriveT });
    return { dep, arr: t, moves, visits, waits, loop: false };
  }
  function routePos(net, route, t) {
    if (!route.moves.length || t < route.dep || t > route.arr) return null;
    for (const m of route.moves) {
      if (t < m.t0) { const n = net.nodes[m.from]; return { x: n.x, y: n.y }; }
      if (t <= m.t1) {
        const a = net.nodes[m.from], b = net.nodes[m.to], s = (t - m.t0) / Math.max(1e-6, m.t1 - m.t0);
        return { x: a.x + (b.x - a.x) * s, y: a.y + (b.y - a.y) * s };
      }
    }
    const n = net.nodes[route.moves[route.moves.length - 1].to];
    return { x: n.x, y: n.y };
  }
  function shiftMoves(moves, d) { return moves.map((m) => Object.assign({}, m, { t0: m.t0 + d, t1: m.t1 + d })); }
  // 현재 상태(node, t, 유입링크)에서 남은 경로를 시간-공간 네트워크로 재탐색
  function planFrom(net, vsc, node, t, inLink, extra) {
    if (node === vsc.dest) return [];
    const sc = Object.assign({}, vsc, { origin: node, dtw: [t, t], startLink: inLink, K: 15, atw: [0, 300], otw: 300, conflict: null }, extra || {});
    const res = solve(net, sc);
    const best = minZ(res.ndp.length ? res.ndp : res.paths);
    return best ? best.route.moves : null;
  }
  const usesClosed = (net, m, c) => net.links[m.link].edge === c.edge && overlap(m.t0, m.t1, c.t0, c.t1);

  // 현행(개별 인지): 운전자/차량이 통제 지점에 도착해서야 인지 → 유인은 현장 우회, L4는 MRM 정차 후 개통 대기
  function respondIndividual(net, vsc, plan, c, queueMin = 10) {
    const moves = plan.moves, idx = moves.findIndex((m) => usesClosed(net, m, c));
    if (idx < 0) return { route: plan, event: '영향 없음', mrm: false };
    const m = moves[idx];
    if (m.t0 < c.t0) { // 사고 순간 해당 링크 위 → 고립
      const remain = Math.max(1, m.t1 - c.t0), nt1 = c.t1 + remain;
      const cur = Object.assign({}, m, { t1: nt1 });
      return { route: rebuildRoute(plan.dep, moves.slice(0, idx).concat([cur], shiftMoves(moves.slice(idx + 1), nt1 - m.t1))), event: '사고 링크 위 고립', mrm: false };
    }
    const prefix = moves.slice(0, idx), inLink = idx > 0 ? moves[idx - 1].link : -1;
    if (vsc.mode !== 'auto') { // 현장 정체 대기열에서 queueMin분 지체 후 인지·우회 (가정)
      const tq = Math.min(c.t1, m.t0 + queueMin);
      const nm = tq < c.t1 ? planFrom(net, vsc, m.from, tq, inLink, { closures: [c] }) : null;
      if (nm) return { route: rebuildRoute(plan.dep, prefix.concat(nm)), event: `현장 정체 ${tq - m.t0}분 후 우회`, mrm: false, replanAt: { node: m.from, t: tq }, holdAt: { node: m.from, t0: m.t0, t1: tq } };
    }
    const d = c.t1 - m.t0; // MRM: 통제 지점 앞 정차 → 개통 후 원래 경로
    return { route: rebuildRoute(plan.dep, prefix.concat(shiftMoves(moves.slice(idx), d))), event: vsc.mode === 'auto' ? 'MRM 정차·개통 대기 ' + d + '분' : '현장 대기 ' + d + '분', mrm: vsc.mode === 'auto', holdAt: { node: m.from, t0: m.t0, t1: c.t1 } };
  }
  // 통합관리센터: 사고 접수(tN) 즉시 영향 차량 전체를 현재 위치에서 재탐색(타 차량 점유 반영), L4는 ODD 내 원격 재경로, 불가 시 MRM
  function respondCenter(net, vsc, plan, c, tN, occ, opts) {
    const moves = plan.moves;
    if (!moves.some((m) => m.t1 > tN && usesClosed(net, m, c))) return { route: plan, event: '영향 없음', mrm: false };
    let k = moves.findIndex((m) => m.t1 > tN);
    let prefix, node, t, inLink;
    if (moves[k].t0 < tN) {
      if (usesClosed(net, moves[k], c)) return respondIndividual(net, vsc, plan, c, 0); // 이미 사고 링크 위
      prefix = moves.slice(0, k + 1); node = moves[k].to; t = moves[k].t1; inLink = moves[k].link;
    } else {
      prefix = moves.slice(0, k); node = moves[k].from; inLink = k > 0 ? moves[k - 1].link : -1;
      t = Math.max(tN, k === 0 ? plan.dep : moves[k - 1].t1);
    }
    const conflict = occ ? { occupancy: occ, penalty: opts.penalty ?? 15, sepMin: opts.sepMin ?? 5, hard: false, cls: vsc.hazClass } : null;
    let nm = planFrom(net, vsc, node, t, inLink, { closures: [c], conflict });
    if (nm) return { route: rebuildRoute(plan.dep, prefix.concat(nm)), event: (vsc.mode === 'auto' ? '원격관제 재경로(ODD 내)' : '사전 통보 재경로') + ' @' + clock(t), mrm: false, replanAt: { node, t } };
    // ODD 내 대안 없음 → (a) 현 위치 MRM 정차 후 개통 시 재탐색 vs (b) 통제지점 직전까지 진행 후 정차 중 빠른 쪽 선택
    nm = planFrom(net, vsc, node, c.t1, inLink, { conflict }) || [];
    const a = { route: rebuildRoute(plan.dep, prefix.concat(nm)), event: 'MRM 즉시 정차 → 개통 후 원격 재출발', mrm: true, holdAt: { node, t0: t, t1: c.t1 } };
    const b = respondIndividual(net, vsc, plan, c, 0);
    if (b.route.arr < a.route.arr) { b.event = '센터 지시: 통제지점 앞까지 진행 후 MRM 대기'; b.mrm = true; return b; }
    return a;
  }
  function incidentExposure(net, routes, c, radius) {
    const e = net.edges[c.edge], A = net.nodes[e.a], B = net.nodes[e.b];
    const cx = (A.x + B.x) / 2, cy = (A.y + B.y) / 2;
    let mins = 0;
    for (const r of routes) for (let t = c.t0; t < c.t1; t++) {
      const p = routePos(net, r, t + 0.5);
      if (p && Math.hypot(p.x - cx, p.y - cy) <= radius) mins++;
    }
    return mins;
  }
  function runIncident(net, base, fleet, opts = {}) {
    const { edge, inc } = incidentEdge(net, opts.incident || 'hangang');
    const c = { edge, t0: opts.t0 ?? 20, t1: (opts.t0 ?? 20) + (opts.duration ?? 60) };
    const tN = c.t0 + (opts.notify ?? 1);
    const plan = runFleet(net, base, fleet, { coordinated: true, K: opts.K ?? 40 });
    const vscs = fleet.map((v) => normalizeScenario(net, Object.assign({}, base, { origin: v.o, dest: v.d, dtw: [v.dep, v.dep], hazClass: v.cls, mode: v.mode || 'manned' })));
    const plans = plan.vehicles.map((o) => (o.pick ? o.pick.route : null));
    const strategies = {};
    for (const key of ['individual', 'center']) {
      const occ = makeOccupancy();
      const out = fleet.map((v, i) => {
        if (!plans[i]) return null;
        const r = key === 'individual' ? respondIndividual(net, vscs[i], plans[i], c, opts.queueMin ?? 10) : respondCenter(net, vscs[i], plans[i], c, tN, occ, opts);
        occupyRoute(occ, net, r.route, v.id, v.cls);
        return Object.assign(r, { attr: evaluateRoute(net, vscs[i], r.route), delay: r.route.arr - plans[i].arr });
      });
      const routes = out.filter(Boolean).map((o) => o.route);
      const contacts = evaluateContacts(net, fleet, out.map((o) => (o ? o.route : null)), opts.sepMin ?? 5);
      strategies[key] = {
        vehicles: out, contacts,
        totals: {
          time: out.reduce((s, o) => s + (o ? o.attr.time : 0), 0),
          delay: out.reduce((s, o) => s + (o ? o.delay : 0), 0),
          risk: out.reduce((s, o) => s + (o ? o.attr.risk : 0), 0),
          won: out.reduce((s, o) => s + (o ? o.attr.won : 0), 0),
          affected: out.filter((o) => o && o.event !== '영향 없음').length,
          mrm: out.filter((o) => o && o.mrm).length,
          nearMin: incidentExposure(net, routes, c, opts.radius ?? 2.0),
          contacts: contacts.length,
          severe: contacts.filter((x) => x.factor >= 1).length,
        },
      };
    }
    const planTotals = { time: plans.reduce((s, r) => s + (r ? r.arr - r.dep : 0), 0) };
    return { incident: inc, closure: c, notifyAt: tN, plan, plans, strategies, planTotals };
  }

  // ② ODD 확대: 유인 경로 이용도가 높은 노선부터 ODD로 지정해 가며 L4 성능 변화 추적
  function rankOddCandidates(net, base) {
    const man = solve(net, Object.assign({}, base, { mode: 'manned', K: 150, oddExtra: [] }));
    const use = new Map(), len = new Map();
    for (const e of net.edges) len.set(e.road, (len.get(e.road) || 0) + Math.hypot(net.nodes[e.a].x - net.nodes[e.b].x, net.nodes[e.a].y - net.nodes[e.b].y));
    man.paths.forEach((p, i) => { for (const m of p.route.moves) { const l = net.links[m.link]; use.set(l.road, (use.get(l.road) || 0) + l.len / (1 + i / 30)); } });
    const roads = [...len.keys()].filter((r) => !ODD_ALWAYS.has(r));
    roads.sort((a, b) => (use.get(b) || 0) - (use.get(a) || 0) || len.get(b) - len.get(a));
    const total = [...len.values()].reduce((s, x) => s + x, 0);
    const baseKm = [...len.entries()].filter(([r]) => ODD_ALWAYS.has(r)).reduce((s, [, x]) => s + x, 0);
    return { roads, len, total, baseKm, manned: minZ(man.ndp) };
  }
  function oddExpansion(net, base, opts = {}) {
    const rk = rankOddCandidates(net, base);
    const levels = [];
    const ns = [0, 1, 2, 3, 4, 6, 8, 12, 16, 20, rk.roads.length].filter((n, i, a) => n <= rk.roads.length && a.indexOf(n) === i);
    for (let li = 0; li < ns.length; li++) {
      const n = ns[li], prevN = li ? ns[li - 1] : 0;
      const extra = rk.roads.slice(0, n);
      const km = rk.baseKm + extra.reduce((s, r) => s + rk.len.get(r), 0);
      const sc = Object.assign({}, base, { oddExtra: extra, K: 30 });
      const auto = solve(net, Object.assign({}, sc, { mode: 'auto' }));
      const mixed = solve(net, Object.assign({}, sc, { mode: 'mixed', K: 60 }));
      const a = minZ(auto.ndp), x = minZ(mixed.ndp);
      levels.push({ n, added: extra.slice(prevN), extra, coverage: km / rk.total,
        auto: a ? { time: a.attr.time, risk: a.attr.risk, won: a.attr.won, Z: a.attr.Z, found: auto.stats.found, roads: a.attr.roads, route: a.route } : null,
        mixed: x ? { time: x.attr.time, risk: x.attr.risk, won: x.attr.won, Z: x.attr.Z } : null });
    }
    const m = rk.manned.attr;
    const tol = opts.tol ?? 0.05;
    const be = levels.find((l) => l.auto && l.auto.time <= m.time * (1 + tol));
    return { manned: { time: m.time, risk: m.risk, won: m.won, Z: m.Z }, levels, breakeven: be || null, ranking: rk.roads, tol };
  }
  function oddRoadsForCoverage(net, base, target) {
    const rk = rankOddCandidates(net, base);
    let km = rk.baseKm; const out = [];
    for (const r of rk.roads) { if (km / rk.total >= target) break; out.push(r); km += rk.len.get(r); }
    return { roads: out, coverage: km / rk.total };
  }

  // ③ 혼합 차량단 통합 배정: 효율성(시간·비용) vs 안전성(위험·상충)
  function integratedStrategies(net, base, opts = {}) {
    const mixed = presetMixedFleet(net), manned = mixed.map((v) => Object.assign({}, v, { mode: 'manned' }));
    const odd = oddRoadsForCoverage(net, base, opts.coverage ?? 0.5);
    const runs = [
      { id: 'S1', name: '전원 유인 · 개별 탐색 (현행)', fleet: manned, coordinated: false, base },
      { id: 'S2', name: '전원 유인 · 센터 조정', fleet: manned, coordinated: true, base },
      { id: 'S3', name: '혼합(L4 2대) · 센터 조정', fleet: mixed, coordinated: true, base },
      { id: 'S4', name: `혼합 · 센터 조정 + ODD ${Math.round(odd.coverage * 100)}%`, fleet: mixed, coordinated: true, base: Object.assign({}, base, { oddExtra: odd.roads }) },
    ];
    return { oddRoads: odd.roads, oddCoverage: odd.coverage, runs: runs.map((r) => {
      const res = runFleet(net, r.base, r.fleet, { coordinated: r.coordinated, K: opts.K ?? 50 });
      return Object.assign({}, r, { res, totals: res.totals });
    }) };
  }

  // ④ 이해관계자별 가중치: 같은 NDP 집합에서 누구의 관점으로 고르느냐
  const STAKEHOLDERS = [
    { id: 'paper',   name: '논문 기준',          w: [0.3, 0.4, 0.3] },
    { id: 'carrier', name: '운송업자(효율 중시)', w: [0.1, 0.7, 0.2] },
    { id: 'center',  name: '관리센터(안전 중시)', w: [0.6, 0.2, 0.2] },
    { id: 'citizen', name: '지역주민(노출 최소)', w: [0.85, 0.1, 0.05] },
  ];
  function stakeholderChoice(net, base) {
    const res = solve(net, Object.assign({}, base, { K: 300 }));
    return { res, picks: STAKEHOLDERS.map((s) => {
      const score = (p) => s.w[0] * p.attr.exposure + s.w[1] * p.attr.time + s.w[2] * p.attr.changes;
      const p = res.ndp.reduce((b, q) => (!b || score(q) < score(b) ? q : b), null);
      return { s, p, score: score(p) };
    }) };
  }

  return {
    HAZMAT, MODES, CBD, clock, START_HOUR,
    buildNetwork, defaultScenario, normalizeScenario, solve, bestBy, classifyNDP, dominates,
    runFleet, presetFleet, compareModes, presetMixedFleet, INCIDENTS, incidentEdge, runIncident, routePos, oddExpansion, oddRoadsForCoverage, integratedStrategies, STAKEHOLDERS, stakeholderChoice, ODD_ALWAYS, evaluateRoute, linkExposure, densityAt, residentField, floatingField,
    residentShare, floatingShare, inCBD, oddAllowed, regulated, travelTime, selfTest, conflictFactor,
  };
});
