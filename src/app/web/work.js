"use strict";
// 작업자·작업 설정·「작업 기록」 화면. app.js가 단계마다 이 파일의 함수를 부른다. 서버에는 /api/만 부른다.

const VIEWS = ["order", "operator", "manager", "engineer"];
const STEP_NAMES = ["촬영", "찾기", "집기", "옮기기", "놓기", "복귀"];
const work = { job: null, marks: {}, r: 100, view: {}, photo: 0, done: 0, all: 0, began: 0, ended: 0, step: -1, detail: "", chosen: "", adding: "", newObject: null, moving: null, back: "table", close: [] };

// ---------- 화면 전환 ----------

const currentView = () => VIEWS.find((v) => !$(`#view-${v}`).hidden);

function showView(name) {
  const view = VIEWS.includes(name) ? name : "operator";
  for (const v of VIEWS) {
    $(`#view-${v}`).hidden = v !== view;
    $(`#tab-${v}`).setAttribute("aria-selected", String(v === view));
    $(`#tab-${v}`).tabIndex = v === view ? 0 : -1;
  }
  if (view === "operator" || view === "engineer") $(`#twin-home-${view}`).append($("#twin-view"));  // 3D 그림은 하나이고 보는 화면으로 옮긴다
  history.replaceState(null, "", `#${view}`);
  if (work.job) paint();  // 이름표 크기는 보일 때만 잴 수 있다
}

function showSub(name) {
  document.querySelectorAll(".sub").forEach((s) => { s.hidden = s.id !== `sub-${name}`; });
  document.querySelectorAll("[data-sub]").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.sub === name)));
  if (work.job) paint();
  if (name === "calib" && !state.cont) api("/api/calib").then((d) => { if (d.ok) { showCalib(d); calStep(d.saved ? 4 : d.result && !d.check ? 3 : 1); } });
}

// ---------- 사진 위에 물체와 자리 그리기 ----------

const itemOf = (id) => work.job && work.job.items.find((i) => i.id === id);
const spotOf = (id) => (work.job && work.job.spots.find((s) => s.id === id)) || (work.view && (work.view.spots || []).find((s) => s.id === id));  // 되돌려 놓을 자리는 사진 판단에만 있다
const spotName = (id) => (id === "aside" ? "빈 곳" : (spotOf(id) || {}).name || "");

function svgAdd(parent, tag, attrs, text) {
  const node = document.createElementNS(SVG_NS, tag);
  Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, v));
  if (text !== undefined) node.textContent = text;
  parent.append(node);
  return node;
}

/** 이름표: 어떤 사진 위에서도 읽히게 바탕을 깐다. */
function tag(parent, x, y, text, fill, ink = "#fff") {
  const g = svgAdd(parent, "g", { class: "tag" });
  const box = svgAdd(g, "rect", { rx: 12, fill });
  const t = svgAdd(g, "text", { x, y, fill: ink, "text-anchor": "middle" }, text);
  const b = t.getBBox();
  Object.entries({ x: b.x - 16, y: b.y - 6, width: b.width + 32, height: b.height + 12 }).forEach(([k, v]) => box.setAttribute(k, v));
  return g;
}

function drawMap(svg, edit) {
  if (!work.job) return;
  const table = edit && work.back === "table" && work.table;  // 설정 화면은 빈 작업대 위에 자리만 볼 수 있다
  const [w, h] = work.size, objects = table ? [] : work.view.objects || [];
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  svg.replaceChildren();
  svgAdd(svg, "rect", { width: w, height: h, class: "void" });
  if (table) svgAdd(svg, "image", { href: `/api/image/table?t=${work.photo}`, width: w, height: h });
  else if (work.view.objects) svgAdd(svg, "image", { href: `/api/image/scene?t=${work.photo}`, width: w, height: h });
  else svgAdd(svg, "text", { x: w / 2, y: h / 2, class: "void-text", "text-anchor": "middle" }, edit ? "「사진 찍고 물체 찾기」를 누르세요" : "「시작」을 누르면 카메라 사진이 나옵니다");
  if (edit && work.close.length && ["add", "move"].includes(work.adding)) {  // 그리퍼가 로봇 몸에 닿을 수 있어 못 쓰는 곳
    const g = svgAdd(svg, "g", { class: "danger" });
    work.close.forEach(([x, y]) => svgAdd(g, "rect", { x: x - work.cell / 2 - 1, y: y - work.cell / 2 - 1, width: work.cell + 3, height: work.cell + 3 }));
  }
  for (const s of !edit && ordersNow() && ordersNow().back ? work.view.spots || [] : work.job.spots) {
    const at = work.marks[s.id], view = (work.view.spots || []).find((x) => x.id === s.id) || {}, owner = !edit && ordersNow() ? itemOf(view.item) : work.job.items.find((i) => i.spots.includes(s.id));
    if (!at || (!edit && !(owner && owner.on))) continue;
    const g = svgAdd(svg, "g", { class: `spot${owner ? "" : " free"}${edit && owner && owner.id === work.chosen ? " mine" : ""}` });
    svgAdd(g, "circle", { cx: at[0], cy: at[1], r: work.r, stroke: owner ? owner.color : "#ffffff" });
    if (view.holds == null) tag(g, at[0], at[1] + 14, s.name, owner ? owner.color : "#44525c");
    if (edit) {
      g.setAttribute("tabindex", "0");
      g.setAttribute("role", "button");
      g.dataset.spot = s.id;
      if (work.adding === "move") g.addEventListener("pointerdown", (e) => dragSpot(e, s.id, g));
      const pick = (e) => { e.stopPropagation(); clickSpot(s.id); };
      g.addEventListener("click", pick);
      g.addEventListener("keydown", (e) => { if (e.key === "Enter" || e.key === " ") pick(e); });
    }
  }
  for (const o of objects) {
    if (o.gone) {
      const at = work.marks[o.spot];
      if (at && !edit) tag(svg, at[0], at[1] + 14, "✓", "#1d6b3a");
      continue;
    }
    const item = itemOf(o.item), now = !edit && work.moving === o.n;
    const color = item ? item.color : "#ffffff";
    const g = svgAdd(svg, "g", { class: `thing ${o.state}${now ? " now" : ""}` });
    svgAdd(g, "polygon", { points: o.outline.map((p) => p.join(",")).join(" "), stroke: color });
    if (now && o.spot && work.marks[o.spot]) {
      const [x, y] = work.marks[o.spot], d = Math.hypot(x - o.u, y - o.v) || 1, k = work.r + 40;
      if (d > 2 * k) svgAdd(svg, "line", { x1: o.u + ((x - o.u) * k) / d, y1: o.v + ((y - o.v) * k) / d, x2: x - ((x - o.u) * k) / d, y2: y - ((y - o.v) * k) / d, class: "way", "marker-end": "url(#arrow)" });
    }
    if (edit) {
      if (o.state !== "placed") tag(g, o.u, o.v + 14, item ? item.name : "새 물건", item ? item.color : "#b45309");
      g.addEventListener("click", (e) => { e.stopPropagation(); clickObject(o); });
    } else if (o.state === "placed") tag(g, o.u, o.v + 14, "✓", "#1d6b3a");
    else if (o.state !== "todo") tag(g, o.u, o.v + 14, stateText(o), "#8a5a00");
  }
  if (!edit && work.jaws) drawJaws(svg);
  else if (!edit && work.fingers && $("#see-jaws").checked) drawFingers(svg);
  const defs = svgAdd(svg, "defs", {});
  const m = svgAdd(defs, "marker", { id: "arrow", viewBox: "0 0 10 10", refX: 7, refY: 5, markerWidth: 4, markerHeight: 4, orient: "auto" });
  svgAdd(m, "path", { d: "M0 0L10 5L0 10z", fill: "#fff" });
}

/** 집지 못한 이유를 사진 위에 그린다: 벌린 손가락 세 개가 내려갈 자리. 다른 것에 닿는 손가락은 빨강, 닿는 곳은 동그라미. */
/** 이번에 집을 때(흰색)와 놓을 때(노란색) 벌린 손가락이 설 자리. */
function drawFingers(svg) {
  for (const key of ["place", "pick"]) {
    const { at, jaws } = work.fingers[key], g = svgAdd(svg, "g", { class: `fingers ${key}` });
    jaws.forEach((corner, i) => {
      const mid = [0, 1].map((k) => corner.reduce((sum, c) => sum + c[k], 0) / 4);
      svgAdd(g, "line", { x1: at[0], y1: at[1], x2: mid[0], y2: mid[1] });
      svgAdd(g, "polygon", { points: corner.map((c) => c.join(",")).join(" ") });
      svgAdd(g, "text", { x: mid[0], y: mid[1] }, i + 1);
    });
  }
}

/** 「집기 전 확인」를 켜 두면 움직이기 전에 멈춰 사진에서 확인받는다. 집어도 되면 true. */
function lookFirst() {
  if (!$("#see-jaws").checked || !work.fingers) return Promise.resolve(true);
  const f = work.fingers, o = (work.view.objects || []).find((x) => x.n === work.view.chosen);
  opShow("ok", `${o ? o.name : "물건"} 손가락 자리`, [`옆 물건까지 ${f.far ? "30 mm 넘게" : `${Math.round(f.room_mm)} mm`} 남음. 흰색 집기, 노란색 놓기`]);
  paint();
  const buttons = [$("#op-look-ok"), $("#op-look-no")];
  buttons.forEach((b) => { b.hidden = false; });
  return new Promise((resolve) => {
    const done = (yes) => { clearInterval(timer); buttons.forEach((b) => { b.hidden = true; b.onclick = null; }); resolve(yes); };
    const timer = setInterval(() => { if (state.stopAsked) done(false); }, 200);
    buttons[0].onclick = () => done(true);
    buttons[1].onclick = () => done(false);
  });
}

function drawJaws(svg) {
  const { rows, at } = work.jaws, g = svgAdd(svg, "g", { class: "jaws" });
  for (const j of rows) {
    if (!j.corner.length) continue;
    const mid = [0, 1].map((k) => j.corner.reduce((sum, c) => sum + c[k], 0) / 4);
    svgAdd(g, "line", { x1: at[0], y1: at[1], x2: mid[0], y2: mid[1], class: j.bad ? "bad" : "" });
    svgAdd(g, "polygon", { points: j.corner.map((c) => c.join(",")).join(" "), class: j.bad ? "bad" : "" });
  }
  const hits = rows.filter((j) => j.hit);
  hits.forEach((j) => svgAdd(g, "circle", { cx: j.hit[0], cy: j.hit[1], r: 34 }));
  if (hits.length) tag(g, hits[0].hit[0], hits[0].hit[1] + (hits[0].hit[1] > 120 ? -52 : 84), "여기 닿음", "#c81e1e");
}

async function loadJob(data) {
  const reply = data || await api("/api/job");
  if (!reply.ok) return reply;
  Object.assign(work, { job: reply.job, marks: reply.marks, r: reply.r, gap: reply.gap, close: reply.close || [], cell: reply.cell, table: reply.table, tableOld: reply.table_old || "", view: reply.view || {}, size: reply.size, photo: work.photo + 1 });
  (work.view.spots || []).forEach((s) => { if (!work.marks[s.id] && s.u !== null) work.marks[s.id] = [s.u, s.v]; });
  if (!itemOf(work.chosen)) work.chosen = work.job.items[0].id;
  paint();
  return reply;
}

function paint() {
  drawMap($("#op-map"), false);
  drawMap($("#set-map"), true);
  drawList();
  drawItems();
}

// ---------- 작업자: 상태, 목록, 단계, 시간 ----------

const STATE_TEXT = { tall: "높이 모름", todo: "대기", placed: "놓음", unknown: "모르는 물건", extra: "주문에 없음", shape: "둥글지 않음", blocked: "못 집음", aside: "비켜 놓기", size: "크기 안 맞음", off: "안 옮김", full: "빈자리 없음", nospot: "칸을 안 정함", edge: "사진 끝에 걸림", close: "로봇에 가까움" };
/** 옮기는 중에 건너뛴 물건은 다른 것을 옮긴 뒤 다시 찍어 또 해 본다. 그래서 「못 집음」이 아니라 「나중에」다. */
const stateText = (o) => (o.state === "blocked" && state.cont ? "나중에" : STATE_TEXT[o.state]);
const STATE_HELP = { shape: "둥근 물건만 잡습니다. 빼 주세요", blocked: "옆 물건과 떨어뜨려 놓으세요", tall: "「물건 등록」에서 높이를 적어 주세요", close: "로봇에서 먼 쪽으로 옮기세요", aside: "→ 빈 곳에 잠깐", size: "지금 그리퍼로 잡을 수 없어요", unknown: "「물건 등록」에서 추가하거나 빼 주세요", full: "자리를 비우거나 더 주세요", nospot: "주문하면 칸이 정해져요. 주문 없이 옮기려면 「설정」에서 고르세요", edge: "가운데로 옮기세요", off: "설정에서 꺼 둠" };

function drawList() {
  const rank = (o) => (work.moving === o.n ? 0 : { shape: 2, blocked: 2, todo: 1, aside: 1, extra: 4, size: 2, tall: 2, full: 2, nospot: 2, unknown: 2, edge: 2, close: 2, placed: 3, off: 4 }[o.state]);
  const rows = [...(work.view.objects || [])].sort((a, b) => rank(a) - rank(b));
  $("#op-items").replaceChildren(...(rows.length ? rows.map((o) => {
    const item = itemOf(o.item), now = work.moving === o.n, dot = el("span", { className: "dot" });
    dot.style.background = item ? item.color : "#9aa7af";
    const where = o.spot ? `${now || o.state === "todo" ? "→ " : ""}${spotName(o.spot)} 자리` : STATE_HELP[o.state] || "";
    return el("li", { className: now ? "now" : o.state }, dot, el("strong", { textContent: o.name }), el("span", { className: "where", textContent: where }),
      el("span", { className: "st", textContent: now ? "옮기는 중" : stateText(o) }));
  }) : [el("li", { className: "none", textContent: work.tableOld ? `빈 작업대 사진이 ${work.tableOld} 것입니다. 작업대를 비우고 「설정」에서 다시 찍으세요.` : "사진을 찍으면 옮길 물체가 여기에 나옵니다." })]));
  const todo = rows.filter((o) => o.state === "todo").length;
  if (!drawOrderList()) work.all = work.began ? Math.max(work.all, work.done + todo) : todo;
  $("#op-done").textContent = work.done;
  $("#op-all").textContent = work.all;
  $("#op-bar").max = work.all || 1;
  $("#op-bar").value = work.done;
}

function setStep(n) {
  work.step = n;
  [...$("#op-steps").children].forEach((li, i) => { li.className = i < n ? "done" : i === n ? "now" : ""; });
}

/** 서버가 알려 준 지금 단계 → 진행 칸. 경유점 1·2 집기, 3·4 옮기기, 5 놓기, 6·홈 복귀 */
function stepFrom(stage, where) {
  const m = /^경유점 (\d)/.exec(where);
  if (m) return [2, 2, 3, 3, 4, 5][m[1] - 1];
  if (where.startsWith("홈 포즈로")) return 5;
  if (where) return 2;
  return stage === "촬영" ? 0 : 1;
}

let lastWhere = "";
async function pollRun() {
  if (state.busy || state.cont) {
    const s = await api("/api/state");
    if (s.ok && s.busy) {
      const n = stepFrom(s.stage || "", s.where || "");
      if (state.real || n < 2) setStep(n);
      if (state.real && s.where !== lastWhere) {
        lastWhere = s.where;
        const m = /^경유점 (\d)/.exec(s.where), row = m && work.path && work.path[m[1] - 1];
        if (m) window.dispatchEvent(new CustomEvent("twin-follow", { detail: { stop: Number(m[1]), seconds: (row && row.expected_s) || 6 } }));
        else if (s.where.startsWith("홈 포즈로")) window.dispatchEvent(new CustomEvent("twin-follow", { detail: { stop: 0, seconds: 5 } }));
      }
    }
  }
  const t = work.began ? ((work.ended || Date.now()) - work.began) / 1000 : 0;
  $("#op-clock").textContent = `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
  setTimeout(pollRun, 300);
}

/** 연습 모드는 화면 속 로봇이 다 움직일 때까지 기다린다. 실제 장비는 기다리지 않는다. */
function withTwin(request) {
  if (state.real) return request;
  const drawn = new Promise((resolve) => {
    window.addEventListener("twin-done", resolve, { once: true });
    setTimeout(resolve, 20000);
  });
  window.dispatchEvent(new Event("twin-start"));
  return Promise.all([request, drawn]).then(([data]) => data);
}

/** 이번 작업에서 놓은 뒤 확인에 실패하고 아직 다시 담지 못한 물건. times는 이어서 실패한 횟수다. */
function lostRuns() {
  const spots = {};
  for (const r of (work.runs || []).filter((x) => x.n > (work.firstRun || 0) && x.ok && x.spot)) (spots[`${r.item}|${r.spot}`] ||= []).push(r);
  return Object.values(spots).map((list) => {
    const bad = [];
    for (const r of [...list].reverse()) { if (r.seen === false) bad.push(r); else if (r.seen) break; }
    return { item: list[0].item, times: bad.length, why: bad.length ? shortWhy(bad[0].reason) : "", all: bad.map((r) => `${r.time} ${r.slot}: ${r.reason}`).reverse().join("\n") };
  }).filter((x) => x.times);
}

/** 「짧은 이름: 설명」에서 설명만. 없으면 그대로. */
const shortWhy = (text) => text.replace(/^[^:.]{2,14}: /, "");

/** 멈춘 이유를 큰 제목과 한 줄 설명으로 나눈다. 모르는 이유는 짐작하지 않고 원문을 보인다. */
const CAUSES = [
  [/사진 밖 검사/, "손가락이 사진 밖으로 나가요"],
  [/그리퍼가 오류를 보냈|벌어졌다는 신호를/, "그리퍼가 벌어지지 않았어요"],
  [/비상정지가 눌/, "비상정지가 눌려 있어요"],
  [/「정지」를 눌러|정지를 요청/, "「정지」를 눌러 멈췄어요"],
  [/충돌 검사/, "그리퍼가 로봇 몸에 너무 가까워져요"],
  [/도달 검사/, "로봇 팔이 닿지 않는 자리예요"],
  [/둘레 검사/, "둘레에 있는 것과 너무 가까워요"],
  [/집기 전 검사/, "그리퍼 손가락이 다른 것에 닿아요"],
  [/손목 각도/, "손목이 돌아갈 수 있는 범위를 넘어요"],
  [/최저 허용 높이|작업대에 닿습니다/, "너무 낮게 내려가야 해요"],
  [/작업 범위/, "로봇 작업 범위 밖이에요"],
  [/보정 크기/, "위치 보정값이 너무 커요"],
  [/이미 물체를 놓았/, "놓을 칸이 이미 차 있어요"],
  [/같은 자리입니다/, "집을 자리와 놓을 자리가 같아요"],
  [/브리지 스크립트가 .*접속하지/, "펜던트가 노트북에 접속하지 않았어요"],
  [/연결을 끊었|응답이 .*오지 않았/, "로봇과 연결이 끊겼어요"],
  [/도착 미확인/, "로봇이 제시간에 도착하지 않았어요"],
  [/로봇 연결 실패|로봇 상태/, "로봇에 연결하지 못했어요"],
  [/카메라 SDK/, "카메라 프로그램이 설치되지 않았어요"],
  [/카메라를 찾지/, "카메라를 찾지 못했어요"],
  [/카메라 연결/, "카메라에 연결하지 못했어요"],
  [/준비 점검/, "준비 점검에 통과하지 못한 것이 있어요"],
  [/연습 (파일|값)/, "연습용 설정 파일이 들어 있어요"],
  [/depth가|깊이/, "물건 높이를 재지 못했어요"],
];

function cause(reason, fallback) {
  const text = (reason || "").trim(), found = CAUSES.find(([rule]) => rule.test(text));
  const clean = text.replace(/^(안전|충돌|도달|둘레|집기 전|사진 밖) 검사: /, "").replace(/(아무 경유점으로도 움직이지|로봇은 움직이지) 않았습니다\.?/g, "").split("\n")[0].trim();
  const parts = clean.match(/.+?(?:다|요|오)\.(?=\s|$)|.+$/g) || [];
  let line = "";
  for (const part of parts) { if (line && line.length + part.length > 110) break; line += part; }
  return [found ? found[1] : fallback, [line.trim() || "이유를 받지 못했습니다. 터미널 창을 확인하세요"]];
}

function runBegin() {
  work.jaws = null;
  work.firstRun = Math.max(0, ...(work.runs || []).map((r) => r.n));
  Object.assign(work, { done: 0, all: 0, began: Date.now(), ended: 0 });
  drawList();
}

function runEnd() {
  work.ended = Date.now();
  work.moving = null;
  paint();
}

function opShow(kind, title, todo = [], detail = "") {
  $("#op-state").className = `op-state ${kind}`;
  $("#op-title").textContent = title;
  $("#op-icon").setAttribute("href", `#${{ ...STATUS_ICON, run: "i-run" }[kind]}`);
  $("#op-todo").textContent = todo.length > 1 ? todo.map((t, i) => `${i + 1}. ${t}`).join("   ") : todo.join("");
  work.detail = detail;
  $("#op-more").hidden = !detail;
  $("#op-shut").hidden = !state.opResult || kind === "run" || kind === "ok";  // 장비가 꺼진 것처럼 지금도 그런 문제는 치울 수 없다
}

function opResult(...args) {
  state.opResult = true;  // 결과는 다음에 시작할 때까지 남긴다
  opShow(...args);
}

function opIdle() {
  if (state.busy || state.cont || state.opResult) return;
  const bad = state.lights.filter((l) => l.kind === "fail");
  if (state.readyFailed) opShow("fail", "아직 시작할 수 없습니다", ["담당자를 불러 주세요"], `준비 점검 실패 ${state.readyFailed}개. 「설정」의 「준비 점검」에 고치는 법이 있습니다.`);
  else if (bad.length) opShow("fail", bad.map((l) => `${l.name} ${l.text}`).join(", "), [bad[0].tip]);
  else if (!ordersNow() && fixedPlan()) opShow("ok", "고정 주문 준비", [`${fixedNames().join(", ")}를 왼쪽에 9 cm 넘게 띄워 놓고 시작하세요`]);
  else if (ordersNow() || ordersWait().length) {
    const o = ordersNow() || ordersWait()[0];
    opShow("ok", `주문 ${o.id} 준비`, [`${o.lines.map((l) => l.item).join(", ")}를 왼쪽에 9 cm 넘게 띄워 놓고 시작하세요`]);
  } else opShow("ok", "시작할 수 있습니다", ["물건을 9 cm 넘게 띄워 놓고 「시작」을 누르세요"]);
  startLabel();
}

const HELD = "그리퍼가 물체를 잡고 있으면 담당자를 부르세요";

function opStopped(detail = "") {
  opResult("warn", "정지했습니다", ["로봇이 선 것을 확인하세요", HELD], detail);
}

function opMoving(plan) {
  work.path = plan.path;
  work.moving = work.view.chosen;
  lastWhere = "";
  const o = (work.view.objects || []).find((x) => x.n === work.moving);
  const again = lostRuns().find((x) => o && x.item === o.name);
  opShow("run", `${o ? o.name : plan.base.name} → ${plan.slot.name} 자리`, [again ? `한 번 더 합니다. 앞에서는 ${again.why}` : "로봇에 가까이 가지 마세요"]);
  paint();
}

function opPrepared(data) {
  work.jaws = data.jaws || null;
  work.fingers = (data.ok && data.fingers) || null;
  paint();
  if (data.stage === "놓은 뒤 확인") {
    startLabel("이어서");
    return opResult("fail", "담기지 않아 멈췄습니다", [data.reason, "칸과 그리퍼를 눈으로 확인한 뒤 「이어서」를 누르세요"]);
  }
  if (data.stage === "그리퍼") {
    startLabel("이어서");
    return opResult("fail", "그리퍼를 확인하세요", [data.reason, "「그리퍼 힘 빼기」로 물건을 빼고, 벌어진 것을 본 뒤 「이어서」를 누르세요"]);
  }
  if (data.stage === "칸") {
    startLabel("이어서");
    return opResult("warn", `${data.left.join(", ")} 칸에 물건이 남아 있어요`, ["꺼내고 「이어서」를 누르세요"]);
  }
  if (data.done && ordersNow()) {
    setStep(work.done ? 6 : -1);
    return (work.closing = closeOrder());
  }
  if (data.ok) return state.cont ? undefined : opResult("ok", "물체를 찾았습니다", ["「설정」 화면에서 한 단계씩 실행하는 중입니다"]);
  const left = (work.view.objects || []).filter((o) => ["unknown", "tall", "size", "shape", "blocked", "full", "nospot", "edge", "close"].includes(o.state));
  if (data.done) {
    setStep(work.done ? 6 : -1);
    if (left.length) {
      const kind = left.find((o) => o.state === "unknown") || left[0];
      const say = { tall: ["높이를 모르는 물건이 있어요", "「물건 등록」에서 다시 등록하며 높이를 적어 주세요"], unknown: ["처음 보는 물건이 있어요", "「물건 등록」에서 추가하세요. 이미 등록한 물건이면 그 이름을 고르세요"], nospot: ["놓을 칸을 정하지 않은 물건이 있어요", "주문하면 칸이 저절로 정해집니다. 주문 없이 옮기려면 「설정」에서 칸을 고르세요"], full: ["놓을 자리가 다 찼어요", "놓인 물건을 치우고 「이어서」를 누르세요"], shape: ["둥글지 않은 물건이 있어요", "3지 그리퍼는 둥근 물건만 잡습니다. 빼고 「이어서」를 누르세요"], blocked: ["옆 물건 때문에 못 집은 물건이 있어요", "물건 사이를 띄우고 「이어서」를 누르세요"], size: ["그리퍼로 잡을 수 없는 물건이 있어요", "그 물건을 빼고 「이어서」를 누르세요"], close: ["로봇에 너무 가까운 물건이 있어요", "로봇에서 먼 쪽으로 옮기고 「이어서」를 누르세요"], edge: ["사진 끝에 걸린 물건이 있어요", "가운데로 옮기고 「이어서」를 누르세요"] }[kind.state];
      startLabel("이어서");
      if (kind.state === "full" && kind.block) return opResult("warn", `${kind.name}: ${kind.block[0]} 칸 옆에 ${kind.block[1]}가 있어요`, [`${kind.block[1]}를 칸에서 멀리 옮기고 「이어서」를 누르세요`]);
      return opResult("warn", say[0], [say[1]]);
    }
    const lost = lostRuns()[0];
    if (lost) {
      startLabel("이어서");
      return opResult("warn", `${lost.item}: 칸에 담지 못했어요`, [lost.why], lost.all);
    }
    return work.done ? opResult("ok", `${work.done}개 모두 옮겼습니다`, ["놓은 물체를 치우고 새 물체를 놓으세요"]) : opResult("warn", "옮길 물체가 없습니다", ["작업대에 물체를 놓고 다시 시작하세요"]);
  }
  setStep(-1);
  const detail = [data.stage, data.reason].filter(Boolean).join(": ");
  if (data.need_home) return opResult("warn", "로봇이 시작 자리에 없습니다", [HELD, "아래 「촬영 대기 자세로 보내기」를 누르세요"], detail);
  if (data.jaws && data.jaws.who) {
    const [, how] = cause(data.reason, "");
    return opResult("warn", `${data.jaws.mine}: ${{ 그리퍼: "그리퍼가", 카메라: "카메라가", 케이블: "케이블이", "로봇 팔": "로봇 팔이", "들고 있는 물건": "들고 있는 물건이" }[data.jaws.part] || "손가락이"} ${data.jaws.who}에 닿아요`, how, data.raw);
  }
  const [title, why] = cause(data.reason, { 촬영: "사진을 찍지 못했습니다", 검출: "물건을 찾다가 멈췄습니다", 좌표: "위치를 계산하지 못했습니다", 경로: "이 물체는 집을 수 없습니다" }[data.stage] || "멈췄습니다");
  return opResult(data.stage === "경로" ? "warn" : "fail", title, why, detail);
}

function opExecuted(data) {
  const o = (work.view.objects || []).find((x) => x.n === work.moving);
  work.moving = null;
  if (data.ok) {
    if (!ordersNow() && !(o && o.state === "aside")) work.done += 1;
    if (o) [o.state, o.gone] = ["placed", true];  // 다음 사진이 올 때까지 옮긴 자리에 표시한다
    work.photo += 1;
    opResult("ok", `${o ? o.name : "물체"} 옮김`, [state.cont ? "다음 물체를 찾습니다" : "제자리에 놓였는지 보세요"]);
  } else if (state.stopAsked) opStopped(data.reason || "");
  else {
    const [title, why] = cause(data.reason, "로봇이 멈췄습니다");
    opResult("fail", title, why, `가까이 가지 말고 담당자를 불러 주세요.\n${data.reason || ""}`);
  }
  paint();
}

/** 「정지」: 다음 경유점부터 멈춘다. 연속 옮기기도 다음 촬영으로 가지 않는다. */
async function stop() {
  const running = state.busy || state.cont;
  state.stopAsked = true;
  const data = await api("/api/stop", {});
  if (!data.ok) opResult("fail", "정지 요청을 보내지 못했습니다", ["펜던트 비상정지를 누르세요"], data.reason || "");
  else if (running && (state.busy || state.cont)) opShow("warn", "정지하는 중", ["지금 하던 이동이 끝나면 멈춥니다. 급하면 펜던트 비상정지를 누르세요"]);
  notice($("#notice"), data.ok ? "warn" : "fail", data.ok ? "정지를 요청했습니다" : "정지 요청을 보내지 못했습니다. 펜던트 비상정지를 누르세요", data.reason || "");
}

// ---------- 작업 설정 ----------

/** 이 사진 자리에 둘 수 없는 이유. 둘 수 있으면 빈 문자열. 저장할 때 서버가 한 번 더 검사한다. */
function whyNot(x, y, id = "") {
  const [w, h] = work.size || [1280, 1024];
  if (x < work.r || y < work.r || x > w - work.r || y > h - work.r) return "사진 끝에 걸립니다";
  const span = (s) => { const [a, b] = work.marks[s.id]; return Math.hypot(a - x, b - y) < work.gap * (Math.abs(a - x) < 0.2 * Math.abs(b - y) ? 0.86 : 1); };  // 세로로는 턱이 비켜 가서 더 붙일 수 있다
  if (work.close.some(([a, b]) => Math.max(Math.abs(a - x), Math.abs(b - y)) <= work.cell / 2 + 1)) return "로봇 몸에 가까워 쓸 수 없습니다";
  if (work.job.spots.some((s) => s.id !== id && work.marks[s.id] && span(s))) return "다른 자리와 너무 가깝습니다";
  return "";
}

/** 「자리 추가」 중에는 놓일 크기의 원이 마우스를 따라다닌다. 못 쓰는 곳이면 빨갛게 바뀐다. */
function ghost(e) {
  const svg = $("#set-map");
  let g = svg.querySelector(".ghost");
  if (work.adding !== "add" || e.type === "pointerleave") { if (g) g.remove(); return; }
  const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse());
  if (!g) {
    g = svgAdd(svg, "g", { class: "ghost" });
    svgAdd(g, "circle", { r: work.r });
    svgAdd(g, "text", { y: 12, "text-anchor": "middle" });
  }
  const why = whyNot(p.x, p.y);
  g.setAttribute("transform", `translate(${p.x} ${p.y})`);
  g.classList.toggle("close", Boolean(why));
  g.querySelector("text").textContent = why ? "안 됨" : "여기";
  setSay(why, why ? "fail" : "");
}

const setSay = (text, kind = "") => { $("#set-msg").textContent = text; $("#set-msg").className = `set-msg ${kind}`; };

function guide() {
  const item = itemOf(work.chosen);
  $("#set-guide").textContent = work.adding === "add" ? "새 자리로 쓸 빈 곳을 누르세요" : work.adding === "move" ? "자리를 끌어서 옮기세요. 다 되면 「자리 옮기기」를 다시 누르세요" : work.adding === "remove" ? "지울 자리를 누르세요" : item ? `「${item.name}」 놓을 자리를 누르세요. 다시 누르면 빠집니다` : "물체를 고르세요";
  $("#set-spot").setAttribute("aria-pressed", String(work.adding === "add"));
  $("#set-move").setAttribute("aria-pressed", String(work.adding === "move"));
  document.querySelectorAll("[data-back]").forEach((b) => { b.setAttribute("aria-pressed", String(b.dataset.back === work.back)); b.disabled = b.dataset.back === "table" && !work.table; });
  $("#set-unspot").setAttribute("aria-pressed", String(work.adding === "remove"));
}

/** 설정을 저장한다. 서버가 거절하면 이유를 보이고 저장된 설정으로 되돌린다. */
async function saveJob(change, said) {
  if (state.busy || state.cont) return setSay("로봇이 일하는 중에는 바꿀 수 없습니다", "fail");
  const job = structuredClone(work.job);
  change(job);
  const reply = await api("/api/job/save", { job });
  if (reply.ok) state.plan = null;
  await loadJob(reply.ok ? reply : undefined);
  setSay(reply.ok ? said : reply.reason, reply.ok ? "ok" : "fail");
  loadRuns();
  refreshButtons();
  return reply.ok;
}

/** 자리를 끌어 옮긴다. 다른 자리와 너무 가까우면 빨갛게 보이고 놓아도 제자리로 돌아간다. */
function dragSpot(down, id, g) {
  down.preventDefault();
  const svg = $("#set-map"), at = (e) => new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse());
  const from = at(down), [u, v] = work.marks[id];
  let to = [u, v], close = false;
  g.setPointerCapture(down.pointerId);
  const move = (e) => {
    const p = at(e);
    to = [u + p.x - from.x, v + p.y - from.y];
    const why = whyNot(to[0], to[1], id);
    close = Boolean(why);
    g.setAttribute("transform", `translate(${to[0] - u} ${to[1] - v})`);
    g.classList.toggle("close", close);
    setSay(why, close ? "fail" : "");
  };
  g.addEventListener("pointermove", move);
  g.addEventListener("pointerup", async () => {
    g.removeEventListener("pointermove", move);
    if (Math.hypot(to[0] - u, to[1] - v) < 4) return;
    const spot = close ? null : await api("/api/job/spot", { u: to[0], v: to[1] });
    if (!spot || !spot.ok) {
      if (spot) setSay(spot.reason, "fail");
      paint();
      return;
    }
    await saveJob((j) => Object.assign(j.spots.find((s) => s.id === id), { x_mm: spot.x_mm, y_mm: spot.y_mm }), `${spotName(id)} 자리를 옮겼습니다`);
  }, { once: true });
}

function setMode(mode) {
  work.adding = work.adding === mode ? "" : mode;
  setSay({ add: "사진에서 놓을 곳을 누르세요. 여러 개를 이어서 누를 수 있고, 다시 누르면 끝납니다", move: "자리를 끌어서 옮기세요", remove: "지울 자리를 누르세요" }[work.adding] || "");
  paint();
}

function clickSpot(id) {
  if (work.adding === "move") return undefined;
  const s = spotOf(id);
  if (work.adding === "remove") {
    return saveJob((j) => {
      j.spots = j.spots.filter((x) => x.id !== id);
      j.items.forEach((i) => { i.spots = i.spots.filter((x) => x !== id); });
    }, `「${s.name}」 자리를 지웠습니다`);
  }
  if (!itemOf(work.chosen)) return setSay("먼저 오른쪽에서 물건을 고르세요", "fail");
  return toggleSpot(work.chosen, id);
}

function clickObject(o) {
  if (o.item) {
    work.chosen = o.item;
    return paint();
  }
  const input = document.querySelector(`[data-new="${o.n}"]`);
  if (input) input.select();
  return undefined;
}

/** 처음 보는 물건을 한꺼번에 보여 준다. 이름만 고치고 「모두 추가」를 누르면 된다. */
function drawNew() {
  const list = (work.view.objects || []).filter((o) => o.state === "unknown"), box = $("#set-new");
  box.hidden = !list.length;
  if (!list.length || list.map((o) => o.n).join() === box.dataset.shown) return;
  box.dataset.shown = list.map((o) => o.n).join();
  const used = work.job.items.map((i) => i.name);
  const all = el("button", { type: "button", className: "btn btn-primary", textContent: list.length > 1 ? `${list.length}개 모두 추가` : "추가" });
  all.addEventListener("click", () => addNew(list));
  box.replaceChildren(el("p", {}, el("strong", { textContent: `처음 보는 물건 ${list.length}개` }), all), ...list.map((o) => {
    const chip = el("span", { className: "chip" }), base = `${colorName(o.sample)} ${o.class_name}`;
    chip.style.background = o.shown;
    let name = base;
    for (let k = 2; used.includes(name); k += 1) name = `${base} ${k}`;
    used.push(name);
    const input = el("input", { value: name, maxLength: 16 });
    input.dataset.new = o.n;
    input.setAttribute("aria-label", "새 물건 이름");
    return el("label", {}, chip, input);
  }));
}

/** 새 물건을 등록하고, 비어 있는 자리를 앞에서부터 하나씩 준다. */
async function addNew(list) {
  if (state.busy || state.cont) return setSay("로봇이 일하는 중에는 바꿀 수 없습니다", "fail");
  const made = list.map((o) => ({ n: o.n, name: document.querySelector(`[data-new="${o.n}"]`).value, spot: "auto" }));
  $("#set-new").dataset.shown = "";
  const reply = await api("/api/job/add", { new: made });
  if (!reply.ok) return setSay(reply.reason, "fail");
  state.plan = null;
  work.chosen = reply.job.items.at(-1).id;
  await loadJob(reply);
  setSay(`${made.map((m) => m.name).join(", ")} 추가 완료`, "ok");
  loadOrders();
  refreshButtons();
  return undefined;
}

/** 물건을 자리에 넣거나 뺀다. 다른 물건이 쓰던 자리면 옮겨 온다. */
function toggleSpot(itemId, spotId) {
  const item = itemOf(itemId), has = item.spots.includes(spotId);
  work.chosen = itemId;
  return saveJob((j) => j.items.forEach((i) => {
    i.spots = i.spots.filter((x) => x !== spotId);
    if (i.id === itemId && !has) i.spots.push(spotId);
  }), has ? `${item.name}: ${spotName(spotId)}에서 뺐습니다` : `${item.name} → ${spotName(spotId)}`);
}

function colorName([l, a, b]) {
  if (l < 30 && Math.hypot(a, b) < 17 && b > 0) return "검정";
  if (Math.hypot(a, b) < 9) return l > 70 ? "흰색" : l < 30 ? "검정" : "회색";
  const hue = (Math.atan2(b, a) * 180) / Math.PI;
  return [[-60, "보라"], [15, "분홍"], [40, "빨강"], [68, "주황"], [105, "노랑"], [170, "초록"], [180, "청록"]].find(([top]) => hue < top && hue >= -75)?.[1] || (hue > 170 || hue < -110 ? "청록" : "파랑");
}

async function clickPhoto(e) {
  if (work.adding !== "add") return;
  const svg = $("#set-map"), p = new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse());
  const at = await api("/api/job/spot", { u: p.x, v: p.y });
  if (!at.ok) return setSay(at.reason, "fail");
  const n = Math.max(0, ...work.job.spots.map((s) => parseInt(s.name, 10) || 0)) + 1;
  await saveJob((j) => j.spots.push({ id: `s${Date.now()}`, name: `${n}번`, x_mm: at.x_mm, y_mm: at.y_mm }), `${n}번 자리를 만들었습니다`);
  guide();
}

function drawItems() {
  guide();
  drawNew();
  $("#set-items").replaceChildren(...work.job.items.map((i) => {
    const chip = el("span", { className: "chip" });
    chip.style.background = i.color;
    const name = el("input", { value: i.name, maxLength: 16 });
    name.setAttribute("aria-label", "물체 이름");
    name.addEventListener("change", () => saveJob((j) => { j.items.find((x) => x.id === i.id).name = name.value; }, "이름을 바꿨습니다"));
    const on = el("input", { type: "checkbox", checked: i.on });
    on.addEventListener("change", () => saveJob((j) => { j.items.find((x) => x.id === i.id).on = on.checked; }, on.checked ? `${i.name}: 옮깁니다` : `${i.name}: 옮기지 않습니다`));
    const drop = el("button", { type: "button", className: "x", textContent: "삭제", title: `${i.name} 삭제` });
    drop.addEventListener("click", (e) => { e.stopPropagation(); saveJob((j) => { j.items = j.items.filter((x) => x.id !== i.id); }, `「${i.name}」 삭제 완료`); });
    const li = el("li", { className: i.id === work.chosen ? "chosen" : "" }, chip, name, el("label", { className: "use" }, on, "옮기기"), drop,
      el("div", { className: i.spots.length ? "to" : "to none" }, el("span", { textContent: i.spots.length ? "놓을 자리" : "놓을 자리를 고르세요" }), ...work.job.spots.map((s) => {
        const owner = work.job.items.find((x) => x.spots.includes(s.id)), mine = owner && owner.id === i.id;
        const b = el("button", { type: "button", className: "pick", textContent: s.name, title: mine ? "누르면 뺍니다" : owner ? `지금은 ${owner.name} 자리. 누르면 옮겨 옵니다` : "누르면 이 자리에 놓습니다" });
        b.setAttribute("aria-pressed", String(Boolean(mine)));
        if (mine) b.style.background = i.color; else if (owner) b.classList.add("used");
        b.addEventListener("click", (e) => { e.stopPropagation(); toggleSpot(i.id, s.id); });
        return b;
      })));
    li.addEventListener("click", () => { if (work.chosen !== i.id) { work.chosen = i.id; [...$("#set-items").children].forEach((x) => x.classList.toggle("chosen", x === li)); guide(); drawMap($("#set-map"), true); } });
    return li;
  }));
}

async function look() {
  setSay("사진을 찍고 물체를 찾는 중입니다. 로봇은 움직이지 않습니다");
  const data = await busy("물체를 찾는 중", () => api("/api/job/look", {}));
  if (!data.ok) return setSay(data.reason, "fail");
  work.back = "scene";
  await loadJob(data);
  state.opResult = false;
  opIdle();
  const strange = work.view.objects.filter((o) => o.state === "unknown").length;
  setSay(strange ? `처음 보는 물건 ${strange}개를 찾았습니다. 이름을 확인하고 추가하세요` : `물체 ${work.view.objects.length}개를 찾았습니다`, "ok");
}

function setupLock(running) {
  $("#cal-go").disabled = $("#cal-check").disabled = running || state.readyFailed > 0;
  document.querySelectorAll(".set-side button, .set-side input").forEach((b) => { b.disabled = running; });
}

async function loadPick() {
  const data = await api("/api/target");
  if (data.ok && data.pick) $("#pick-how").value = data.pick;
}

// ---------- 위치 보정 ----------

/** 보정 네 단계 가운데 지금 할 것만 펼친다. 앞 단계는 끝난 표시를 한다. */
function calStep(n) {
  document.querySelectorAll(".cal-step").forEach((d) => {
    const k = Number(d.dataset.step);
    d.open = k === n;
    d.classList.toggle("done", k < n);
    d.classList.toggle("now", k === n);
  });
}

/** offset.json이 사진 좌표에 더하는 값. 서버 job.shift와 같은 식. */
function offsetAt(o, [x, y]) {
  const s = o.x0_mm == null ? 0 : x - o.x0_mm, q = o.y0_mm == null ? 0 : y - o.y0_mm;
  return ["dx", "dy"].map((k) => (o[`${k}_mm`] || 0) + (o[`${k}_per_x`] || 0) * s + (o[`${k}_per_y`] || 0) * q);
}

/** 짝들로 만든 보정이 seen 자리에 더할 값. 다섯 개부터는 자리에 따라 달라지는 1차식, 그 전에는 평균. 서버 job.fit_offset과 같은 식. */
function guessAt(pairs, seen) {
  const n = pairs.length, avg = (f) => pairs.reduce((a, p) => a + f(p), 0) / n;
  const mx = avg((p) => p.seen[0]), my = avg((p) => p.seen[1]);
  let sxx = 0, sxy = 0, syy = 0;
  if (n >= 5) for (const p of pairs) { const x = p.seen[0] - mx, y = p.seen[1] - my; sxx += x * x; sxy += x * y; syy += y * y; }
  const det = sxx * syy - sxy * sxy;
  return [0, 1].map((k) => {
    const d = avg((p) => p.robot[k] - p.seen[k]);
    if (!det) return d;
    let a = 0, b = 0;
    for (const p of pairs) { const e = p.robot[k] - p.seen[k] - d; a += (p.seen[0] - mx) * e; b += (p.seen[1] - my) * e; }
    return d + ((syy * a - sxy * b) / det) * (seen[0] - mx) + ((sxx * b - sxy * a) / det) * (seen[1] - my);
  });
}

/** 물체 중심에서 X, Y로 얼마나 빗나가는지: old는 지금 쓰는 보정, next는 새로 재는 보정(다 재기 전에는 앞 자리들만으로 미리 맞혀 본 값). */
function misses(data) {
  const pairs = data.pairs || [], done = Boolean(data.result) && pairs.length >= (data.points || []).length;
  return pairs.map((p, i) => {
    const off = (add) => add && [0, 1].map((k) => p.seen[k] + add[k] - p.robot[k]);
    const known = done ? pairs.filter((_, j) => j !== i) : pairs.slice(0, i);
    return { old: data.now && !data.saved ? off(offsetAt(data.now, p.seen)) : null, next: known.length ? off(guessAt(known, p.seen)) : null };
  });
}

const signed = (v) => `${v > 0 ? "+" : v < 0 ? "−" : ""}${Math.abs(v).toFixed(1)}`;
const xyText = (m) => (m ? `X ${signed(m[0])}, Y ${signed(m[1])}` : "-");

function drawCalib(data) {
  const svg = $("#cal-map"), [w, h] = work.size || [1280, 1024], n = (data.pairs || []).length;
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  svg.replaceChildren();
  svgAdd(svg, "image", { href: `/api/image/scene?t=${Date.now()}`, width: w, height: h });
  const miss = misses(data);
  (data.points || []).forEach((p, i) => {
    const done = i < n, now = i === n && work.calMoving;
    svgAdd(svg, "circle", { cx: p.u, cy: p.v, r: 62, fill: done ? "#1d7a43" : now ? "#1b1b19" : "rgba(27,27,25,0.7)", stroke: "#fff", "stroke-width": 5 });
    const m = done && miss[i] && (miss[i].next || miss[i].old), lines = m ? [`X ${signed(m[0])}`, `Y ${signed(m[1])}`] : [done ? `${p.error} mm` : now ? "가는 중" : `${i + 1}번`];
    lines.forEach((line, k) => svgAdd(svg, "text", { x: p.u, y: p.v + (lines.length > 1 ? -6 + k * 34 : 13), "text-anchor": "middle", class: "cal-num", fill: "#fff" }, line));
  });
}

const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length;

function showCalib(data) {
  drawCalib(data);
  $("#cal-result").hidden = $("#cal-save").hidden = !data.result;
  if (!data.result) return;
  const now = data.before, next = data.result.error_mm;
  $("#cal-result").replaceChildren(...[["지금 보정", now], ["새 보정", next]].map(([name, e]) => el("p", {}, el("span", { textContent: name }), el("strong", { textContent: `평균 ${mean(e).toFixed(1)} mm` }), el("span", { textContent: `최대 ${Math.max(...e).toFixed(1)} mm` }))));
  const table = el("table", { className: "cal-table" }), miss = misses(data);
  table.append(el("tr", {}, ...["자리", "지금 보정 (mm)", "새 보정 (mm)", "새 보정 거리"].map((x) => el("th", { textContent: x }))), ...data.pairs.map((p, i) => el("tr", {}, ...[`${i + 1}번`, miss[i].old ? xyText(miss[i].old) : `${now[i].toFixed(1)}`, xyText(miss[i].next), miss[i].next ? `${Math.hypot(...miss[i].next).toFixed(1)} mm` : "-"].map((x) => el("td", { textContent: x })))));
  table.append(el("caption", { textContent: "테이프 중심에서 빗나가는 거리. X +는 사진 위쪽, Y +는 사진 왼쪽입니다" }));
  $("#cal-result").append(table);
  const renewed = data.now && data.now.center !== "top" && mean(next) < 2;  // 중심 재는 방법이 바뀐 뒤 첫 보정은 옛 값보다 조금 못해 보여도 저장해야 한다
  const good = data.result.n >= 6 && (renewed || mean(next) < mean(now)) && Math.max(...next) < 6;
  $("#cal-save").disabled = !good || !state.real || Boolean(data.saved);
  $("#cal-msg").textContent = data.saved ? "새 보정 값을 쓰고 있습니다. 4번에서 실제로 맞는지 확인하세요" : !state.real ? "연습 모드는 순서를 익히는 용도입니다. 그림으로 만든 장면이라 값은 저장하지 않습니다" : !good ? "새 값이 더 낫지 않습니다. 그대로 두고, 테이프가 흔들리지 않았는지 본 뒤 다시 해 보세요" : "새 값이 더 정확합니다. 아래에서 저장하세요";
}

const DOING = ["테이프 위로 가는 중", "집으러 내려가는 중", "집어서 들어 올리는 중", "새 자리 위로 옮기는 중", "내려놓는 중", "놓고 올라오는 중"];

/** 로봇이 지금 하는 일 한마디. 서버의 stage와 where에서 만든다. */
function doing(s, moving) {
  if (!moving) return { 촬영: "사진 찍는 중", 검출: "사진에서 테이프를 찾는 중" }[s.stage] || "위치를 계산하는 중";
  const m = /^경유점 (\d)/.exec(s.where || "");
  if (m) return DOING[m[1] - 1];
  if (/^홈 포즈로/.test(s.where || "")) return "사진 찍는 자리로 돌아가는 중";
  return s.where === "로봇 연결" || s.where === "그리퍼 연결" ? "로봇에 연결하는 중" : "안전한 길을 확인하는 중";
}

async function runCalib(check) {
  if (!(await confirmDialog(`로봇이 약 ${check ? 2 : 5}분 동안 움직입니다`, "테이프 하나를 여러 곳에 옮기며 사진을 찍습니다.", ["비상정지에 손을 올린 사람이 있습니다", "로봇 주변에 아무도 없습니다", "작업대에 테이프가 하나만 있습니다"], "네, 시작합니다"))) return;
  const began = Date.now();
  let step = "", ended = false, moving = false;
  const tick = setInterval(async () => {
    const s = await api("/api/state");
    if (ended || !s.ok || !s.busy) return;
    const sec = Math.round((Date.now() - began) / 1000);
    $("#cal-now").textContent = `${step ? `${step} · ` : ""}${doing(s, moving)} · ${Math.floor(sec / 60)}분 ${sec % 60}초째`;
  }, 700);
  const say = (text, bad = false) => {  // 큰 제목에도 같이 적어, 멈췄는데 가는 중으로 보이지 않게 한다
    ended = ended || bad;
    $("#cal-msg").textContent = $("#cal-now").textContent = text;
    $("#cal-now").classList.toggle("stopped", bad);
    if (bad) document.querySelectorAll("#cal-map text").forEach((t) => { if (t.textContent === "가는 중") t.textContent = "멈춤"; });
  };
  calStep(check ? 4 : 2);
  state.cont = true;
  state.stopAsked = false;
  try {
    for (let i = 0; i < 12; i += 1) {
      say(i ? "방금 놓은 자리를 재는 중입니다" : "테이프를 찾는 중입니다");
      moving = false;
      const seen = await busy("사진으로 재는 중", () => api("/api/calib/measure", { first: i === 0, check }));
      if (!seen.ok) return say(`멈췄습니다: ${seen.reason}`, true);
      work.calMoving = !seen.done;
      showCalib(seen);
      if (seen.done && check) return say(`3곳에서 평균 ${mean(seen.pairs.map((p) => p.error)).toFixed(1)} mm, 최대 ${Math.max(...seen.pairs.map((p) => p.error)).toFixed(1)} mm 빗나갑니다. ${Math.max(...seen.pairs.map((p) => p.error)) < 4 ? "이대로 쓰면 됩니다. 다음은 물건·칸 설정입니다" : "2번부터 다시 보정하세요"}`);
      if (seen.done) { calStep(3); $("#cal-now").textContent = `${seen.pairs.length}곳을 모두 쟀습니다. 오른쪽에서 저장하세요`; return undefined; }
      if (state.stopAsked) return say("정지했습니다. 다시 하려면 처음부터 시작하세요");
      const last = seen.pairs[seen.pairs.length - 1];
      step = `${seen.pairs.length + 1} / ${seen.points.length}번`;
      say(`${last ? `${seen.pairs.length}번: 지금 보정이면 ${last.error} mm${seen.pairs.length > 1 ? `, 새 보정이면 ${Math.hypot(...misses(seen)[seen.pairs.length - 1].next).toFixed(1)} mm` : ""} 빗나갑니다. ` : ""}${seen.pairs.length + 1} / ${seen.points.length}번으로 옮기는 중입니다`);
      moving = true;
      const moved = await busy("다음 자리로 옮기는 중", () => api("/api/calib/move", { confirm: true, estop_ok: true }));
      if (!moved.ok) return say(`멈췄습니다: ${moved.reason}`, true);
      if (state.stopAsked) return say("정지했습니다. 다시 하려면 처음부터 시작하세요");
    }
  } finally {
    ended = true;
    clearInterval(tick);
    state.cont = false;
    work.calMoving = false;
    refreshButtons();
  }
  return undefined;
}

// ---------- 촬영 자세 옮기기 ----------

const homeMove = [0, 0];  // 베이스 X, Y(mm). 사진 위쪽이 +X, 오른쪽이 -Y다

function showHomeMove() {
  const [x, y] = homeMove, parts = [];
  if (y) parts.push(`${y < 0 ? "오른쪽" : "왼쪽"} ${Math.abs(y)} mm`);
  if (x) parts.push(`${x > 0 ? "위" : "아래"} ${Math.abs(x)} mm`);
  if ($("#move-turn").checked) parts.push("타공판에 맞춰 돌리기");
  $("#move-sum").textContent = parts.join(", ") || "아직 정하지 않았습니다";
  document.querySelectorAll('.arrows [data-move^="0,"]').forEach((b) => { b.disabled = $("#move-turn").checked; });  // 왼쪽·오른쪽. 팔이 돌아야 가므로 똑바로 맞추기와 같이 할 수 없다
  $("#move-turn").disabled = y !== 0;
  $("#move-go").disabled = !parts.length || state.busy || state.cont;
}

/** 타공판 밖으로 걸친 칸이 있으면 어느 칸을 어느 쪽으로 옮길지. */
function offPlate(off) {
  const by = {};
  (off || []).forEach((o) => { (by[o.to] = by[o.to] || []).push(o.name); });
  return Object.entries(by).map(([to, names]) => `. ${names.join(", ")} 칸이 타공판 끝에 걸립니다. 「물건·칸 설정」에서 ${to}으로 옮기세요`).join("").replaceAll("위으로", "위로").replaceAll("아래으로", "아래로");
}

async function floorDone(data, said) {
  const t = data.tilt, plate = t == null ? "" : Math.abs(t) < 1 ? `. 사진이 똑바릅니다(기울기 ${Math.abs(t)}°)` : `. 아직 ${Math.abs(t)}° 기울었습니다`;
  const text = data.ok ? said + plate + (data.level && data.level.fixed ? `. 카메라 기울기 ${data.level.lean}°를 계산에 반영했습니다. 위치 보정을 다시 하세요` : "") : data.reason;
  $("#move-sum").textContent = $("#cal-msg").textContent = text + offPlate(data.off);
  await loadJob(data.ok ? data : undefined);
  await loadReadiness();
  drawCalib({});
  if (data.ok && !data.moved) calStep(2);
}

async function moveHome() {
  if (!(await confirmDialog("촬영 자세를 옮깁니다", `${$("#move-sum").textContent}. 로봇이 천천히 움직인 뒤 빈 작업대를 찍습니다.`, ["작업대가 완전히 비어 있습니다", "비상정지에 손을 올린 사람이 있습니다", "펜던트에서 브리지 스크립트를 실행했습니다"], "네, 옮깁니다"))) return;
  const [dx, dy] = homeMove;
  const data = await busy("촬영 자세를 옮기는 중", () => api("/api/home/nudge", { dx, dy, straight: $("#move-turn").checked, confirm: true, estop_ok: true }));
  if (data.moved) { homeMove.fill(0); $("#move-turn").checked = false; }
  const mm = data.mm || [0, 0], did = [];
  if (mm[1]) did.push(`${mm[1] < 0 ? "오른쪽" : "왼쪽"} ${Math.abs(mm[1])} mm`);
  if (mm[0]) did.push(`${mm[0] > 0 ? "위" : "아래"} ${Math.abs(mm[0])} mm`);
  if (data.turn) did.push(`팔 각도 ${Math.abs(data.turn)}° 돌림`);
  await floorDone(data, `옮겼습니다: ${did.join(", ")}${data.tilt_before == null ? "" : ` (옮기기 전 기울기 ${Math.abs(data.tilt_before)}°)`}`);
  $("#move-look").hidden = !data.moved;
  if (data.moved) document.querySelectorAll("#move-look img").forEach((i) => { i.src = `/api/image/${i.dataset.shot}?t=${Date.now()}`; });
}

// ---------- 속도 ----------

const SPEED_ASK = 50;  // 이보다 빠르게 올릴 때는 한 번 확인한다

function showSpeed(v) {
  if (v == null) return;
  work.speed = v;
  $("#speed-in").value = $("#ws-speed").value = v;
  showSum();
}

/** 속도를 바꾼다. 지금보다 빠르고 SPEED_ASK를 넘으면 한 번 확인한다. 움직이는 중에는 바꾸지 않는다. */
async function setSpeed(want) {
  const v = Math.round(Math.max(10, Math.min(100, Number(want) || work.speed)));
  if (v === work.speed) return showSpeed(v);
  if (state.busy || state.cont) { showSpeed(work.speed); return showAlarm("로봇이 움직이는 중에는 속도를 바꿀 수 없습니다. 정지한 뒤 바꾸세요."); }
  if (state.real && v > work.speed && v > Math.max(SPEED_ASK, work.speedOk || 0) && !(await confirmDialog(`속도를 ${v} mm/s로 올립니다`, `지금은 ${work.speed} mm/s입니다. 다음 이동부터 빨라집니다.`, ["비상정지에 손을 올린 사람이 있습니다", "바꾼 뒤 첫 한 개는 지켜봅니다"], "올리기"))) return showSpeed(work.speed);
  const data = await api("/api/speed", { speed: v });
  if (data.ok) { state.plan = null; work.speedOk = Math.max(work.speedOk || 0, v); }
  showSpeed(data.ok ? data.speed : work.speed);
  return refreshButtons();
}

// ---------- 작업자 설정: 옮길 때 높이와 속도 ----------

/** 접어 둔 버튼에 지금 값만 한 줄로 보인다. */
function showSum() {
  const c = work.carry;
  $("#ws-sum").textContent = [work.speed && `${work.speed} mm/s`, c && (c.auto ? "높이 자동" : `높이 ${c.height_mm} mm`)].filter(Boolean).join(" · ");
}

function showCarry(c) {
  if (!c.ok) return;
  work.carry = c;
  const mm = (v) => (v ? `${Number(v).toFixed(1)} mm` : "—");
  const here = c.items.filter((i) => i.here), rows = here.length ? here : c.items;
  $("#ws-items").replaceChildren(...rows.slice(0, 6).map((i) => el("tr", {}, el("td", { textContent: i.name }), el("td", { className: "num", textContent: mm(i.seen_mm) }), el("td", { className: "num", textContent: mm(i.known_mm) }))));
  $("#ws-auto").checked = c.auto;
  $("#ws-spare").value = c.spare_mm;
  $("#ws-height").value = c.height_mm;
  $("#ws-spare").disabled = !c.auto;
  $("#ws-height").disabled = c.auto;
  $("#ws-hand").classList.toggle("off", c.auto);
  $("#ws-open-go").checked = c.open_go;
  $("#ws-ahead").checked = c.ahead;
  $("#ws-flat").checked = c.flat;
  const low = !c.auto && c.top_mm !== null && c.now_mm > c.height_mm;
  $("#ws-now").textContent = c.top_mm === null ? `사진이 없거나 높이를 모르는 물건이 있으면 원래 높이(${c.normal_mm} mm)로 옮깁니다.`
    : `가장 높은 곳 ${c.top_mm} mm → 작업대에서 ${c.now_mm} mm로 이동.${low ? " 물건에 닿지 않게 올렸습니다." : ""}${c.saved_s >= 0.5 ? ` 한 개에 약 ${Math.round(c.saved_s)}초 줄어듭니다.` : ""}`;
  showSum();
}

const loadCarry = async () => showCarry(await api("/api/carry"));

async function saveCarry(change) {
  if (state.busy || state.cont) { showCarry(work.carry); return showAlarm("로봇이 움직이는 중에는 바꿀 수 없습니다. 정지한 뒤 바꾸세요."); }
  const lower = change.auto === true || (change.height_mm && change.height_mm < work.carry.height_mm);
  if (state.real && lower && !work.lowOk && !(await confirmDialog("물건을 낮게 들고 옮깁니다", "사진에 보이는 가장 높은 물건을 기준으로 잡습니다. 사진 밖에 있는 물건은 모릅니다.", ["검은 테두리 둘레 10 cm 안의 공구와 약통을 치웠습니다", "비상정지에 손을 올린 사람이 있고, 첫 한 개는 지켜봅니다"], "낮게 옮기기"))) return showCarry(work.carry);
  const data = await api("/api/carry/save", change);
  if (data.ok) { state.plan = null; if (lower) work.lowOk = true; }
  showCarry(data.ok ? data : work.carry);
  return refreshButtons();
}

function wireCarry() {
  const open = (yes) => { $("#ws").hidden = !yes; $("#ws-open").setAttribute("aria-expanded", String(yes)); if (yes) loadCarry(); };
  $("#ws-open").addEventListener("click", () => open($("#ws").hidden));
  $("#ws-shut").addEventListener("click", () => open(false));
  document.querySelectorAll("[data-ws]").forEach((b) => b.addEventListener("click", () => {
    document.querySelectorAll("[data-ws]").forEach((x) => x.setAttribute("aria-pressed", String(x === b)));
    document.querySelectorAll("[data-ws-page]").forEach((p) => { p.hidden = p.dataset.wsPage !== b.dataset.ws; });
  }));
  $("#ws-auto").addEventListener("change", (e) => saveCarry({ auto: e.target.checked }));
  $("#ws-spare").addEventListener("change", (e) => saveCarry({ spare_mm: Number(e.target.value) }));
  $("#ws-height").addEventListener("change", (e) => saveCarry({ height_mm: Number(e.target.value) }));
  $("#ws-open-go").addEventListener("change", (e) => saveCarry({ open_go: e.target.checked }));
  $("#ws-flat").addEventListener("change", async (e) => {  // 켤 때마다 한 번 둘레를 확인받는다
    const on = e.target.checked;
    if (on && !(await confirmDialog("사진 밖을 평지로 봅니다", "사진에 안 보이는 곳은 앱이 검사하지 않습니다. 물건이 있으면 그리퍼가 부딪힙니다.", ["사진에 보이는 작업대 둘레 10 cm 안에 아무것도 없습니다", "둘레 바닥이 작업대와 같은 높이입니다"], "평지로 보기"))) { e.target.checked = false; return; }
    saveCarry({ flat: on });
  });
  $("#ws-ahead").addEventListener("change", (e) => saveCarry({ ahead: e.target.checked }));
  $("#ws-speed").addEventListener("change", (e) => setSpeed(e.target.value));
  loadCarry();
}

// ---------- 관리자 ----------

const RESULT = (r) => (!r.ok ? ["fail", "멈춤"] : r.seen === null ? ["info", "확인 전"] : r.seen ? ["ok", "성공"] : ["fail", "실패"]);

function resultMark(r) {
  const [kind, text] = RESULT(r);
  return el("span", { className: `status ${kind}` }, icon(STATUS_ICON[kind]), text);
}

/** 기록을 엑셀에서 열리는 csv로 내려받는다. */
function saveRuns() {
  const cell = (v) => `"${String(v).replaceAll('"', '""')}"`;
  const rows = [["시각", "물건", "놓은 자리", "결과", "걸린 시간(초)", "이유"], ...(work.runs || []).map((r) => [r.time, r.item, r.slot, RESULT(r)[1], r.seconds, r.reason.split("\n")[0]])];
  const a = el("a", { href: URL.createObjectURL(new Blob([`\ufeff${rows.map((r) => r.map(cell).join(",")).join("\r\n")}`], { type: "text/csv" })), download: "cycles.csv" });
  a.click();
  URL.revokeObjectURL(a.href);
}

async function loadRuns() {
  const data = await api("/api/runs");
  if (!data.ok) return;
  const card = (label, value, color = "") => {
    const box = el("div", { className: "count" }, el("span", { textContent: label }), el("strong", { textContent: value }));
    if (color) box.style.setProperty("--mark", color);
    return box;
  };
  const colorOf = (n) => ((work.job && work.job.items.find((i) => i.name === n)) || {}).color || "#9aa7af";
  const cards = () => Object.entries(data.counts).map(([n, c]) => card(n, `${c}개`, colorOf(n)));
  const rate = data.checked ? `${Math.round((100 * data.right) / data.checked)}%` : "—";
  $("#op-counts").replaceChildren(...cards());
  $("#op-takt").textContent = data.average_s === null ? "—" : `${data.average_s}초`;
  $("#op-right").textContent = rate;
  const why = {};
  data.runs.filter((r) => r.reason).forEach((r) => { const k = r.seen === false ? r.reason.split(":")[0] : /정지/.test(r.reason) ? "사람이 정지" : "로봇 멈춤"; why[k] = (why[k] || 0) + 1; });
  $("#mg-why").replaceChildren(...(Object.keys(why).length ? Object.entries(why).sort((a, b) => b[1] - a[1]).map(([k, n]) => el("li", {}, el("span", { textContent: k }), el("strong", { textContent: `${n}번` }))) : [el("li", { textContent: "없음" })]));
  work.runs = data.runs;
  if (state.cont && !ordersNow()) work.done = data.runs.filter((r) => r.n > (work.firstRun || 0) && r.ok && r.seen !== false && work.job && work.job.spots.some((x) => x.id === r.spot)).length;  // 놓은 뒤 확인에 실패한 것은 뺀다
  $("#mg-cards").replaceChildren(card("전체", `${data.runs.length}회`), ...cards(), card("정확도", rate), card("평균 택타임", data.average_s === null ? "—" : `${data.average_s}초`));
  $("#mg-runs").replaceChildren(...(data.runs.length ? [...data.runs].reverse().map((r) => el("tr", {},
    el("td", { textContent: r.time }), el("td", { textContent: r.item || "—" }), el("td", { textContent: r.slot || "—" }),
    el("td", {}, resultMark(r)),
    el("td", { className: "num", textContent: `${r.seconds.toFixed(1)}초` }), whyCell(r)))
    : [el("tr", {}, el("td", { colSpan: 6, className: "empty", textContent: "아직 옮긴 물체가 없습니다." }))]));
}

/** 「멈춘 이유」 칸. 오류 모음에 남은 줄이면 그때 사진을 여는 단추를 붙인다. */
function whyCell(r) {
  const cell = el("td", { className: "why", textContent: r.reason.split("\n")[0] });
  if (r.err) {
    const go = el("button", { type: "button", className: "btn", textContent: "사진" });
    go.addEventListener("click", () => errorOpen(r.err));
    cell.append(go);
  }
  return cell;
}

// ---------- 시작 ----------

function wireWork() {
  for (const id of ["#app-stop", "#op-stop"]) $(id).addEventListener("click", stop);
  $("#op-start").addEventListener("click", startWork);
  $("#see-jaws").checked = localStorage.getItem("see-jaws") === "1";
  $("#see-jaws").addEventListener("change", () => { localStorage.setItem("see-jaws", $("#see-jaws").checked ? "1" : "0"); paint(); });
  $("#op-shut").addEventListener("click", () => {  // 읽은 안내를 치운다. 멈춘 이유는 「작업 기록」에 남는다
    state.opResult = false;
    opIdle();
  });
  $("#op-restart").addEventListener("click", restartWork);
  $("#op-more").addEventListener("click", () => confirmDialog("엔지니어에게 보여 줄 내용", work.detail, [], "닫기"));
  document.querySelectorAll("[data-view]").forEach((b) => b.addEventListener("click", () => showView(b.dataset.view)));
  document.querySelectorAll("[data-sub]").forEach((b) => b.addEventListener("click", () => showSub(b.dataset.sub)));
  $(".tabs").addEventListener("keydown", (e) => {  // 좌우 화살표로 탭 이동
    const step = { ArrowRight: 1, ArrowLeft: -1 }[e.key];
    if (!step) return;
    const next = VIEWS[(VIEWS.indexOf(document.activeElement.dataset.view) + step + VIEWS.length) % VIEWS.length];
    showView(next);
    $(`#tab-${next}`).focus();
  });
  window.addEventListener("hashchange", () => showView(location.hash.slice(1)));
  window.addEventListener("twin-at", (e) => { if (!state.real && state.busy) setStep(e.detail ? stepFrom("", `경유점 ${e.detail}`) : work.step >= 4 ? 5 : 2); });
  $("#full").addEventListener("click", () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen()));
  document.addEventListener("fullscreenchange", () => { $("#full").textContent = document.fullscreenElement ? "전체 화면 끝" : "전체 화면"; });
  document.querySelectorAll("[data-move]").forEach((b) => b.addEventListener("click", () => {
    b.dataset.move.split(",").forEach((v, i) => { homeMove[i] = Math.max(-20, Math.min(20, homeMove[i] + Number(v))); });
    showHomeMove();
  }));
  $("#move-turn").addEventListener("change", showHomeMove);
  $("#move-go").addEventListener("click", moveHome);
  $("#floor-go").addEventListener("click", async () => {
    if (await confirmDialog("빈 작업대를 다시 찍습니다", "로봇은 움직이지 않습니다.", ["작업대가 완전히 비어 있습니다"], "찍기")) await floorDone(await busy("빈 작업대를 찍는 중", () => api("/api/floor/new", {})), "빈 작업대를 다시 찍었습니다");
  });
  $("#cal-go").addEventListener("click", () => runCalib(false));
  $("#cal-check").addEventListener("click", () => runCalib(true));
  $("#cal-save").addEventListener("click", async () => {
    const data = await api("/api/calib/save", {});
    if (!data.ok) { $("#cal-msg").textContent = data.reason; return; }
    showCalib(data);
    calStep(4);
    loadReadiness();
    loadJob();
  });
  $("#mg-save").addEventListener("click", saveRuns);
  $("#set-map").addEventListener("click", clickPhoto);
  ["pointermove", "pointerleave"].forEach((n) => $("#set-map").addEventListener(n, ghost));
  $("#set-look").addEventListener("click", look);
  $("#set-spot").addEventListener("click", () => setMode("add"));
  $("#set-move").addEventListener("click", () => setMode("move"));
  $("#set-unspot").addEventListener("click", () => setMode("remove"));
  document.querySelectorAll("[data-back]").forEach((b) => b.addEventListener("click", () => { work.back = b.dataset.back; paint(); }));
  api("/api/state").then((s) => showSpeed(s.speed));
  $("#speed").addEventListener("submit", (e) => { e.preventDefault(); $("#speed-in").blur(); });  // 값이 바뀌면 change가 저장한다
  $("#speed-in").addEventListener("change", (e) => setSpeed(e.target.value));
  wireCarry();
  document.querySelectorAll("[data-add]").forEach((b) => b.addEventListener("click", () => setSpeed(work.speed + Number(b.dataset.add))));
  $("#cal-skip").addEventListener("click", () => calStep(2));
  $("#cal-next").addEventListener("click", () => showSub("set"));
  $("#set-done").addEventListener("click", () => showView("operator"));
  document.querySelectorAll(".cal-step > summary").forEach((s) => s.addEventListener("click", (e) => {  // 한 번에 하나만 펼친다
    e.preventDefault();
    const d = s.parentElement;
    document.querySelectorAll(".cal-step").forEach((x) => { x.open = x === d && !d.open; });
  }));
  $("#set-reset").addEventListener("click", async () => {
    if (!(await confirmDialog("처음 설정으로 되돌립니다", "추가한 물체와 자리가 사라집니다. 지금 설정은 파일로 남습니다.", [], "되돌리기"))) return;
    const data = await api("/api/job/reset", {});
    if (!data.ok) return setSay(data.reason, "fail");
    await loadJob(data);
    await saveJob(() => {}, "처음 설정으로 되돌렸습니다");
  });
  $("#set-column").addEventListener("click", async () => {
    const data = await api("/api/job/column", {});
    if (!data.ok) return setSay(data.reason, "fail");
    await loadJob(data);
    return setSay("오른쪽에 1·2·3번 칸을 만들고, 사진에 보이는 물건부터 한 칸씩 배정했습니다", "ok");
  });
  showView(location.hash.slice(1));
  showSub("set");
  wireOrder();
  loadJob().then(loadRuns);
  pollRun();
}
