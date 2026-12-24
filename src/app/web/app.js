"use strict";
// 픽앤플레이스 앱 화면. 서버(app.py)의 /api/만 부른다. 로봇을 움직이는 요청은 확인 창을 거친 뒤에만 보낸다.

const $ = (selector, root = document) => root.querySelector(selector);
const STATUS_TEXT = { ok: "통과", fail: "실패", warn: "경고" };
const STATUS_ICON = { ok: "i-ok", fail: "i-fail", warn: "i-warn", info: "i-wait" };
const STAGE_NAMES = ["촬영", "검출", "좌표변환", "경로", "동작"];

const state = { real: false, busy: false, plan: null, readyFailed: 0 };
const SVG_NS = "http://www.w3.org/2000/svg";
const CLASS_COLORS = ["#0f6c80", "#7a4fb3", "#9a5b00", "#2f7d32"];

// ---------- 공통 ----------

function icon(name) {
  const svg = document.createElementNS(SVG_NS, "svg");
  svg.setAttribute("class", "ic");
  svg.setAttribute("aria-hidden", "true");
  const use = document.createElementNS(SVG_NS, "use");
  use.setAttribute("href", `#${name}`);
  svg.append(use);
  return svg;
}

function el(tag, props = {}, ...children) {
  const node = document.createElement(tag);
  Object.assign(node, props);
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

async function api(path, body) {
  const options = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  let response;
  try {
    response = await fetch(path, options);
  } catch {
    return { ok: false, reason: "앱 서버에 연결하지 못했습니다. 터미널에서 python app.py가 켜져 있는지 확인하세요." };
  }
  try {
    return await response.json();
  } catch {
    return { ok: false, reason: `서버 응답을 읽지 못했습니다 (HTTP ${response.status}).` };
  }
}

/** 알림 상자: kind = ok | fail | warn | info. detail은 접어 둔 「자세히」에 들어간다. */
function notice(box, kind, title, body = "", detail = "") {
  box.className = `notice ${kind}`;
  box.tabIndex = -1;
  box.replaceChildren(icon(STATUS_ICON[kind]), el("p", { className: "notice-title", textContent: title }));
  if (body) box.append(el("p", { className: "notice-body", textContent: body }));
  if (detail) box.append(el("details", {}, el("summary", { textContent: "자세히 (오류 원문)" }), el("pre", { textContent: detail })));
  box.hidden = false;
}

/** 점검 문구의 `코드`를 <code>로 바꾼 노드 목록. */
function withCode(text) {
  return text.split("`").map((part, i) => (i % 2 ? el("code", { textContent: part }) : part));
}

/** 끈 버튼은 포커스를 잃는다. 끝난 뒤 그 버튼이 다시 켜졌으면 돌려주고, 아니면 지금 화면의 알림으로 옮긴다. */
function restoreFocus(back) {
  if (back instanceof HTMLElement && back.isConnected && back !== document.body && !back.disabled && !back.closest("[hidden]")) {
    back.focus();
    return;
  }
  const box = document.querySelector('.panel:not([hidden]) .notice:not([hidden])');
  if (box) box.focus();
}

/** 실행 중에는 모든 동작 버튼을 끄고 위 상태 줄에 무엇을 하는지 띄운다. */
async function busy(text, work) {
  const back = document.activeElement;
  state.busy = true;
  $("#busy-text").textContent = text;
  $("#busy").hidden = false;
  document.body.setAttribute("aria-busy", "true");
  refreshButtons();
  try {
    return await work();
  } finally {
    state.busy = false;
    $("#busy").hidden = true;
    document.body.removeAttribute("aria-busy");
    refreshButtons();
    setTimeout(() => restoreFocus(back), 0);  // 호출한 쪽이 알림을 다 쓴 뒤에 포커스를 옮긴다
  }
}

function confirmDialog(title, text, items, okLabel) {
  const dialog = $("#confirm");
  const opener = document.activeElement;
  $("#confirm-title").textContent = title;
  $("#confirm-text").textContent = text;
  $("#confirm-list").replaceChildren(...items.map((item) => el("li", { textContent: item })));
  $("#confirm-ok").textContent = okLabel;
  dialog.returnValue = "";
  dialog.showModal();
  return new Promise((resolve) => {
    dialog.addEventListener("close", () => {
      if (opener instanceof HTMLElement) opener.focus();
      resolve(dialog.returnValue === "ok");
    }, { once: true });
  });
}

// ---------- 카메라 연결 유지 ON/OFF  ----------
async function loadCamera() {
  const data = await api("/api/camera");
  const label = $("#cam-state");
  if (!label) return;
  if (!data.ok) { label.textContent = `(${data.reason || "상주 프로그램 없음"})`; return; }
  $("#cam-keep").checked = Boolean(data.keep);
  label.textContent = data.error ? `(${data.error})` : data.connected ? "(연결됨)" : data.found ? "(찾음 · 찍을 때만 연결)" : "(카메라 없음)";
}

// ---------- 회별 시간 기록 표  ----------
async function loadTiming() {
  const data = await api("/api/timing");
  const t = $("#timing-table");
  if (!t || !data.ok) return;
  const cell = "border:1px solid #ccc;padding:3px 8px;text-align:right";
  const head = ["#", "시각", ...data.cols].map((c) => `<th style="${cell};text-align:center">${c}</th>`).join("");
  const body = data.rows.map((r, i) => `<tr><td style="${cell}">${i + 1}</td><td style="${cell}">${r["시각"]}</td>` +
    data.cols.map((c) => `<td style="${cell}">${r[c] ? r[c].toFixed(1) : "-"}</td>`).join("") + "</tr>").join("");
  let avg = "";
  if (data.rows.length > 1) {
    avg = `<tr><td style="${cell}" colspan="2"><b>평균</b></td>` + data.cols.map((c) => {
      const v = data.rows.map((r) => r[c]).filter((x) => x > 0);
      return `<td style="${cell}"><b>${v.length ? (v.reduce((a, b) => a + b, 0) / v.length).toFixed(1) : "-"}</b></td>`;
    }).join("") + "</tr>";
  }
  t.innerHTML = `<tr>${head}</tr>` + (body || `<tr><td style="${cell}" colspan="${data.cols.length + 2}">기록이 없습니다</td></tr>`) + avg;
}

// ---------- 연속 모드  ----------
// 촬영 → (확인 창) 동작 → 다시 촬영 … 을 목표 물체가 없을 때까지 되풀이한다. 매 회 「동작」 확인 창은 그대로 뜬다.
async function continuous() {
  if (!$("#estop").checked) { window.alert("먼저 「비상정지 버튼 옆에 사람이 있고…」 칸에 체크하세요."); return; }
  const ok = await confirmDialog("연속으로 옮깁니다", "확인을 누르면 목표 물체가 없을 때까지 촬영 → 동작을 묻지 않고 되풀이합니다.",
    ["놓을 곳 두 자리를 비워 두었습니다 (시작할 때 놓을 곳 기록을 비웁니다)", "로봇 주변에 아무도 없습니다", "멈추려면 펜던트 비상정지 또는 「정지」"], "연속 시작");
  if (!ok) return;
  await api("/api/slots/reset", {});
  state.cont = true;
  state.stopAsked = false;
  try {
    for (let i = 0; i < 10; i++) {
      if (state.stopAsked) break;  // 「정지」를 누르면 다음 촬영으로도 가지 않는다
      state.plan = null;
      await prepare();
      if (!state.plan || !state.plan.ok) break;  // 목표 물체 없음이나 경로 실패면 멈춘다(이유는 알림 상자)
      $("#estop").checked = true;
      state.lastOk = false;
      await go(true);  // 연속 모드는 회마다 묻지 않는다
      if (!state.lastOk) break;
    }
  } finally {
    state.cont = false;
    refreshButtons();
  }
}

// ---------- 목표 클래스  ----------

function alertBox(text) { const m = $("#moved"); if (m) m.title = text; console.log(text); }

async function loadTarget() {
  const data = await api("/api/target");
  if (!data.ok) return;
  const sel = $("#target-class");
  sel.innerHTML = Object.entries(data.names).map(([n, name]) => `<option value="${n}">${name} (${n})</option>`).join("");
  if (data.target !== null) sel.value = String(data.target);
  if (data.pick) $("#pick-how").value = data.pick;
}

// ---------- 상태·점검 ----------

async function loadState() {
  const data = await api("/api/state");
  if (!data.ok) return;
  state.real = data.real;
  document.body.classList.toggle("real", data.real);
  const mode = $("#mode");
  mode.textContent = data.real ? "실제 장비 모드 · 실제 로봇이 움직입니다" : "연습 모드 · 로봇은 움직이지 않습니다";
  mode.classList.toggle("real", data.real);
  $("#moved").textContent = data.moved;
}

function checkItem(item) {
  const status = el("span", { className: `status ${item.status}` }, icon(STATUS_ICON[item.status]), STATUS_TEXT[item.status]);
  const summary = el("summary", {}, status, el("span", { className: "check-title", textContent: `${item.id} ${item.title}` }), el("span", { className: "check-day", textContent: item.day }));
  const body = el("div", { className: "check-body" }, el("p", {}, ...withCode(item.reason)));
  if (item.fix) body.append(el("p", { className: "fix" }, "고치기: ", ...withCode(item.fix)));
  const details = el("details", { className: `check ${item.status}`, open: item.status !== "ok" }, summary, body);
  return el("li", {}, details);
}

async function loadReadiness() {
  $("#summary").textContent = "준비 점검을 읽는 중입니다.";
  const data = await api("/api/readiness");
  if (!data.items) {
    $("#summary").textContent = `준비 점검을 읽지 못했습니다: ${data.reason}`;
    return;
  }
  const warned = data.items.filter((i) => i.status === "warn").length;
  state.readyFailed = data.failed;
  if (data.failed) state.plan = null; // 점검이 실패가 되기 전에 만든 경로로는 움직이지 않는다. 고친 뒤 경로를 다시 만든다
  $("#check-list").replaceChildren(...data.items.map(checkItem));
  $("#summary").textContent = data.failed
    ? `필수 점검 ${data.total}개 중 ${data.passed}개 통과 · 실패 ${data.failed}개 — 고친 뒤 「다시 점검」`
    : `필수 점검 ${data.total}개 모두 통과${warned ? ` (경고 ${warned}개)` : ""} — 실행할 수 있습니다`;
  refreshButtons();
}

// ---------- 단계 줄 ----------

function setStage(name, kind, text) {
  const li = $(`#stages li[data-stage="${name}"]`);
  li.className = kind;
  $(".st-state", li).textContent = text;
}

function resetStages(text = "대기") {
  STAGE_NAMES.forEach((name) => setStage(name, "", text));
}

function showStages(stages) {
  resetStages();
  if (!state.real && stages.length && stages[0].name !== "촬영") setStage("촬영", "ok", "건너뜀 · 옮긴 뒤 장면");
  for (const s of stages) setStage(s.name, s.ok ? "ok" : "fail", s.ok ? (s.seconds ? `${s.seconds} s` : "통과") : "멈춤");
}

// ---------- 집어 옮기기 ----------

function fmt(value, digits = 1) {
  return typeof value === "number" ? value.toFixed(digits) : "—";
}

function showTarget(data) {
  if (!data.base && !data.target) {
    $("#target").replaceChildren(el("div", {}, el("dt", { textContent: "물체" }), el("dd", { textContent: "—" })));
    return;
  }
  const base = data.base || {};
  const found = data.target || {};
  const facts = [
    ["물체", base.name ?? found.name ?? "—"],
    ["점수", fmt(found.score, 2)],
    ["베이스 X", `${fmt(base.x_mm)} mm`],
    ["베이스 Y", `${fmt(base.y_mm)} mm`],
    ["가장 높은 곳 Z", `${fmt(base.z_mm)} mm`],
    ["물체 높이", `${fmt(base.height_mm)} mm`],
    ["손목 rz", `${fmt(data.grip_rz_deg)}°${base.yaw_base_deg === null ? " (둥근 물체, 돌리지 않음)" : ""}`],
    ["놓을 곳", data.slot ? data.slot.name : "—"],
  ];
  $("#target").replaceChildren(...facts.map(([k, v]) => el("div", {}, el("dt", { textContent: k }), el("dd", { textContent: v }))));
}

function showPath(rows) {
  const body = $("#path tbody");
  if (!rows || !rows.length) {
    body.replaceChildren(el("tr", {}, el("td", { colSpan: 8, className: "empty", textContent: "경로가 없습니다." })));
    return;
  }
  body.replaceChildren(...rows.map((r) => el("tr", { className: r.gripper ? "grip" : "" },
    el("td", { textContent: r.n }), el("td", { textContent: r.name }),
    el("td", { className: "num", textContent: fmt(r.x_mm) }), el("td", { className: "num", textContent: fmt(r.y_mm) }),
    el("td", { className: "num", textContent: fmt(r.z_mm) }), el("td", { className: "num", textContent: `${r.speed_mm_s} mm/s` }),
    el("td", { className: "num", textContent: r.expected_s === null ? "—" : fmt(r.expected_s) }),
    el("td", {}, r.gripper ? el("span", { className: "grip-tag", textContent: r.gripper }) : ""))));
}

function showShot() {
  const img = $("#shot");
  img.onload = () => {
    img.hidden = false;
    $("#shot-caption").textContent = "검출 결과. 주황 상자가 목표 물체, 회색은 다른 물체, 흰 사각형은 작업대 영역입니다.";
  };
  img.onerror = () => { img.hidden = true; };
  img.src = `/api/image/target?t=${Date.now()}`;
}

function showOverrides(used) {
  const box = $("#overrides");
  const keys = Object.entries(used || {});
  box.hidden = !keys.length;
  box.textContent = keys.length ? `설정값 사용(pick_settings.json): ${keys.map(([k, v]) => `${k} ${v}`).join(", ")}` : "";
}

function prepared(data) {
  loadTiming();
  const box = $("#notice");
  showStages(data.stages || []);
  if (data.stages && data.stages.some((s) => s.name === "검출")) showShot();
  $("#moved").textContent = data.moved ?? $("#moved").textContent;
  $("#go-home").hidden = !data.need_home;
  if (data.base) showTarget(data);
  if (data.ok) {
    state.plan = data;
    showPath(data.path);
    showOverrides(data.overrides_used);
    const total = data.path.reduce((sum, r) => sum + (r.expected_s || 0), 0);
    notice(box, "ok", "경로 검사 통과 — 확인 후 「동작」을 누르세요",
      `물체 ${data.base.name} → 놓을 곳 ${data.slot.name}. 경유점 6개, 예상 ${total.toFixed(1)} s(첫 구간 제외).`);
  } else if (data.done) {
    setStage("검출", "ok", "남은 물체 없음");
    setStage("동작", "ok", `${data.moved}개 끝`);
    notice(box, "ok", `끝: ${data.moved}개 옮김`, state.real ? "목표 물체가 더 없습니다. 물체를 다시 놓고 「촬영」을 누르세요." : "목표 물체가 더 없습니다. 「촬영」을 다시 누르면 다음 연습 장면으로 시작합니다.");
  } else if (data.need_home) {
    notice(box, "warn", "촬영 대기 자세가 아닙니다", data.reason);
  } else {
    const where = data.stage ? `${data.stage} 단계에서 멈췄습니다` : "실행하지 못했습니다";
    notice(box, "fail", where, data.reason || "", data.detail || "");
  }
}

/** 디지털 트윈(twin.js)에 새 물체·경로·놓을 곳으로 다시 그리라고 알린다. */
function twinChanged() {
  window.dispatchEvent(new Event("twin-changed"));
}

async function prepare() {
  state.plan = null;
  showPath([]);
  showTarget({});
  resetStages();
  setStage("촬영", "run", state.real ? "터미널에서 Enter" : "도는 중");
  const data = await busy(state.real ? (state.cont ? "연속 모드: 바로 찍습니다. 이어서 검출 → 좌표 → 경로" : "앱을 띄운 터미널에서 Enter를 누르면 찍습니다. 이어서 검출 → 좌표 → 경로") : "촬영 → 검출 → 좌표 → 경로를 차례로 하는 중", () => api("/api/prepare", { auto: Boolean(state.cont) }));
  prepared(data);
  twinChanged();
}

async function go(skipConfirm = false) {
  const p = state.plan;
  const total = p.path.reduce((sum, r) => sum + (r.expected_s || 0), 0);
  const yes = (skipConfirm === true) || await confirmDialog(
    state.real ? "로봇을 움직입니다" : "연습 로봇으로 실행합니다",
    state.real ? "확인을 누르면 로봇이 바로 움직입니다. 이 화면으로는 멈출 수 없습니다." : "연습 모드라 실제 로봇은 움직이지 않습니다.",
    [
      `물체: ${p.base.name} (X ${fmt(p.base.x_mm)}, Y ${fmt(p.base.y_mm)}, 가장 높은 곳 Z ${fmt(p.base.z_mm)} mm)`,
      `놓을 곳: ${p.slot.name} (X ${fmt(p.slot.x_mm)}, Y ${fmt(p.slot.y_mm)} mm)`,
      `경유점 6개, 예상 ${total.toFixed(1)} s · 2번에서 그리퍼 닫기, 5번에서 열기`,
      "끝나면 촬영 대기 자세로 돌아옵니다",
      "멈추려면 펜던트 비상정지를 누릅니다",
    ],
    "동작",
  );
  if (!yes) return;
  state.plan = null;
  $("#estop").checked = false;
  setStage("동작", "run", "움직이는 중");
  $("#moving").hidden = !state.real;
  const data = await busy("로봇이 움직이는 중 — 멈추려면 펜던트 비상정지", () => api("/api/execute", { token: p.token, confirm: true, estop_ok: true, cont: skipConfirm === true }));
  $("#moving").hidden = true;
  executed(data);
}

function executed(data) {
  state.lastOk = Boolean(data.ok);  // 연속 모드가 읽는다
  loadTiming();
  const box = $("#notice");
  if (data.ok) {
    setStage("동작", "ok", "완주");
    $("#moved").textContent = data.moved;
    notice(box, "ok", `옮겼습니다 (${data.moved}개째)`, `「${data.slot.name}」 자리에 놓았습니다. 다음 물체는 「촬영」을 누르세요.`);
  } else {
    setStage("동작", "fail", "멈춤");
    notice(box, "fail", "동작이 멈췄습니다", data.reason || "", data.detail || "");
  }
  loadPlaces(); // 놓은 뒤 돌아오다 멈춰도 그 자리에는 물체가 있다
}

async function goHome() {
  const yes = await confirmDialog("촬영 대기 자세로 보냅니다", "로봇이 지금 X, Y 그대로 위로 곧게 올라간 뒤 관절 이동으로 촬영 대기 자세에 갑니다.",
    ["로봇 주변에 아무도 없습니다", "멈추려면 펜던트 비상정지를 누릅니다"], "보내기");
  if (!yes) return;
  $("#moving").hidden = !state.real;
  const data = await busy("촬영 대기 자세로 가는 중", () => api("/api/home/go", { confirm: true, estop_ok: $("#estop").checked }));
  $("#moving").hidden = true;
  $("#go-home").hidden = data.ok;
  notice($("#notice"), data.ok ? "ok" : "fail", data.ok ? "촬영 대기 자세에 도착했습니다" : "보내지 못했습니다", data.reason || "", data.detail || "");
}

function refreshButtons() {
  const blocked = state.busy || state.readyFailed > 0;
  $("#prepare").disabled = blocked;
  const estop = $("#estop").checked;
  const ready = Boolean(state.plan && state.plan.ok) && !state.readyFailed;
  $("#go").disabled = state.busy || !ready || !estop;
  $("#go-home").disabled = state.busy || !estop;
  $("#go-box").classList.toggle("ready", ready && estop && !state.busy);
  $("#go-why").textContent = goWhy(ready, estop);
  document.querySelectorAll("#panel-grid .btn, #panel-test .btn").forEach((b) => { b.disabled = state.busy; });
  $("#recheck").disabled = state.busy;
}

function goWhy(ready, estop) {
  if (state.busy) return "실행 중입니다. 끝날 때까지 기다리세요.";
  if (state.readyFailed) return `준비 점검 실패 ${state.readyFailed}개를 먼저 고칩니다. 왼쪽 빨간 항목을 보세요.`;
  if (!ready) return "「촬영」으로 만든 경로가 검사를 통과해야 「동작」이 켜집니다.";
  if (!estop) return "비상정지 확인란을 체크하면 「동작」이 켜집니다. 물체마다 다시 체크합니다.";
  return "「동작」을 누르면 한 번 더 확인합니다.";
}

// ---------- 놓을 곳 ----------

function svgEl(tag, attrs, text) {
  const node = document.createElementNS(SVG_NS, tag);
  Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, v));
  if (text !== undefined) node.textContent = text;
  return node;
}

const PLACE_MM = 60; // 그림에서 놓을 곳 표시의 크기. 물체 크기가 아니다

/** 위에서 본 그림: 위 = X+, 왼쪽 = Y+. 작업 범위와 로봇 베이스(0, 0)가 다 들어오게 비율을 맞춘다. */
function drawPlaces(box, places) {
  const xs = [box[0][0], box[0][1], 0, ...places.map((p) => p.x_mm)], ys = [box[1][0], box[1][1], 0, ...places.map((p) => p.y_mm)];
  const xHi = Math.max(...xs) + 60, xLo = Math.min(...xs) - 60, yHi = Math.max(...ys) + 60, yLo = Math.min(...ys) - 60;
  const scale = 560 / Math.max(yHi - yLo, xHi - xLo), size = PLACE_MM * scale;
  const px = (y) => (yHi - y) * scale, py = (x) => (xHi - x) * scale;
  const svg = $("#grid-svg");
  svg.setAttribute("viewBox", `0 0 ${((yHi - yLo) * scale).toFixed(0)} ${((xHi - xLo) * scale).toFixed(0)}`);
  svg.replaceChildren(svg.querySelector("title"));
  svg.append(svgEl("rect", { x: px(box[1][1]), y: py(box[0][1]), width: (box[1][1] - box[1][0]) * scale, height: (box[0][1] - box[0][0]) * scale, class: "ws" }));
  svg.append(svgEl("circle", { cx: px(0), cy: py(0), r: 9, class: "base" }), svgEl("text", { x: px(0) + 14, y: py(0) + 5, class: "lbl" }, "로봇 베이스"));
  places.forEach((p, i) => {
    const color = CLASS_COLORS[i % CLASS_COLORS.length];
    svg.append(svgEl("rect", { x: px(p.y_mm) - size / 2, y: py(p.x_mm) - size / 2, width: size, height: size, rx: 4, fill: p.used ? color : "#ffffff", stroke: color, "stroke-width": 3 }));
    svg.append(svgEl("text", { x: px(p.y_mm), y: py(p.x_mm) + 5, class: "num", fill: p.used ? "#fff" : color }, p.name));
  });
}

function placeItem(p, i) {
  const swatch = el("span", { className: "swatch" });
  swatch.style.background = CLASS_COLORS[i % CLASS_COLORS.length];
  const kind = p.problem ? "fail" : p.outside ? "warn" : "ok";
  const text = p.problem || (p.outside ? "작업 범위 X, Y 밖입니다. 그 자리의 높이와 주변이 비었는지 눈으로 확인하세요." : p.used ? "물체를 놓았습니다" : "비어 있습니다");
  return el("li", {}, el("strong", {}, swatch, p.name),
    p.problem ? null : el("span", { textContent: `X ${fmt(p.x_mm)}, Y ${fmt(p.y_mm)}, Z ${fmt(p.z_mm)} mm${p.outside && p.used ? " · 물체를 놓았습니다" : ""}` }),
    el("span", { className: `status ${kind}` }, icon(STATUS_ICON[kind]), text));
}

async function loadPlaces() {
  const data = await api("/api/places");
  if (!data.ok) return;
  if (data.problem) {
    $("#place-list").replaceChildren(el("li", { className: "status fail" }, icon("i-fail"), ...withCode(data.problem)));
    return;
  }
  $("#place-list").replaceChildren(...data.classes.map(placeItem));
  drawPlaces(data.box, data.classes.filter((p) => !p.problem));
}

// ---------- 장비 테스트 ----------

const TESTS = {
  robot: { path: "/api/test/robot", text: "로봇 상태를 읽는 중" },
  camera: { path: "/api/test/camera", text: "사진을 찍는 중 (실제 장비는 앱을 띄운 터미널에서 Enter를 누르면 찍습니다)" },
  gripper: {
    path: "/api/test/gripper", text: "그리퍼를 여닫는 중",
    ask: ["그리퍼를 열고 닫습니다", "그리퍼가 열림 → 닫힘 → 열림으로 움직입니다. 한 동작이 끝날 때까지 기다린 뒤 다음 동작을 합니다.", ["그리퍼 사이에 손이 없습니다", "비상정지 버튼 옆에 사람이 있습니다"], "여닫기"],
  },
  slots: {
    path: "/api/slots/reset", text: "놓을 곳을 비우는 중",
    ask: ["놓을 곳을 모두 비웁니다", "앱이 적어 둔 「물체를 놓았습니다」 기록을 지웁니다. 물체가 남아 있으면 다음 물체가 그 위에 부딪힙니다.", ["실제 놓을 곳의 물체도 치웠습니다"], "비우기"],
  },
};

async function runTest(name) {
  const test = TESTS[name];
  if (test.ask && !(await confirmDialog(...test.ask))) return;
  const data = await busy(test.text, () => api(test.path, { confirm: true, estop_ok: true }));
  let body = "";
  if (data.tool_pose) body = `끝단 X ${fmt(data.tool_pose[0])}, Y ${fmt(data.tool_pose[1])}, Z ${fmt(data.tool_pose[2])} mm · 관절 ${data.joints_deg.map((a) => fmt(a)).join(", ")}°`;
  notice($(name === "slots" ? "#grid-notice" : "#test-notice"), data.ok ? "ok" : "fail", data.ok ? data.reason : "테스트 실패", data.ok ? body : data.reason || "", data.detail || "");
  if (data.ok && name === "slots") {
    loadPlaces();
    twinChanged();
  }
}

// ---------- 시작 ----------

function wire() {
  $("#recheck").addEventListener("click", loadReadiness);
  $("#prepare").addEventListener("click", prepare);
  loadTarget();  // 목표 클래스 선택
  $("#continuous").addEventListener("click", continuous);  // 연속 모드
  loadTiming();
  loadCamera();  // 카메라 연결 유지
  $("#cam-keep").addEventListener("change", async (e) => {
    $("#cam-state").textContent = e.target.checked ? "연결 중…" : "끊는 중…";
    const data = await api("/api/camera/set", { on: e.target.checked });
    if (!data.ok) window.alert(data.reason || "카메라 설정에 실패했습니다");
    loadCamera();
  });
  $("#timing-reset").addEventListener("click", async () => {
    if (!window.confirm("시간 기록을 비울까요? 이전 기록은 파일로 남습니다.")) return;
    await api("/api/timing/reset", {});
    loadTiming();
  });
  $("#pick-how").addEventListener("change", async (e) => {
    const data = await api("/api/pick/set", { pick: e.target.value });
    if (!data.ok) { window.alert(data.reason); loadTarget(); }
  });
  $("#app-stop").addEventListener("click", async () => {  // 다음 경유점부터 멈춘다
    state.stopAsked = true;
    const data = await api("/api/stop", {});
    window.alert(data.reason || "정지 요청을 보내지 못했습니다. 펜던트 비상정지를 누르세요.");
  });
  $("#target-class").addEventListener("change", async (e) => {
    const data = await api("/api/target/set", { target: Number(e.target.value) });
    if (!data.ok) { alertBox(data.reason); loadTarget(); return; }
  });
  $("#estop").addEventListener("change", refreshButtons);
  $("#go").addEventListener("click", go);
  $("#go-home").addEventListener("click", goHome);
  document.querySelectorAll("[data-test]").forEach((b) => b.addEventListener("click", () => runTest(b.dataset.test)));
}

wire();
loadState().then(loadReadiness).then(loadPlaces);
