"use strict";
// 픽앤플레이스 앱 화면. 서버(app.py)의 /api/만 부른다. 로봇을 움직이는 요청은 확인 창을 거친 뒤에만 보낸다.

const $ = (selector, root = document) => root.querySelector(selector);
const STATUS_TEXT = { ok: "통과", fail: "실패", warn: "경고" };
const STATUS_ICON = { ok: "i-ok", fail: "i-fail", warn: "i-warn", info: "i-wait" };
const STAGE_NAMES = ["촬영", "검출", "좌표변환", "경로", "동작"];

const state = { real: false, busy: false, cont: false, plan: null, readyFailed: 0, lights: [], opResult: false };
const SVG_NS = "http://www.w3.org/2000/svg";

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

async function request(path, body) {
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

/** 서버에 묻는다. 누른 일이 안 되면 어느 탭에 있든 화면 위에 이유를 크게 띄운다. */
async function api(path, body) {
  const data = await request(path, body);
  if (body !== undefined) showAlarm(data && data.ok === false && !["/api/prepare", "/api/execute"].includes(path) ? data.reason : "");
  return data;
}

function showAlarm(text) {
  let bar = $("#alarm");
  if (!bar) {
    bar = el("div", { id: "alarm" });
    bar.setAttribute("role", "alert");
    document.body.append(bar);
  }
  bar.hidden = !text;
  if (!text) return;
  const close = el("button", { type: "button", textContent: "닫기" });
  close.addEventListener("click", () => { bar.hidden = true; });
  bar.replaceChildren(el("strong", { textContent: "안 됐습니다" }), el("span", { textContent: text }), close);
}

/** 알림 상자: kind = ok | fail | warn | info. detail은 접어 둔 「자세히」에 들어간다. */
function notice(box, kind, title, body = "", detail = "") {
  box.className = `notice ${kind}`;
  box.tabIndex = -1;
  box.replaceChildren(icon(STATUS_ICON[kind]), el("p", { className: "notice-title", textContent: title }));
  const shut = el("button", { type: "button", className: "btn btn-quiet notice-shut", textContent: "닫기" });
  shut.addEventListener("click", () => { box.hidden = true; });
  box.append(shut);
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

// ---------- 상태등 ----------
const LIGHT_TEXT = { ok: "정상", warn: "확인", fail: "문제", run: "실행 중", off: "표시 안 함" };

/** 5초마다 장비 상태를 읽어 맨 위 불빛을 바꾼다. 앞 요청이 끝난 뒤에 다음 요청을 보낸다. */
async function loadLights() {
  const data = await api("/api/lights");
  state.lights = data.ok ? data.lights : [];
  opIdle();
  refreshButtons();
  const list = data.ok ? data.lights : [{ name: "앱 서버", kind: "fail", text: "끊김", tip: data.reason }];
  $("#lights").replaceChildren(...list.map((l) => {
    const li = el("li", { className: `light ${l.kind}`, title: l.tip },
      el("span", { className: "lamp" }), el("span", { className: "light-name", textContent: l.name }), el("span", { className: "light-text", textContent: l.text }));
    li.setAttribute("aria-label", `${l.name}: ${l.text} (${LIGHT_TEXT[l.kind]})`);
    return li;
  }));
  showNewer(data);
  setTimeout(loadLights, 5000);
}

/** 앱을 켠 뒤 새 버전이 설치됐으면 단추를 보여 준다. 누르기 전까지는 켤 때의 버전으로 계속 일한다. */
function showNewer(data) {
  if (!data.ok) return;
  if (state.born && state.born !== data.born) { location.reload(); return; }  // 앱이 다시 켜졌다
  state.born = data.born;
  const box = $("#newer");
  box.hidden = !data.newer;
  box.disabled = state.busy || state.cont;
}

async function applyNewer() {
  if (!(await confirmDialog("새 버전을 적용합니다", "앱이 스스로 껐다 켜집니다. AI를 다시 읽는 데 30초쯤 걸립니다. 로봇은 움직이지 않습니다.", [], "지금 적용"))) return;
  const data = await api("/api/restart", {});
  if (data.ok) { $("#newer").disabled = true; $("#newer").textContent = "다시 켜는 중"; }
}
$("#newer").addEventListener("click", applyNewer);

// ---------- 연속 모드  ----------
// 촬영 → 동작 → 다시 촬영 … 을 목표 물체가 없을 때까지 되풀이한다. 확인 창은 시작할 때 한 번만 뜬다.
/** 앞에서 멈췄거나 놓은 물건이 안 보였으면, 그리퍼가 빈 것을 사람이 본 뒤에만 움직인다. 한 번 답하면 다시 묻지 않는다. 움직여도 되면 true. */
async function gripChecked() {
  const doubt = state.real && (await api("/api/state")).doubt;
  if (!doubt) return true;
  if (!(await confirmDialog("그리퍼가 비었나요?", doubt, ["그리퍼가 벌어져 있고 아무것도 물고 있지 않습니다"], "비었습니다"))) return false;
  return (await api("/api/grip/empty", { confirm: true, estop_ok: true })).ok;
}

/** ask: 확인 창에 보일 말. 「로봇 작업」 화면은 확인란 대신 이 창에서 안전을 확인한다. */
async function continuous(ask, quiet = false) {  // 시작했으면 true
  if (state.cont || state.busy) return;  // 실행 중에 또 시작하지 않는다
  if (typeof ask !== "string" && !$("#estop").checked) { notice($("#notice"), "warn", "먼저 확인란을 체크하세요", "「비상정지 버튼 옆에 사람이 있고…」 칸에 체크하면 시작할 수 있습니다."); return; }
  if (!(await gripChecked())) return;
  const ok = quiet || await confirmDialog("로봇이 움직입니다", ask && typeof ask === "string" ? ask : "옮길 물체가 없을 때까지 되풀이합니다.",
    ["비상정지 버튼 옆에 사람이 있습니다", "로봇 주변에 아무도 없습니다"], "네, 시작합니다");
  if (!ok) return;
  state.cont = true;
  runBegin();
  state.stopAsked = state.stay = false;
  refreshButtons();
  await api("/api/slots/reset", {});
  try {
    for (let i = 0; i < 10; i++) {
      if (state.stopAsked) { opStopped(); break; }  // 「정지」를 누르면 다음 촬영으로도 가지 않는다
      state.plan = null;
      await prepare(state.stay, quiet && i === 0);  // 되풀이할 때는 방금 확인한 사진으로 바로 시작한다
      if (state.stay && !(state.plan && state.plan.ok) && !state.stopAsked) await prepare();  // 앞 사진으로 더 옮길 것이 없으면 돌아가 다시 찍는다
      if (!state.plan || !state.plan.ok) break;  // 목표 물체 없음이나 경로 실패면 멈춘다(이유는 알림 상자)
      const twice = lostRuns().find((x) => x.times >= 2);
      if (twice) {  // 같은 물건을 한 번 더 해 봐도 안 되면 계속 되풀이하지 않는다
        opResult("fail", `${twice.item}: 두 번 해도 못 담았어요`, [twice.why], twice.all);
        break;
      }
      if (!(await lookFirst())) { opResult("warn", "집지 않고 멈췄어요", ["물건을 옮기고 「이어서」를 누르세요"]); break; }
      $("#estop").checked = true;
      state.lastOk = false;
      await go(true);  // 연속 모드는 회마다 묻지 않는다
      if (!state.lastOk) break;
      if (i === 9) opResult("warn", "한 번에 10개까지만 옮깁니다", ["남은 물체가 있으면 다시 시작하세요."]);
    }
  } finally {
    state.cont = false;
    runEnd();
    refreshButtons();
    opIdle();
    drawList();  // 멈췄으면 반복 줄과 「그만두고 새로」를 다시 보인다
  }
  return true;
}

// ---------- 상태·점검 ----------

async function loadState() {
  const data = await api("/api/state");
  if (!data.ok) return;
  state.real = data.real;
  document.body.classList.toggle("real", data.real);
  const mode = $("#mode");
  mode.textContent = data.real ? "실제 장비 모드" : "연습 모드";
  mode.classList.toggle("real", data.real);
  $("#moved").textContent = data.moved;
}

function checkItem(item) {
  const status = el("span", { className: `status ${item.status}` }, icon(STATUS_ICON[item.status]), STATUS_TEXT[item.status]);
  const summary = el("summary", {}, status, el("span", { className: "check-title", textContent: `${item.id} ${item.title}` }), el("span", { className: "check-day", textContent: item.day }));
  const body = el("div", { className: "check-body" }, el("p", {}, ...withCode(item.reason)));
  if (item.fix) body.append(el("p", { className: "fix" }, "고치기: ", ...withCode(item.fix)));
  const details = el("details", { className: `check ${item.status}`, open: item.status === "fail" }, summary, body);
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
  opIdle();
  if (data.failed) state.plan = null; // 점검이 실패가 되기 전에 만든 경로로는 움직이지 않는다. 고친 뒤 경로를 다시 만든다
  const rank = { fail: 0, warn: 1, ok: 2 };
  $("#check-list").replaceChildren(...[...data.items].sort((x, y) => rank[x.status] - rank[y.status]).map(checkItem));
  $("#check-pill").textContent = data.failed ? `실패 ${data.failed}` : warned ? `경고 ${warned}` : "모두 통과";
  $("#check-pill").className = `pill ${data.failed ? "fail" : warned ? "warn" : "ok"}`;
  $("#summary").textContent = !data.failed ? "" : data.failed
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
  opPrepared(data);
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

async function prepare(same = false, follow = false) {
  if (!state.cont) state.stopAsked = false;
  state.plan = null;
  showPath([]);
  showTarget({});
  resetStages();
  opShow("run", "물체를 찾는 중", [same ? "앞 사진으로 다음 물건을 봅니다" : "사진을 찍고 있습니다."]);
  setStage("촬영", "run", state.real ? "찍는 중" : "도는 중");
  const data = await busy(state.real ? (state.cont ? "연속 모드: 바로 찍습니다. 이어서 검출 → 좌표 → 경로" : "사진을 찍습니다. 이어서 검출 → 좌표 → 경로") : "촬영 → 검출 → 좌표 → 경로를 차례로 하는 중", () => api("/api/prepare", { auto: Boolean(state.cont), same, follow }));
  await loadJob();
  await loadRuns();
  prepared(data);
  twinChanged();
}

async function go(skipConfirm = false) {
  const p = state.plan;
  if (!state.cont) state.stopAsked = false;
  const total = p.path.reduce((sum, r) => sum + (r.expected_s || 0), 0);
  const yes = (skipConfirm === true) || await confirmDialog(
    state.real ? "로봇을 움직입니다" : "연습 로봇으로 실행합니다",
    state.real ? "확인을 누르면 로봇이 바로 움직입니다. 앱의 「정지」는 지금 하던 이동이 끝난 뒤에 멈춥니다." : "연습 모드라 실제 로봇은 움직이지 않습니다.",
    [
      `물체: ${p.base.name} (X ${fmt(p.base.x_mm)}, Y ${fmt(p.base.y_mm)}, 가장 높은 곳 Z ${fmt(p.base.z_mm)} mm)`,
      `놓을 곳: ${p.slot.name} (X ${fmt(p.slot.x_mm)}, Y ${fmt(p.slot.y_mm)} mm)`,
      `경유점 6개, 예상 ${total.toFixed(1)} s · 2번에서 그리퍼 닫기, 5번에서 열기`,
      "끝나면 촬영 대기 자세로 돌아옵니다",
      "바로 세우려면 펜던트 비상정지를 누릅니다",
    ],
    "동작",
  );
  if (!yes) return;
  state.plan = null;
  $("#estop").checked = false;
  const more = (work.view.objects || []).filter((o) => ["todo", "aside", "full", "blocked"].includes(o.state)).length > 1;
  const stay = skipConfirm === true && $("#one-photo").checked && more;  // 같은 사진에 옮길 물건이 더 있으면 홈으로 돌아가지 않는다
  state.stay = false;
  opMoving(p);
  setStage("동작", "run", "움직이는 중");
  $("#moving").hidden = !state.real || currentView() === "operator";
  const data = await busy("로봇이 움직이는 중 — 멈추려면 펜던트 비상정지", () => withTwin(api("/api/execute", { token: p.token, confirm: true, estop_ok: true, cont: skipConfirm === true, stay })));
  $("#moving").hidden = true;
  state.stay = stay && Boolean(data.ok);
  executed(data);
}

function executed(data) {
  state.lastOk = Boolean(data.ok);  // 연속 모드가 읽는다
  loadTiming();
  loadRuns();
  opExecuted(data);
  const box = $("#notice");
  if (data.ok) {
    setStage("동작", "ok", "완주");
    $("#moved").textContent = data.moved;
    notice(box, "ok", `옮겼습니다 (${data.moved}개째)`, `「${data.slot.name}」 자리에 놓았습니다. 다음 물체는 「촬영」을 누르세요.`);
  } else {
    setStage("동작", "fail", "멈춤");
    notice(box, "fail", "동작이 멈췄습니다", data.reason || "", data.detail || "");
  }
}

/** quick이면 「로봇 작업」·「장비 시험」의 버튼에서 불렀다. 비상정지 확인을 창에서 바로 받는다. */
async function goHome(quick) {
  if (state.busy || state.cont) return;
  const yes = await confirmDialog("촬영 대기 자세로 보냅니다", "로봇이 지금 X, Y 그대로 위로 곧게 올라간 뒤 관절 이동으로 촬영 대기 자세에 갑니다.",
    ["비상정지 버튼 옆에 사람이 있고, 로봇 주변에 아무도 없습니다", "멈추려면 펜던트 비상정지를 누릅니다", "그리퍼는 지금 벌림 그대로 둡니다"], "보내기");
  if (!yes) return;
  $("#moving").hidden = !state.real || currentView() === "operator";
  const data = await busy("촬영 대기 자세로 가는 중", () => api("/api/home/go", { confirm: true, estop_ok: quick || $("#estop").checked }));
  $("#moving").hidden = true;
  if (data.ok) $("#go-home").hidden = true;
  if (data.ok) state.opResult = false;
  opIdle();
  for (const box of [$("#notice"), $("#test-notice")]) notice(box, data.ok ? "ok" : "fail", data.ok ? "촬영 대기 자세에 도착했습니다" : "보내지 못했습니다", data.reason || "", data.detail || "");
  if (!data.ok && quick) opResult("fail", "촬영 대기 자세로 보내지 못했습니다", [data.reason || ""], data.detail || "");
}

function refreshButtons() {
  const running = state.busy || state.cont;  // 연속 옮기기는 단계 사이에도 실행 중이다
  const blocked = running || state.readyFailed > 0;
  $("#prepare").disabled = $("#continuous").disabled = blocked;
  for (const id of ["#pick-how", "#cam-keep", "#timing-reset", "#estop"]) $(id).disabled = running;
  document.querySelectorAll("[data-home], [data-loosen], #jaw-close, #op-restart").forEach((b) => { b.disabled = running; });
  $("#op-start").hidden = running;
  $("#op-stop").hidden = !running;
  const dead = state.real && state.lights.some((l) => l.kind === "fail");  // 장비 불빛이 하나라도 빨강이면 시작하지 못한다
  $("#op-start").disabled = blocked || dead;
  setupLock(running);
  const estop = $("#estop").checked;
  const ready = Boolean(state.plan && state.plan.ok) && !state.readyFailed;
  $("#go").disabled = running || !ready || !estop;
  $("#go-home").disabled = running || !estop;
  $("#go-box").classList.toggle("ready", ready && estop && !state.busy);
  $("#go-why").textContent = goWhy(ready, estop);
  document.querySelectorAll("#sub-test .btn").forEach((b) => { b.disabled = running; });
  $("#recheck").disabled = running;
}

function goWhy(ready, estop) {
  if (state.busy || state.cont) return "실행 중입니다. 끝날 때까지 기다리세요.";
  if (state.readyFailed) return `준비 점검 실패 ${state.readyFailed}개를 먼저 고칩니다. 왼쪽 빨간 항목을 보세요.`;
  if (!ready) return "「촬영」으로 만든 경로가 검사를 통과해야 「동작」이 켜집니다.";
  if (!estop) return "비상정지 확인란을 체크하면 「동작」이 켜집니다. 물체마다 다시 체크합니다.";
  return "「동작」을 누르면 한 번 더 확인합니다.";
}

// ---------- 장비 테스트 ----------

const TESTS = {
  robot: { path: "/api/test/robot", text: "로봇 상태를 읽는 중" },
  camera: { path: "/api/test/camera", text: "사진을 찍는 중 (실제 장비는 앱을 띄운 터미널에서 Enter를 누르면 찍습니다)" },
  gripper: {
    path: "/api/test/gripper", text: "그리퍼를 여닫는 중",
    ask: ["그리퍼를 열고 닫습니다", "그리퍼가 열림 → 닫힘 → 열림으로 움직입니다. 한 동작이 끝날 때까지 기다린 뒤 다음 동작을 합니다.", ["그리퍼 사이에 손이 없습니다", "비상정지 버튼 옆에 사람이 있습니다"], "여닫기"],
  },
};

async function runTest(name) {
  const test = TESTS[name];
  if (test.ask && !(await confirmDialog(...test.ask))) return;
  const data = await busy(test.text, () => api(test.path, { confirm: true, estop_ok: true }));
  let body = "";
  if (data.tool_pose) body = `끝단 X ${fmt(data.tool_pose[0])}, Y ${fmt(data.tool_pose[1])}, Z ${fmt(data.tool_pose[2])} mm · 관절 ${data.joints_deg.map((a) => fmt(a)).join(", ")}°`;
  notice($("#test-notice"), data.ok ? "ok" : "fail", data.ok ? data.reason : "테스트 실패", data.ok ? body : data.reason || "", data.detail || "");
}

// ---------- 시작 ----------

function wire() {
  $("#recheck").addEventListener("click", loadReadiness);
  $("#prepare").addEventListener("click", async () => { if (await gripChecked()) prepare(); });
  loadPick();
  try { $("#one-photo").checked = localStorage.getItem("one-photo-2") !== "0"; } catch { $("#one-photo").checked = true; }
  $("#one-photo").addEventListener("change", (e) => { try { localStorage.setItem("one-photo-2", e.target.checked ? "1" : "0"); } catch { /* 이번에만 쓴다 */ } });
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
    if (!data.ok) loadPick();
  });
  wireWork();
  $("#estop").addEventListener("change", refreshButtons);
  $("#go").addEventListener("click", go);
  $("#go-home").addEventListener("click", () => goHome(false));
  document.querySelectorAll("[data-home]").forEach((b) => b.addEventListener("click", () => goHome(true)));
  document.querySelectorAll("[data-test]").forEach((b) => b.addEventListener("click", () => runTest(b.dataset.test)));
}

wire();
loadLights();
loadState().then(loadReadiness);
