"use strict";
// 「주문하기」 화면과 주문 진행. 고른 물건은 서버가 주문서(orders/orders.csv)에 적고, 「로봇 작업」 화면의 「시작」이 그 주문서를 읽어 로봇을 움직인다.

const cart = {};  // 물건 이름 → 개수

const ordersNow = () => work.orders && (work.orders.back || work.orders.orders.find((o) => o.id === work.orders.now));  // back: 담은 물건을 되돌려 놓는 일
const ordersWait = () => (work.orders ? work.orders.orders.filter((o) => ["대기", "작업 중"].includes(o.state) && o.id !== work.orders.now) : []);
const colorBy = (name) => ((work.job && work.job.items.find((i) => i.name === name)) || {}).color || "#9aa7af";

const fixedPlan = () => (work.orders && work.orders.fixed && work.orders.fixed.on ? work.orders.fixed : null);
const fixedNames = () => (fixedPlan() ? fixedPlan().names.filter(Boolean) : []);

/** 고정 주문을 켜고 끄거나 바꾼다. */
async function saveFixed(change) {
  if (state.busy || state.cont) return showAlarm("로봇이 움직이는 중에는 바꿀 수 없습니다. 정지한 뒤 바꾸세요.");
  const d = await api("/api/orders/fixed", change);
  if (!d.ok) return drawList();
  if (!ordersNow() || ordersNow().back) { state.opResult = false; work.finished = null; work.startText = ""; work.repeat = null; }
  await gotOrders(d);
  drawList();
  return opIdle();
}

/** 고정 주문을 고르는 줄: 칸마다 물건 하나. */
function fixedRows() {
  const plan = fixedPlan(), objects = work.view.objects || [], used = [];
  return work.orders.spots.map((s, k) => {
    const name = plan.names[k], dot = el("span", { className: "dot" }), pick = el("select", {}, el("option", { value: "", textContent: "비워 둠" }), ...work.orders.items.map((i) => el("option", { value: i.name, textContent: i.name })));
    dot.style.background = name ? colorBy(name) : "transparent";
    pick.value = name;
    pick.setAttribute("aria-label", `${s} 칸에 담을 물건`);
    pick.addEventListener("change", () => saveFixed({ names: plan.names.map((n, i) => (i === k ? pick.value : n)) }));
    const seen = objects.find((o) => o.name === name && !used.includes(o) && ["todo", "placed", "full"].includes(o.state));
    if (seen) used.push(seen);
    return el("li", { className: "fix" }, dot, el("b", { textContent: `${s} 칸` }), pick, el("span", { className: "st", textContent: !name || !objects.length ? "" : seen ? "보임" : "안 보임" }));
  });
}

/** 반복 횟수와 되돌려 놓는 방법. 하다 만 주문(now)이 있으면 그만두는 버튼을 같이 보인다. */
function repeatRow(now) {
  const plan = fixedPlan(), times = el("input", { type: "number", min: 1, max: 50, step: 1, value: plan.times }), how = el("select", {}, ...Object.entries(work.orders.modes).map(([k, v]) => el("option", { value: k, textContent: v })));
  times.setAttribute("aria-label", "반복 횟수");
  how.setAttribute("aria-label", "되돌려 놓을 자리");
  how.value = plan.back;
  times.addEventListener("change", () => saveFixed({ times: Math.round(Number(times.value)) || 1 }));
  how.addEventListener("change", () => saveFixed({ back: how.value }));
  const button = (text, run) => { const b = el("button", { type: "button", className: "btn btn-quiet", textContent: text }); b.addEventListener("click", run); return b; };
  const keep = async (way, said) => { const d = await api("/api/orders/back/save", { how: way }); if (d.ok) { await gotOrders(d); opShow("ok", "되돌릴 자리를 저장했습니다", [said]); } };
  const more = plan.back === "saved" ? el("div", { className: "rep-more" }, el("span", { textContent: work.orders.saved ? "저장한 자리 있음" : "저장한 자리 없음" }), button("자동으로 정하기", () => keep("auto", "겹치지 않게 나눈 자리입니다")), button("지금 자리 저장", () => keep("now", "마지막 사진에서 물건이 있던 자리입니다"))) : null;
  return el("li", { className: "rep" }, el("div", {}, el("b", { textContent: "반복" }), times, el("span", { textContent: "번" }), how), ...(more ? [more] : []),
    now ? el("div", { className: "rep-more" }, el("span", { textContent: "하다 만 주문" }), button("그만두고 새로", async () => {
      const d = now.back ? await api("/api/orders/back", { stop: true }) : await api("/api/orders/cancel", { id: now.id });
      if (!d.ok) return;
      Object.assign(work, { repeat: null, startText: "", finished: null });
      state.opResult = false;
      await gotOrders(d);
      drawList();
      opIdle();
    })) : el("div", { className: "rep-more" }, el("span", { textContent: "칸에 담긴 물건" }), button("되돌려 놓기", backOnly)));
}

/** 테이프 그림. 위에서 본 모양을 물건 색으로 그린다. */
function tapeIcon(color) {
  const svg = document.createElementNS(SVG_NS, "svg");
  svg.setAttribute("viewBox", "0 0 100 100");
  svg.setAttribute("aria-hidden", "true");
  svgAdd(svg, "circle", { cx: 50, cy: 50, r: 46, fill: color });
  svgAdd(svg, "circle", { cx: 50, cy: 50, r: 46, fill: "none", stroke: "rgba(0,0,0,0.25)", "stroke-width": 2 });
  svgAdd(svg, "path", { d: "M18 34A36 36 0 0 1 44 13", fill: "none", stroke: "rgba(255,255,255,0.55)", "stroke-width": 5, "stroke-linecap": "round" });
  svgAdd(svg, "circle", { cx: 50, cy: 50, r: 28, fill: "#c89a5b" });
  svgAdd(svg, "circle", { cx: 50, cy: 50, r: 23, fill: "#fff" });
  return svg;
}

const picked = () => Object.entries(cart).flatMap(([name, n]) => Array(n).fill(name));

function drawShop() {
  if (!work.orders) return;
  const { items, spots } = work.orders, names = picked();
  Object.keys(cart).forEach((n) => { if (!items.some((i) => i.name === n)) delete cart[n]; });
  $("#od-items").replaceChildren(...(items.length ? items.map((i) => {
    const n = cart[i.name] || 0, full = names.length >= spots.length;
    const step = (d, label, off) => {
      const b = el("button", { type: "button", textContent: d > 0 ? "+" : "−", disabled: off });
      b.setAttribute("aria-label", `${i.name} ${label}`);
      b.addEventListener("click", (e) => { e.stopPropagation(); cart[i.name] = n + d; drawShop(); });
      return b;
    };
    const card = el("article", { className: n ? "chosen" : "" }, i.photo ? el("img", { src: i.photo, alt: "" }) : tapeIcon(i.color), el("h3", { textContent: i.name }), el("div", { className: "step" }, step(-1, "빼기", !n), el("strong", { textContent: n }), step(1, "더하기", full)));
    card.addEventListener("click", () => { if (!full) { cart[i.name] = n + 1; drawShop(); } });
    return card;
  }) : [el("p", { className: "none", textContent: "등록한 물건이 없습니다. 「로봇 작업」의 「물건 등록」에서 추가하세요." })]));
  $("#od-lines").replaceChildren(...spots.map((s, k) => {
    const dot = el("span", { className: "dot" });
    dot.style.background = names[k] ? colorBy(names[k]) : "transparent";
    return el("li", { className: names[k] ? "" : "none" }, el("b", { textContent: `${s} 칸` }), dot, el("span", { textContent: names[k] || "비어 있음" }));
  }));
  $("#od-count").textContent = `${names.length}개 / ${spots.length}칸`;
  $("#od-send").disabled = !names.length;
}

function drawOrders() {
  if (!work.orders) return;
  const rank = { "작업 중": 0, 대기: 1, 완료: 2, 취소: 3 }, list = [...work.orders.orders].sort((a, b) => rank[a.state] - rank[b.state] || (a.state === "완료" ? b.id.localeCompare(a.id) : a.id.localeCompare(b.id)));
  const ended = list.filter((o) => ["완료", "취소"].includes(o.state)).length;
  $("#od-clear").hidden = !ended;
  $("#od-clear").textContent = `끝난 주문 ${ended}건 지우기`;
  $("#od-list").replaceChildren(...(list.length ? list.slice(0, 40).map((o) => {
    const act = el("span", { className: "act" });
    if (["대기", "작업 중"].includes(o.state)) {
      const first = el("button", { type: "button", className: "btn btn-quiet", textContent: "먼저 하기", hidden: o.id === work.orders.now });
      first.addEventListener("click", async () => { const d = await api("/api/orders/start", { id: o.id }); if (d.ok) await gotOrders(d); });
      const off = el("button", { type: "button", className: "btn btn-quiet", textContent: "취소" });
      off.addEventListener("click", async () => {
        if (await confirmDialog(`주문 ${o.id}을 취소합니다`, `${o.who}: ${o.lines.map((l) => l.item).join(", ")}`, [], "주문 취소")) { const d = await api("/api/orders/cancel", { id: o.id }); if (d.ok) await gotOrders(d); }
      });
      first.disabled = off.disabled = state.busy || state.cont;
      act.append(first, off);
    }
    if (["완료", "취소"].includes(o.state)) {
      const again = el("button", { type: "button", className: "btn btn-quiet", textContent: "다시 주문" }), del = el("button", { type: "button", className: "btn btn-quiet", textContent: "지우기" });
      again.addEventListener("click", async () => { const d = await api("/api/orders/again", { id: o.id }); if (d.ok) { $("#od-say").textContent = `주문 ${d.made.id}을 받았습니다`; await gotOrders(d); opIdle(); } });
      del.addEventListener("click", async () => {
        const d = await api("/api/orders/delete", { id: o.id });
        if (d.ok) await gotOrders(d);
      });
      again.disabled = del.disabled = state.busy || state.cont;
      act.append(again, del);
    }
    return el("li", { className: `s${rank[o.state]}` }, el("header", {}, el("strong", { textContent: o.id }), el("span", { textContent: o.who }), el("em", { textContent: o.state })),
      el("p", {}, ...o.lines.map((l) => { const d = el("span", { className: "dot", title: `${l.spot} ${l.item}` }); d.style.background = colorBy(l.item); return el("span", { className: "line" }, d, `${l.spot} ${l.item}`); })),
      el("footer", {}, el("time", { textContent: o.state === "완료" ? `${o.done.slice(11, 16)} 완료${o.seconds ? `, ${o.seconds}초` : ""}` : `${o.time.slice(5, 16)} 주문` }), act));
  }) : [el("li", { className: "none", textContent: "아직 주문이 없습니다." })]));
}

async function gotOrders(data) {
  work.orders = data;
  drawShop();
  drawOrders();
  await loadJob();
  startLabel();
}

async function loadOrders() {
  const data = await api("/api/orders");
  if (data.ok) await gotOrders(data);
}

/** 「주문하기」 화면을 보고 있으면 3초마다 새로 읽어, 작업자가 방금 등록한 물건과 로봇의 진행을 바로 보여 준다. */
let shopShown = "";
setInterval(async () => {
  if ($("#view-order").hidden || document.hidden) return;
  const data = await fetch("/api/orders").then((r) => r.json()).catch(() => null), now = JSON.stringify(data);
  if (!data || !data.ok || now === shopShown) return;
  shopShown = now;
  await gotOrders(data);
}, 3000);

/** 「시작」 버튼에 다음에 할 일을 적는다. */
function startLabel(text = "") {
  if (text) work.startText = text;
  if (work.orders && work.orders.back) { $("#op-start").textContent = work.startText || "되돌려 놓기"; $("#op-list-title").textContent = repeatTitle("되돌려 놓는 중"); return; }
  const now = ordersNow(), wait = ordersWait(), plan = fixedPlan();
  document.querySelectorAll("[data-fixed]").forEach((b) => b.setAttribute("aria-pressed", String((b.dataset.fixed === "1") === Boolean(plan))));
  if (plan && !now) { $("#op-start").textContent = work.startText || (work.repeat ? "반복 계속하기" : plan.times > 1 ? `고정 주문 ${plan.times}번 시작` : "고정 주문 시작"); if (!(work.finished && state.opResult)) $("#op-list-title").textContent = "고정 주문"; return; }
  if (!now && work.finished && state.opResult) { $("#op-start").textContent = work.startText || "시작"; return; }
  $("#op-start").textContent = work.startText && (now || text) ? work.startText : now ? "계속하기" : wait.length ? "주문 시작" : "시작";
  $("#op-list-title").textContent = now && work.repeat ? repeatTitle(`주문 ${now.id}`) : now ? `주문 ${now.id}  ${now.who}` : wait.length ? `기다리는 주문 ${wait.length}건` : "작업 목록";
}

const repeatTitle = (text) => (work.repeat && work.repeat.times > 1 ? `${Math.min(work.repeat.done + (work.repeat.back ? 0 : 1), work.repeat.times)}/${work.repeat.times}번째  ${text}` : text);

/** 주문이 걸려 있으면 작업 목록을 주문서 모양으로 그린다. 그렸으면 true. */
function drawOrderList() {
  const now = ordersNow(), wait = ordersWait();
  if (!now && work.finished && state.opResult) {  // 방금 끝낸 주문은 다음을 시작할 때까지 남긴다
    const last = work.finished;
    $("#op-list-title").textContent = `주문 ${last.id}  ${last.who}`;
    $("#op-items").replaceChildren(...last.lines.map((l) => {
      const dot = el("span", { className: "dot" });
      dot.style.background = colorBy(l.item);
      return el("li", { className: "placed" }, dot, el("strong", { textContent: l.item }), el("span", { className: "where", textContent: `${l.spot} 칸` }), el("span", { className: "st", textContent: "담음" }));
    }), ...(wait.length ? [el("li", { className: "none", textContent: `다음 주문 ${wait.length}건` })] : []));
    work.done = work.all = last.lines.length;
    return true;
  }
  if (!now && fixedPlan()) {
    $("#op-items").replaceChildren(...fixedRows(), repeatRow(), ...(wait.length ? [el("li", { className: "none", textContent: `기다리는 주문 ${wait.length}건은 「받은 주문」에 있습니다` })] : []));
    work.done = 0;
    work.all = fixedNames().length;
    return true;
  }
  if (!now && (!wait.length || (work.view.objects || []).some((o) => o.state === "todo") && work.began && !work.ended)) return false;
  const order = now || wait[0], spots = work.view.spots || [], objects = work.view.objects || [];
  let done = 0;
  const rows = order.lines.map((l) => {
    const spot = spots.find((s) => s.name === l.spot), dot = el("span", { className: "dot" }), moving = now && objects.find((o) => o.n === work.moving && o.spot === (spot && spot.id));
    const put = now && spot && (spot.holds !== null && spot.holds !== undefined || objects.some((o) => o.gone && o.spot === spot.id)), here = objects.some((o) => o.state === "todo" && spot && o.spot === spot.id);
    dot.style.background = colorBy(l.item);
    if (put) done += 1;
    return el("li", { className: moving ? "now" : put ? "placed" : "todo" }, dot, el("strong", { textContent: l.item }), el("span", { className: "where", textContent: `→ ${l.spot} 칸` }),
      el("span", { className: "st", textContent: moving ? "옮기는 중" : put ? "담음" : now && work.view.objects && !here ? "안 보임" : "대기" }));
  });
  if (wait.length - (now ? 0 : 1) > 0) rows.push(el("li", { className: "none", textContent: `다음 주문 ${wait.length - (now ? 0 : 1)}건` }));
  if (now && fixedPlan() && !state.cont && !state.busy) rows.push(repeatRow(now));
  $("#op-items").replaceChildren(...rows);
  work.done = now ? done : 0;
  work.all = order.lines.length;
  return true;
}

/** 옮길 것이 더 없을 때: 마지막 사진으로 주문이 다 찼는지 보고 「완료」로 적는다. */
async function closeOrder() {
  state.opResult = true;  // 답을 기다리는 동안 대기 문구로 바뀌지 않게
  const now = ordersNow(), t = work.began ? (Date.now() - work.began) / 1000 : null;
  const data = await api("/api/orders/finish", { seconds: t });
  if (!data.ok) return opResult("fail", "주문을 마치지 못했습니다", ["담당자를 불러 주세요"], data.reason);
  if (data.done) {
    work.finished = now;
    work.startText = "";
    await gotOrders(data);
    if (now.back) return opResult("ok", "물건을 되돌려 놓았습니다", ["다시 시작할 수 있습니다"]);
    const next = ordersWait().length;
    if (fixedPlan()) return opResult("ok", `주문 ${now.id} 완료`, ["칸에 있는 물건을 왼쪽으로 옮기고 「고정 주문 시작」을 누르면 같은 주문을 다시 합니다"]);
    if (next) startLabel("다음 주문");
    return opResult("ok", `주문 ${now.id} 완료`, [next ? "칸에 있는 물건을 꺼내고 「다음 주문」을 누르세요" : "칸에 있는 물건을 꺼내 주세요"]);
  }
  const count = {};
  data.short.forEach((n) => { count[n] = (count[n] || 0) + 1; });
  startLabel("계속하기");
  const stuck = (work.view.objects || []).find((o) => ["full", "edge", "close", "size", "tall", "blocked"].includes(o.state) && data.short.includes(o.name));  // 물건은 보이는데 못 옮기는 까닭이 있으면 「없어요」라고 하지 않는다
  if (stuck) {
    const why = stuck.state === "full" ? (stuck.block ? `${stuck.block[0]} 칸 옆에 ${stuck.block[1]}가 있어 놓을 수 없습니다. ${stuck.block[1]}를 칸에서 멀리 옮기세요` : "놓을 칸이 차 있습니다. 칸을 비우세요") : `${STATE_TEXT[stuck.state]}. ${STATE_HELP[stuck.state]}`;
    return opResult("warn", `${stuck.name}: 보이지만 옮길 수 없어요`, [why]);
  }
  const lost = lostRuns()[0];
  if (lost) return opResult("warn", `${lost.item}: 칸에 담지 못했어요`, [lost.why], lost.all);
  return opResult("warn", `${Object.entries(count).map(([n, c]) => `${n} ${c}개`).join(", ")}가 없어요`, ["작업대 왼쪽에 놓고 「계속하기」를 누르세요"]);
}

/** 작업자 「시작」: 주문이 있으면 주문서대로, 없으면 물건마다 정한 자리로 나눈다. */
/** 하던 일을 버리고 촬영 대기 자세에서 다시 시작할 수 있게 한다. 주문은 남는다. */
async function restartWork() {
  if (state.busy || state.cont) return;
  const now = ordersNow();
  if (!(await confirmDialog("처음부터 다시 합니다", now ? `주문 ${now.id}을 첫 물건부터 다시 담습니다. 로봇은 촬영 대기 자세로 갑니다.` : "로봇이 촬영 대기 자세로 갑니다.", ["비상정지에 손을 올린 사람이 있습니다", "로봇 주변에 아무도 없습니다", "그리퍼가 물건을 물고 있지 않습니다"], "촬영 대기 자세로 보내기"))) return;
  const d = await busy("촬영 대기 자세로 가는 중", () => api("/api/job/restart", { confirm: true, estop_ok: true }));
  if (!d.ok) return opResult("fail", "처음으로 돌아가지 못했습니다", [d.reason || ""], d.detail || "");
  Object.assign(work, { repeat: null, startText: "", began: 0, ended: 0, done: 0, all: 0, finished: null, firstRun: Math.max(0, ...(work.runs || []).map((r) => r.n)) });
  state.opResult = false;
  await gotOrders(d);
  resetStages();
  drawList();
  opShow("ok", "처음부터 할 수 있습니다", ["칸에 놓인 물건을 왼쪽으로 옮기세요", "「처음부터 시작」을 누르세요"]);
  startLabel("처음부터 시작");
}
const orderText = (o) => (o.back ? `칸에 담긴 물건을 되돌려 놓습니다: ${o.lines.map((l) => l.item).join(", ")}` : `주문 ${o.id} (${o.who}): ${o.lines.map((l) => `${l.spot} ${l.item}`).join(", ")}`);

/** 고정 주문을 정한 횟수만큼 한다. 한 번 담을 때마다 로봇이 물건을 되돌려 놓고 다시 담는다. 한 번이라도 멈추면 거기서 그만두고, 「계속하기」를 누르면 이어서 한다. */
async function repeatWork() {
  const plan = fixedPlan(), r = work.repeat ||= { done: 0, times: plan.times, back: false };
  let asked = false;
  while (r.done < r.times || r.back || ordersNow()) {
    if (!ordersNow()) {
      const d = await api(r.back ? "/api/orders/back" : "/api/orders/start", r.back ? {} : { fixed: true });
      if (!d.ok) { startLabel(); return opResult("warn", r.back ? "되돌려 놓을 자리를 못 정했습니다" : "주문을 시작하지 못했습니다", [d.reason]); }
      await gotOrders(d);
    }
    work.startText = "";
    const now = ordersNow(), many = r.times > 1 && !asked ? `모두 ${r.times}번 되풀이합니다. 한 번 담을 때마다 물건을 되돌려 놓습니다(${work.orders.modes[plan.back]}). ` : "";
    const began = await continuous(many + orderText(now), asked);
    if (!began) return undefined;
    asked = true;
    await work.closing;  // 마지막 사진으로 「완료」를 적는 일이 끝난 뒤에 본다
    if (ordersNow()) {  // 끝내지 못했다
      if (!now.back) await api("/api/trials/stop", { reason: $("#op-title").textContent, human: Boolean(state.stopAsked) });
      return undefined;
    }
    if (now.back) r.back = false;
    else { r.done += 1; r.back = r.done < r.times; }
    if (state.stopAsked) return startLabel();
  }
  work.repeat = null;
  startLabel();
  if (r.times > 1) return opResult("ok", `${r.times}번 모두 끝냈습니다`, ["「작업 기록 → 시험 결과」에서 성공률과 시간을 보세요"]);
  return undefined;
}

/** 칸에 담긴 물건만 한 번 되돌려 놓는다. */
async function backOnly() {
  if (state.busy || state.cont) return undefined;
  const d = await api("/api/orders/back", {});
  if (!d.ok) return undefined;
  work.repeat = null;
  state.opResult = false;
  await gotOrders(d);
  return continuous(orderText(ordersNow()));
}

async function startWork() {
  state.opResult = false;
  work.finished = null;
  if (fixedPlan()) return repeatWork();
  if (!ordersNow() && ordersWait().length) {
    const data = await api("/api/orders/start", {});
    if (!data.ok) return opResult("warn", "주문을 시작하지 못했습니다", [data.reason]);
    await gotOrders(data);
  }
  work.startText = "";
  const now = ordersNow();
  return continuous(now ? `주문 ${now.id} (${now.who}): ${now.lines.map((l) => `${l.spot} ${l.item}`).join(", ")}` : "작업대의 물건을 정한 자리로 모두 옮깁니다.");
}

function saveText(name, text) {
  const a = el("a", { href: URL.createObjectURL(new Blob([`\ufeff${text}`], { type: "text/csv" })), download: name });
  a.click();
  URL.revokeObjectURL(a.href);
}

function wireOrder() {
  document.querySelectorAll("[data-fixed]").forEach((b) => b.addEventListener("click", () => saveFixed({ on: b.dataset.fixed === "1" })));
  $("#od-form").addEventListener("submit", async (e) => {
    e.preventDefault();
    const data = await api("/api/orders/add", { who: $("#od-who").value, names: picked() });
    if (!data.ok) return;
    Object.keys(cart).forEach((k) => delete cart[k]);
    $("#od-say").textContent = `주문 ${data.made.id}을 받았습니다`;
    $("#od-no").textContent = `방금 ${data.made.id}`;
    if (!work.finished) state.opResult = false;
    await gotOrders(data);
    opIdle();
  });
  $("#od-load").addEventListener("click", () => $("#od-file").click());
  $("#od-file").addEventListener("change", async (e) => {
    const file = e.target.files[0];
    e.target.value = "";
    if (!file) return;
    const raw = await file.arrayBuffer();
    let text = new TextDecoder("utf-8").decode(raw);
    if (text.includes("\ufffd")) text = new TextDecoder("euc-kr").decode(raw);  // 엑셀에서 저장한 CSV
    const data = await api("/api/orders/import", { text });
    if (!data.ok) return;
    if ($("#alarm")) $("#alarm").hidden = true;  // 방금 잘못 고른 파일의 안내를 지운다
    $("#od-say").textContent = `주문서에서 ${data.count}건을 읽었습니다`;
    await gotOrders(data);
    opIdle();
  });
  $("#od-clear").addEventListener("click", async () => {
    if (!(await confirmDialog("끝난 주문을 목록에서 지웁니다", "완료했거나 취소한 주문만 지웁니다. 기다리는 주문은 그대로 둡니다.", [], "지우기"))) return;
    const d = await api("/api/orders/delete", { ended: true });
    if (d.ok) await gotOrders(d);
  });
  $("#od-save").addEventListener("click", async () => { const d = await api("/api/orders/file"); if (d.ok) saveText("orders.csv", d.text); });
  $("#od-form-file").addEventListener("click", () => saveText("order_form.csv", `주문번호,주문자,품목,수량\r\n${work.orders.items.map((i, k) => `${k + 1},홍길동,${i.name},1`).slice(0, 1).join("\r\n")}\r\n`));
  loadOrders();
}
