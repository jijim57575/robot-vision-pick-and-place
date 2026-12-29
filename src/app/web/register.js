"use strict";
// 물건 등록 창(「로봇 작업」 화면). 새 물건을 작업대에 놓고 찍은 뒤 이름과 칸만 고른다. AI를 다시 학습시키지 않고, 등록하면 「주문하기」 화면에 바로 나온다.
// 등록한 뒤 「자동 촬영하고 학습」을 누르면 로봇이 물건을 정한 자리와 각도로 옮기며 찍고 이어서 AI를 가르친다. 손으로 옮기며 찍어도 학습 사진이 모이고, 「AI 학습 시작」을 누르면 그 사진으로 AI 모델까지 가르친다.

function regStep(n, say = "", kind = "") {
  [...$("#reg-steps").children].forEach((li, i) => { li.className = i < n ? "ok" : i === n ? "now" : ""; });
  $("#reg-say").textContent = say;
  $("#reg-say").dataset.kind = kind;
  $("#reg-shoot").textContent = n ? "다시 찍기" : "사진 찍기";
  $("#reg-save").hidden = n !== 1;
}

/** 이 물건을 놓을 칸. 비어 있는 칸을 먼저 골라 둔다. */
function regSpots(taken) {
  const pick = el("select", {}, ...work.job.spots.map((s) => {
    const owner = work.job.items.find((i) => i.spots.includes(s.id));
    return el("option", { value: s.id, textContent: owner ? `${s.name} (지금 ${owner.name})` : `${s.name} (비어 있음)` });
  }), el("option", { value: "", textContent: "나중에 정하기" }));
  const free = work.job.spots.find((s) => !taken.includes(s.id) && !work.job.items.some((i) => i.spots.includes(s.id)));
  pick.value = free ? free.id : "";
  if (free) taken.push(free.id);
  return pick;
}

/** 사진에서 이 물건만 잘라 보여 준다. */
function regPhoto(o) {
  const xs = o.outline.map((p) => p[0]), ys = o.outline.map((p) => p[1]), x = Math.min(...xs) - 12, y = Math.min(...ys) - 12;
  const svg = document.createElementNS(SVG_NS, "svg");
  svg.setAttribute("viewBox", `${x} ${y} ${Math.max(...xs) - x + 12} ${Math.max(...ys) - y + 12}`);
  svgAdd(svg, "image", { href: `/api/image/scene?t=${Date.now()}`, width: work.view.size[0], height: work.view.size[1], style: "filter: brightness(1.8)" });
  svgAdd(svg, "polygon", { points: o.outline.map((p) => p.join()).join(" "), fill: "none", stroke: "#1f7fc4", "stroke-width": 5 });
  return svg;
}

function regDraw() {
  const rows = work.view.objects || [], isNew = (o) => !o.item && (o.flat || ["unknown", "size"].includes(o.state));
  const fresh = [...rows.filter(isNew), ...rows.filter((o) => !isNew(o) && !work.job.items.some((i) => i.id === o.item && i.learn))], used = work.job.items.map((i) => i.name), taken = [];
  const known = rows.filter((o) => work.job.items.some((i) => i.id === o.item && i.learn));
  if (!fresh.length) {
    $("#reg-list").replaceChildren();
    if (known.length) return regStep(0, `${known[0].name} 확인. 자리와 방향을 바꿔 더 찍거나 「자동 촬영하고 학습」을 누르세요`, "ok");
    return regStep(0, !work.table ? "빈 작업대 사진이 없어 검은 물건을 찾지 못합니다. 「설정」에서 빈 작업대를 다시 찍으세요" : "물건이 보이지 않습니다. 사진 밖에 있거나 너무 낮을 수 있습니다", "warn");
  }
  $("#reg-list").replaceChildren(...fresh.map((o) => {
    const base = `${colorName(o.sample)} ${o.class_name}`, old = !isNew(o), bad = ["size", "shape"].includes(o.state) || (o.class > 3 || old) && (o.size[0] < 36 || o.size[1] > 100);
    let name = base;
    for (let k = 2; used.includes(name); k += 1) name = `${base} ${k}`;
    used.push(name);
    const input = el("input", { value: name, maxLength: 16 }), spot = regSpots(taken), on = el("input", { type: "checkbox", checked: !bad && !old && !(o.flat && fresh.some((x) => isNew(x) && !x.flat)), disabled: bad });
    const tall = el("input", { type: "number", min: 11, max: 80, step: 1, value: o.flat ? "" : Math.round(o.size[2]), placeholder: "자로 잰 높이" });
    const near = work.job.items.find((i) => i.size && !rows.some((x) => x.item === i.id) && (i.class > 3) === (o.class > 3) && [0, 1].every((k) => Math.abs(i.size[k] - o.size[k]) < 20));
    const which = el("select", {}, el("option", { value: "", textContent: "새 물건" }), ...work.job.items.filter((i) => (i.class > 3) === (o.class > 3)).map((i) => el("option", { value: i.name, textContent: `등록한 「${i.name}」` })));
    if (near) which.value = near.name;
    const card = el("article", { className: bad ? "bad" : "" }, regPhoto(o), el("div", {},
      el("label", {}, "무엇인가", which), el("label", { className: "only-new" }, "이름", input), el("label", { className: "only-new" }, "놓을 칸", spot), el("label", {}, "높이 mm", tall),
      el("p", { textContent: [`크기 ${o.size[0].toFixed(0)} × ${o.size[1].toFixed(0)} mm`, o.flat && "검거나 번들거려 높이를 못 쟀습니다. 자로 재어 적으세요", old && `지금은 「${o.name}」로 봅니다. 아니면 「등록」을 켜세요`, bad && (o.state === "shape" ? "둥글지 않아 이 그리퍼로 잡기 어렵습니다" : "지금 그리퍼로 잡을 수 없는 크기입니다"), o.near && "높아서 카메라에 너무 가깝습니다. 높이를 자로 재어 확인하세요"].filter(Boolean).join(". ") })), el("label", { className: "use" }, on, "등록"));
    card.flat = o.flat;
    const swap = () => card.querySelectorAll(".only-new").forEach((x) => { x.hidden = Boolean(which.value); });  // 이미 등록한 물건이면 이름과 칸은 그대로 두고, 이번에 본 크기와 색만 더한다
    which.addEventListener("change", swap);
    swap();
    card.read = () => (on.checked ? { n: o.n, name: which.value || input.value, spot: spot.value, tall: tall.value === "" ? null : Number(tall.value) } : null);
    return card;
  }));
  const count = rows.filter(isNew).length;
  return count ? regStep(1, `새 물건 ${count}개를 찾았습니다. 이름과 칸을 확인하세요`, "ok") : regStep(1, "모두 아는 물건으로 봤습니다. 잘못 알아본 물건만 「등록」을 켜세요", "warn");
}

/** 가르칠 물건마다 모인 사진 수와 학습 진행. 배우는 동안 2초마다 다시 읽는다. */
async function drawLearn() {
  const data = await api("/api/learn");
  if (!data.ok) return;
  $("#reg-learn").hidden = !data.items.length;
  $("#learn-items").replaceChildren(...data.items.map((i) => el("span", { className: i.done ? "done" : "", textContent: i.done ? `${i.name}: AI가 배움` : `${i.name}: 사진 ${i.count}장${i.count < data.need ? ` (${data.need}장부터 학습)` : ""}` })));
  const ready = data.items.some((i) => i.count >= data.need), left = data.on && data.step > 4 ? Math.ceil((Date.now() / 1000 - data.started) / data.step * (data.all - data.step) / 60) : 0;
  $("#learn-say").textContent = data.on ? `${data.say}${left ? `. 약 ${left}분 남음` : ""}` : data.say || (ready ? "사진이 모였습니다. 배우는 동안 로봇과 카메라는 쓸 수 없습니다" : `학습하지 않아도 옮길 수 있습니다. ${data.need}장이 모이면 AI에게 가르칠 수 있습니다`);
  $("#learn-say").dataset.kind = data.on ? "" : data.kind;
  $("#learn-bar").hidden = !data.on;
  $("#learn-bar").max = data.all || 1;
  $("#learn-bar").value = data.step;
  $("#learn-go").textContent = data.on ? "학습 멈추기" : "AI 학습만 시작";
  $("#learn-go").disabled = !data.on && !ready;
  $("#learn-go").dataset.on = data.on ? "1" : "";
  drawLearn.items = data.items;
  $("#auto-go").hidden = data.on || !state.real;
  $("#auto-go").disabled = state.cont || state.busy;
  $("#auto-stop").hidden = !state.cont;  // 창이 열려 있으면 화면 위 「정지」를 누를 수 없다
  $("#reg-shoot").disabled = data.on || state.cont;
  clearTimeout(drawLearn.timer);
  if (data.on) drawLearn.timer = setTimeout(drawLearn, 2000);
}

/** 로봇이 물건을 옮기며 찍고, 다 모이면 바로 학습을 시작한다. 가르칠 물건은 지금 사진에 보이는 등록한 물건이다. */
async function autoShoot() {
  if (state.busy || state.cont) return undefined;
  const seen = (work.view.objects || []).map((o) => o.item), item = (drawLearn.items || []).find((i) => seen.includes(i.id)) || (drawLearn.items || []).filter((i) => !i.done).at(-1);
  if (!item) return regStep(0, "가르칠 물건을 먼저 등록하세요", "warn");
  if (!(await confirmDialog("로봇이 약 5분 동안 움직입니다", `「${item.name}」을 8곳에 옮기며 사진을 찍고, 이어서 AI를 가르칩니다.`, ["비상정지에 손을 올린 사람이 있습니다", "로봇 주변에 아무도 없습니다", `작업대에 「${item.name}」 하나만 있습니다`], "네, 시작합니다"))) return undefined;
  state.cont = true;
  state.stopAsked = false;
  drawLearn();
  try {
    for (let i = 0; i < 12; i += 1) {
      regStep(0, i ? "로봇이 놓은 자리를 찍는 중입니다" : "물건을 찾는 중입니다");
      const shot = await busy("학습 사진을 찍는 중", () => api("/api/auto/shoot", { first: i === 0, item: item.id }));
      if (!shot.ok) return regStep(0, `멈췄습니다: ${shot.reason}`, "fail");
      await drawLearn();
      if (shot.done) break;
      if (state.stopAsked) return regStep(0, "정지했습니다. 찍은 사진은 남아 있습니다", "warn");
      regStep(0, `${shot.next + 1} / ${shot.count}번 자리로 옮기는 중입니다. 사진 ${shot.kept}장`);
      const moved = await busy("로봇이 움직이는 중 — 멈추려면 펜던트 비상정지", () => api("/api/auto/move", { confirm: true, estop_ok: true }));
      if (!moved.ok) return regStep(0, `멈췄습니다: ${moved.reason}`, "fail");
      if (state.stopAsked) return regStep(0, "정지했습니다. 찍은 사진은 남아 있습니다", "warn");
    }
    const data = await api("/api/learn/start", {});
    if (!data.ok) return regStep(0, data.reason, "fail");
    return regStep(3, "다 찍었습니다. 물건을 치워도 됩니다. 이제 AI가 배웁니다", "ok");
  } finally {
    state.cont = false;
    await loadJob();
    refreshButtons();
    drawLearn();
  }
}

function setupRegister() {
  $("#auto-go").addEventListener("click", autoShoot);
  $("#auto-stop").addEventListener("click", () => { regStep(0, "정지를 요청했습니다. 지금 하던 이동이 끝나면 멈춥니다", "warn"); stop(); });
  $("#reg-open").addEventListener("click", async () => {
    if (state.busy || state.cont) return opShow("warn", "로봇이 멈춘 뒤에 등록하세요", ["지금 하는 작업이 끝나면 다시 누르세요"]);
    await loadJob();
    $("#reg-list").replaceChildren();
    regStep(0, "새 물건을 작업대 왼쪽에 놓고 「사진 찍기」를 누르세요. 로봇은 움직이지 않습니다");
    $("#reg").showModal();
    drawLearn();
    return undefined;
  });
  $("#reg-close").addEventListener("click", () => $("#reg").close());
  $("#reg-shoot").addEventListener("click", async () => {
    regStep(0, "사진을 찍고 찾는 중입니다");
    $("#reg-shoot").disabled = true;
    const data = await busy("물체를 찾는 중", () => api("/api/job/look", {}));
    $("#reg-shoot").disabled = false;
    if (!data.ok) return regStep(0, data.reason, "fail");
    await loadJob(data);
    drawLearn();
    return regDraw();
  });
  $("#learn-go").addEventListener("click", async () => {
    const data = await api($("#learn-go").dataset.on ? "/api/learn/stop" : "/api/learn/start", {});
    if (!data.ok) return regStep(0, data.reason, "fail");
    return drawLearn();
  });
  $("#reg-save").addEventListener("click", async () => {
    const made = [...$("#reg-list").children].map((c) => c.read()).filter(Boolean);
    if (!made.length) return regStep(1, "등록할 물건을 하나는 고르세요", "warn");
    const empty = [...$("#reg-list").children].find((c) => (c.read() || {}).tall === null && c.flat);
    if (empty) {
      empty.querySelector("input[type=number]").focus();
      return regStep(1, `「${empty.read().name}」의 높이(mm)를 자로 재어 적으세요. 등록할 물건이 아니면 「등록」을 끄세요`, "warn");
    }
    const data = await api("/api/job/add", { new: made });
    if (!data.ok) return regStep(1, data.reason, "fail");
    state.plan = null;
    state.opResult = false;
    await loadJob(data);
    await loadOrders();
    opIdle();
    $("#reg-list").replaceChildren(...work.job.items.filter((i) => made.some((m) => m.name.trim() === i.name)).map((i) => el("article", {}, el("img", { src: i.photo, alt: "" }), el("div", {}, el("strong", { textContent: i.name }), el("p", { textContent: i.spots.length ? `${spotName(i.spots[0])} 칸` : "칸은 나중에" })))));
    drawLearn();
    return regStep(3, "등록했습니다. 「주문하기」 화면에 바로 나옵니다", "ok");
  });
}

setupRegister();
