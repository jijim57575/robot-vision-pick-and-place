"use strict";
// 물건 등록 창(「로봇 작업」 화면). 새 물건을 작업대에 놓고 찍은 뒤 이름과 칸만 고른다. AI를 다시 학습시키지 않고, 등록하면 「주문하기」 화면에 바로 나온다.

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
  const fresh = (work.view.objects || []).filter((o) => ["unknown", "size"].includes(o.state) && !o.item), used = work.job.items.map((i) => i.name), taken = [];
  if (!fresh.length) {
    $("#reg-list").replaceChildren();
    return regStep(0, "새 물건이 보이지 않습니다. 이미 등록했거나, 사진 밖에 있거나, 너무 낮을 수 있습니다", "warn");
  }
  $("#reg-list").replaceChildren(...fresh.map((o) => {
    const base = `${colorName(o.sample)} ${o.class_name}`, bad = o.state === "size" || o.class === 9 && (o.size[0] < 36 || o.size[1] > 100);
    let name = base;
    for (let k = 2; used.includes(name); k += 1) name = `${base} ${k}`;
    used.push(name);
    const input = el("input", { value: name, maxLength: 16 }), spot = regSpots(taken), on = el("input", { type: "checkbox", checked: !bad, disabled: bad });
    const card = el("article", { className: bad ? "bad" : "" }, regPhoto(o), el("div", {},
      el("label", {}, "이름", input), el("label", {}, "놓을 칸", spot),
      el("p", { textContent: `크기 ${o.size[0].toFixed(0)} × ${o.size[1].toFixed(0)} mm, 높이 ${o.size[2].toFixed(0)} mm${bad ? ". 지금 그리퍼로 잡을 수 없는 크기입니다" : ""}` })), el("label", { className: "use" }, on, "등록"));
    card.read = () => (on.checked ? { n: o.n, name: input.value, spot: spot.value } : null);
    return card;
  }));
  return regStep(1, `새 물건 ${fresh.length}개를 찾았습니다. 이름과 칸을 확인하세요`, "ok");
}

function setupRegister() {
  $("#reg-open").addEventListener("click", async () => {
    if (state.busy || state.cont) return opShow("warn", "로봇이 멈춘 뒤에 등록하세요", ["지금 하는 작업이 끝나면 다시 누르세요"]);
    await loadJob();
    $("#reg-list").replaceChildren();
    regStep(0, "새 물건을 작업대 왼쪽에 놓고 「사진 찍기」를 누르세요. 로봇은 움직이지 않습니다");
    $("#reg").showModal();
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
    return regDraw();
  });
  $("#reg-save").addEventListener("click", async () => {
    const made = [...$("#reg-list").children].map((c) => c.read()).filter(Boolean);
    if (!made.length) return regStep(1, "등록할 물건을 하나는 고르세요", "warn");
    const data = await api("/api/job/add", { new: made });
    if (!data.ok) return regStep(1, data.reason, "fail");
    state.plan = null;
    state.opResult = false;
    await loadJob(data);
    await loadOrders();
    opIdle();
    $("#reg-list").replaceChildren(...work.job.items.slice(-made.length).map((i) => el("article", {}, el("img", { src: i.photo, alt: "" }), el("div", {}, el("strong", { textContent: i.name }), el("p", { textContent: i.spots.length ? `${spotName(i.spots[0])} 칸` : "칸은 나중에" })))));
    return regStep(3, "등록했습니다. 「주문하기」 화면에 바로 나옵니다", "ok");
  });
}

setupRegister();
