"use strict";
// 그리퍼 맞추기. 로봇이 그리퍼를 벌린 채 잡는 높이까지 내려가 멈추면, 높이와 파지위치 번호를 맞춰 물건마다 저장한다.

function holdSay(text, kind = "") {
  $("#hold-say").textContent = text;
  $("#hold-say").dataset.kind = kind;
}

function holdDraw(d) {
  $("#hold-title").textContent = d.item ? `그리퍼 맞추기: ${d.item}` : "그리퍼 맞추기";
  $("#hold-z").textContent = d.on ? `윗면에서 ${d.depth} mm 아래, 작업대에서 ${d.from_table} mm 위` : "";
  document.querySelectorAll("#hold button:not(#hold-stop), #hold select").forEach((b) => { b.disabled = !d.on && b.id !== "hold-leave"; });
  document.querySelectorAll("[data-z]").forEach((b) => { b.disabled = !d.on || d.closed || (Number(b.dataset.z) < 0 ? d.depth >= d.deep : d.depth <= d.low); });
  $("#hold-wait").textContent = d.on ? `${d.wait}번 신호로 벌림` : "";
  if (d.on) $("#jaw-wait").value = d.wait;
}

async function holdRun(text, path, body) {
  holdSay(text);
  document.querySelectorAll("#hold button:not(#hold-stop)").forEach((b) => { b.disabled = true; });
  const data = await busy(text, () => api(path, body)), now = data.ok ? data : await api("/api/hold");
  holdDraw(now);
  if (!data.ok) holdSay(data.reason, "fail");
  return data;
}

/** 고르는 화면과 맞추는 화면을 바꾼다. */
function holdMode(picking) {
  $("#hold-pick").hidden = !picking;
  $("#hold-box").hidden = $("#hold-foot").hidden = picking;
}

/** 사진을 찍고 알아본 물건을 목록과 사진에 보인다. 로봇은 움직이지 않는다. */
async function holdLook() {
  holdMode(true);
  $("#hold-title").textContent = "어느 물건 앞으로 갈까요?";
  $("#hold-list").replaceChildren();
  $("#hold-map").replaceChildren();
  $("#hold-again").disabled = true;
  holdSay("사진을 찍는 중입니다. 로봇은 움직이지 않습니다");
  const d = await busy("물건을 찾는 중", () => api("/api/hold/look", {}));
  $("#hold-again").disabled = false;
  if (!d.ok) return holdSay(d.reason, "fail");
  const [w, h] = d.size || [1280, 1024], svg = $("#hold-map");
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  svgAdd(svg, "image", { href: `/api/image/scene?t=${Date.now()}`, width: w, height: h });
  $("#hold-list").replaceChildren(...d.objects.map((o, i) => {
    const shape = svgAdd(svg, "polygon", { points: o.outline.map((p) => p.join(",")).join(" "), class: o.ok ? "hold-shape" : "hold-shape off" });
    const x = o.outline.reduce((t, p) => t + p[0], 0) / o.outline.length, y = o.outline.reduce((t, p) => t + p[1], 0) / o.outline.length;
    svgAdd(svg, "text", { x, y, class: "hold-no" }).textContent = i + 1;
    const b = el("button", { type: "button", className: o.ok ? "btn" : "btn no", disabled: !o.ok }, el("strong", { textContent: `${i + 1}. ${o.name}` }), el("span", { textContent: o.ok ? `굵기 ${o.size[1].toFixed(0)} mm` : o.why }));
    if (o.ok) for (const x of [b, shape]) x.addEventListener("click", () => holdGo(o));
    return el("li", {}, b);
  }));
  return holdSay(d.objects.some((o) => o.ok) ? "목록이나 사진에서 고르세요" : "갈 수 있는 물건이 없습니다. 물건을 사진 안쪽에 놓고 다시 찍으세요", d.objects.some((o) => o.ok) ? "" : "warn");
}

async function holdGo(o) {
  if (state.busy) return;
  if (!(await confirmDialog(`로봇이 「${o.name}」 앞까지 내려갑니다`, "그리퍼를 벌린 채 잡는 높이에서 멈춥니다. 물건은 잡지 않습니다.", ["비상정지에 손을 올린 사람이 있습니다", "로봇 주변에 아무도 없습니다"], "네, 내려갑니다"))) return;
  holdMode(false);
  $("#hold-stop").hidden = false;  // 내려가는 동안에만 쓸모가 있다
  const data = await holdRun(`${o.name} 앞으로 가는 중입니다`, "/api/hold/start", { n: o.n, confirm: true, estop_ok: true });
  $("#hold-stop").hidden = true;
  if (data.ok) return holdReady(data);
  $("#hold-pick").hidden = false;  // 다른 물건을 고를 수 있게 목록을 다시 보인다
  $("#hold-box").hidden = $("#hold-foot").hidden = true;
  document.querySelectorAll("#hold-pick button").forEach((b) => { b.disabled = b.classList.contains("no"); });
}

function holdReady(data) {
  holdMode(false);
  holdDraw(data);
  $("#hold-grip").value = data.grip || 1;
  $("#hold-how").textContent = data.own ? "저장한 번호" : data.grip ? "폭에 맞춰 고른 번호" : "";
  holdSay("벌린 채 멈췄습니다. 손을 넣기 전에 비상정지를 누르세요", "warn");
}

async function holdStart() {
  if (state.busy || state.cont) return;
  const now = await api("/api/hold");
  if (!now.on && !(await gripChecked())) return;
  $("#hold").showModal();
  $("#hold-stop").hidden = true;
  if (now.on) holdReady(now);
  else holdLook();
}
$("#hold-again").addEventListener("click", holdLook);

$("#hold-grip").replaceChildren(...Array.from({ length: 10 }, (_, i) => el("option", { value: i + 1, textContent: `${i + 1}번` })));
document.querySelectorAll("[data-hold]").forEach((b) => b.addEventListener("click", holdStart));
document.querySelectorAll("[data-z]").forEach((b) => b.addEventListener("click", async () => {
  if ((await holdRun("높이를 바꾸는 중입니다", "/api/hold/do", { act: "z", value: Number(b.dataset.z) })).ok) holdSay("높이를 바꿨습니다", "ok");
}));
$("#hold-close").addEventListener("click", async () => {
  const n = Number($("#hold-grip").value), d = await holdRun("닫는 중입니다", "/api/hold/do", { act: "close", value: n });
  if (d.ok) holdSay(`파지위치 ${n}번 신호(${d.sent})를 보냈습니다. 닫히지 않았으면 JRT 프로그램에서 ${n}번을 그리퍼에 저장했는지 보세요`);
});
document.querySelectorAll("[data-open]").forEach((b) => b.addEventListener("click", async () => {
  const n = Number(b.dataset.open);
  if ((await holdRun("벌리는 중입니다", "/api/hold/do", { act: "open", value: n })).ok) holdSay(`대기위치 ${n}번 신호를 보냈습니다. 눈으로 보고 덜 벌어졌으면 JRT 프로그램에서 ${n}번에 저장된 값을 확인하세요`);
}));
$("#hold-save").addEventListener("click", async () => {
  const d = await holdRun("저장하는 중입니다", "/api/hold/save", { grip: Number($("#hold-grip").value) });
  if (d.ok) holdSay(`${d.item}: 파지위치 ${d.grip}번, 윗면에서 ${d.saved_depth} mm 아래로 저장했습니다. 다음부터 이 값으로 잡습니다`, "ok");
});
$("#hold-leave").addEventListener("click", () => $("#hold").close());
$("#hold-stop").addEventListener("click", () => { stop(); holdSay("다음 이동부터 하지 않습니다. 지금 움직이는 것을 바로 세우려면 펜던트 비상정지를 누르세요", "warn"); });
$("#hold").addEventListener("cancel", (e) => { if (state.busy) e.preventDefault(); });
$("#hold").addEventListener("close", async () => {
  if (!(await api("/api/hold")).on) return;
  notice($("#test-notice"), "warn", "로봇이 물건 앞에 그대로 있습니다", "이어서 맞추려면 「잡기 직전에 멈추기」, 올리려면 「촬영 대기 자세로 보내기」를 누르세요.");
});

// ---------- 파지위치 자동 고르기와 힘 빼기 ----------

function gripDraw(d) {
  for (const input of $("#grip-form").querySelectorAll("input")) input.value = d.table[input.name] ?? "";
  const few = ["1", "2", "3", "4"].filter((n) => d.table[n] !== undefined).length < 2;
  $("#grip-say").textContent = few ? "아직 자동으로 고르지 않습니다. 저장한 번호가 없는 물건은 정해 둔 번호로 잡습니다." : d.items.map((i) => `${i.name}${i.width ? ` ${i.width.toFixed(0)} mm` : ""} → ${i.grip ? `${i.grip}번${i.own ? "(직접 저장)" : ""}` : "정해 둔 번호"}`).join(",  ");
}

async function gripLoad() {
  const d = await api("/api/grip/table");
  if (d.ok) gripDraw(d);
}

$("#grip-form").addEventListener("submit", async (e) => {
  e.preventDefault();
  const table = {};
  for (const input of $("#grip-form").querySelectorAll("input")) if (input.value !== "") table[input.name] = Number(input.value);
  const d = await api("/api/grip/set", { table });
  if (d.ok) gripDraw(d);
  else $("#grip-say").textContent = d.reason;
});
$("#grip-auto").addEventListener("click", async () => {
  if (!(await confirmDialog("물건마다 저장한 파지위치 번호를 지웁니다", "모든 물건을 폭에 맞춰 자동으로 고릅니다. 높이는 그대로 둡니다.", [], "지우고 자동으로"))) return;
  const d = await api("/api/grip/auto", {});
  if (d.ok) gripDraw(d);
});
document.querySelector("[data-sub=test]").addEventListener("click", gripLoad);

/** 그리퍼만 여닫는다. 열기와 「그리퍼 힘 빼기」는 같은 동작이다. */
async function moveJaw(act, wait = 1) {
  if (state.busy || state.cont) return;
  const shut = act === "close", n = Number($("#jaw-grip").value), what = shut ? "닫기" : "열기";
  const ask = shut ? ["그리퍼를 닫습니다", `파지위치 ${n}번으로 닫힙니다. 로봇은 움직이지 않습니다.`, ["손가락이 턱 사이에 없습니다"], "닫기"]
    : ["그리퍼를 벌립니다", "잡고 있던 힘이 풀립니다. 로봇은 움직이지 않습니다.", ["잡고 있는 물건은 바로 떨어집니다. 작업대 가까이에 있거나 손으로 받치고 있습니다", "손가락이 턱 사이에 없습니다"], "벌리기"];
  if (!(await confirmDialog(...ask))) return;
  const d = await busy(`그리퍼 ${what} 중`, () => api("/api/grip/jaw", { act, grip: shut ? n : wait, confirm: true, estop_ok: true }));
  notice($("#test-notice"), d.ok ? "ok" : "fail", d.ok ? `그리퍼 ${what} 신호를 보냈습니다` : `그리퍼 ${what}를 못 했습니다`, d.reason || "", d.detail || "");
  if (d.ok) opIdle();
  else opResult("fail", ...cause(d.reason, `그리퍼 ${what}를 못 했습니다`), d.reason || "");
}
$("#jaw-off").addEventListener("click", async () => {
  if (state.busy || state.cont) return;
  const d = await busy("그리퍼 신호 끄는 중", () => api("/api/grip/jaw", { act: "off", confirm: true, estop_ok: true }));
  notice($("#test-notice"), d.ok ? "ok" : "fail", d.ok ? "그리퍼 신호를 껐습니다" : "그리퍼 신호를 끄지 못했습니다", d.reason || "", d.detail || "");
});
$("#jaw-grip").replaceChildren(...Array.from({ length: 4 }, (_, i) => el("option", { value: i + 1, textContent: `${i + 1}번` })));
$("#jaw-close").addEventListener("click", () => moveJaw("close"));
document.querySelectorAll("[data-loosen]").forEach((b) => b.addEventListener("click", () => moveJaw("open", b.closest("li") ? Number($("#jaw-wait").value) : null)));
