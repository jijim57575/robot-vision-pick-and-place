"use strict";
// 「설정 → 벽·상자」. 위에서 본 그림에 네모를 그려 로봇이 피해야 할 벽과 상자를 정한다. 좌표는 사진 픽셀이고, 서버가 로봇 좌표로 바꿔 저장한다.

const around = { boxes: [], data: null, drag: null };
const AR_VIEW = [-2300, -1500, 5900, 4600];  // 사진(1280 × 1024)을 가운데 두고 둘레를 넓게 본다

function arPoint(e) {
  const p = new DOMPoint(e.clientX, e.clientY).matrixTransform($("#ar-map").getScreenCTM().inverse());
  return [Math.round(p.x), Math.round(p.y)];
}

const arBox = ([x0, y0], [x1, y1]) => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const arCm = (px) => Math.round(px / around.data.mm / 10);
const arShape = (points) => points.map((p) => p.join()).join(" ");

function arDraw() {
  const svg = $("#ar-map"), d = around.data, words = { class: "ar-text", "text-anchor": "middle" };
  svg.setAttribute("viewBox", AR_VIEW.join(" "));
  svg.replaceChildren();
  svgAdd(svg, "rect", { x: AR_VIEW[0], y: AR_VIEW[1], width: AR_VIEW[2], height: AR_VIEW[3], class: "ar-floor" });
  if (d.photo) svgAdd(svg, "image", { href: `/api/image/scene?t=${work.photo}`, width: d.size[0], height: d.size[1] });
  svgAdd(svg, "rect", { width: d.size[0], height: d.size[1], class: "ar-photo" });
  svgAdd(svg, "polygon", { points: arShape(d.work), class: "ar-work" });
  svgAdd(svg, "circle", { cx: d.base[0], cy: d.base[1], r: 70 * d.mm, class: "ar-base" });
  svgAdd(svg, "text", { ...words, x: d.base[0], y: d.base[1] + 35 }, "로봇 받침");
  svgAdd(svg, "text", { ...words, x: d.size[0] / 2, y: -50 }, "카메라가 보는 곳");
  around.boxes.forEach((b) => {
    svgAdd(svg, "polygon", { points: arShape(b.px), class: "ar-box" });
    svgAdd(svg, "text", { ...words, x: (b.px[0][0] + b.px[2][0]) / 2, y: (b.px[0][1] + b.px[2][1]) / 2 + 35 }, b.name);
  });
  if (around.drag) svgAdd(svg, "polygon", { points: arShape(arBox(...around.drag)), class: "ar-box new" });
}

function arSay(text, kind = "") {
  $("#ar-say").textContent = text;
  $("#ar-say").dataset.kind = kind;
}

function arList() {
  $("#ar-list").replaceChildren(...(around.boxes.length ? around.boxes.map((b, i) => {
    const name = el("input", { value: b.name, maxLength: 16 }), top = el("input", { type: "number", min: 10, max: 2000, step: 10, value: b.top ?? "", placeholder: "높이" }), off = el("button", { type: "button", className: "btn btn-quiet", textContent: "지우기" });
    const side = (p, q) => arCm(Math.hypot(p[0] - q[0], p[1] - q[1]));
    name.addEventListener("input", () => { b.name = name.value; arDraw(); });
    top.addEventListener("input", () => { b.top = top.value === "" ? null : Number(top.value); });
    off.addEventListener("click", () => { around.boxes.splice(i, 1); arDraw(); arList(); arSay("지웠습니다. 「저장」을 눌러야 적용됩니다", "warn"); });
    return el("li", {}, el("label", {}, "이름", name), el("label", {}, "높이 mm", top), el("span", { textContent: `${side(b.px[0], b.px[1])} × ${side(b.px[1], b.px[2])} cm` }), off);
  }) : [el("li", { className: "none", textContent: "그린 것이 없습니다. 사진 밖에 있는 벽과 상자는 그려야 피해 갑니다." })]));
}

function arShow(d) {
  around.data = d;
  around.boxes = d.boxes;
  arDraw();
  arList();
}

$("#ar-map").addEventListener("pointerdown", (e) => {
  if (!around.data || state.busy || state.cont) return;
  $("#ar-map").setPointerCapture(e.pointerId);
  around.drag = [arPoint(e), arPoint(e)];
});
$("#ar-map").addEventListener("pointermove", (e) => {
  if (!around.drag) return;
  around.drag[1] = arPoint(e);
  arDraw();
  arSay(`${arCm(Math.abs(around.drag[1][0] - around.drag[0][0]))} × ${arCm(Math.abs(around.drag[1][1] - around.drag[0][1]))} cm`);
});
$("#ar-map").addEventListener("pointerup", () => {
  const made = around.drag;
  around.drag = null;
  if (made && Math.abs(made[0][0] - made[1][0]) > 40 && Math.abs(made[0][1] - made[1][1]) > 40) {
    around.boxes.push({ name: `상자 ${around.boxes.length + 1}`, top: null, px: arBox(...made) });
    arList();
    arSay("이름과 작업대에서 잰 높이를 적고 「저장」을 누르세요", "warn");
    $("#ar-list li:last-child input[type=number]").focus();
  }
  if (around.data) arDraw();
});
$("#ar-save").addEventListener("click", async () => {
  const empty = around.boxes.find((b) => !b.top);
  if (empty) return arSay(`「${empty.name}」의 높이를 적으세요`, "warn");
  const d = await api("/api/around/set", { boxes: around.boxes });
  if (!d.ok) return arSay(d.reason, "fail");
  arShow(d);
  state.plan = null;
  return arSay(d.boxes.length ? `저장했습니다. ${d.boxes.length}개를 피해 갑니다` : "저장했습니다. 그린 것이 없습니다", "ok");
});
document.querySelector("[data-sub=around]").addEventListener("click", async () => {
  const d = await api("/api/around");
  if (d.ok) arShow(d);
  else arSay(d.reason, "fail");
});
