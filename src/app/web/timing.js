"use strict";
// 시간 기록: 물건 하나 옮길 때마다 어느 구간에 몇 초 걸렸는지 막대로 보여 주고, 표와 엑셀 파일로도 준다.

const PART_COLOR = { "찍고 찾기": "#1f7fc4", "계산과 점검": "#8a99a3", 집기: "#e2691e", "옮겨 놓기": "#1f7a45", "그리퍼 여닫기": "#7a4fb0", "홈 복귀": "#d9a400" };
let timing = null, timingAsTable = false;

const meanOf = (list) => (list.length ? list.reduce((a, b) => a + b, 0) / list.length : 0);
const timingRows = () => timing.rows.filter((r) => !$("#timing-kind").value || r["종류"] === $("#timing-kind").value);

async function loadTiming() {
  const data = await api("/api/timing");
  if (!data.ok) return;
  timing = data;
  drawTiming();
}

function timingBar(name, parts, most, note) {
  const total = timing.parts.reduce((s, p) => s + parts[p], 0);
  const bar = el("div", { className: "tbar" }, ...timing.parts.filter((p) => parts[p] > 0).map((p) => {
    const part = el("span", { title: `${p} ${parts[p].toFixed(1)}초`, textContent: parts[p] / most > 0.045 ? parts[p].toFixed(1) : "" });
    part.style.cssText = `width:${(parts[p] / most) * 100}%;background:${PART_COLOR[p]}`;
    return part;
  }));
  return el("li", {}, el("b", { textContent: name }), bar, el("strong", { textContent: `${total.toFixed(1)}초` }), el("small", { textContent: note }));
}

function drawTiming() {
  const rows = timingRows(), whole = rows.filter((r) => r.parts["집기"] > 0 && r.parts["옮겨 놓기"] > 0);
  $("#timing-wrap").hidden = !timingAsTable;
  $("#timing-chart").hidden = timingAsTable;
  $("#timing-swap").textContent = timingAsTable ? "그래프로 보기" : "표로 보기";
  $("#timing-save").disabled = !rows.length;
  const avg = Object.fromEntries(timing.parts.map((p) => [p, meanOf(whole.map((r) => r.parts[p]))])), total = meanOf(whole.map((r) => r["합계"]));
  const top = timing.parts.reduce((a, b) => (avg[b] > avg[a] ? b : a));
  $("#timing-say").textContent = whole.length ? `끝까지 옮긴 ${whole.length}회 평균 ${total.toFixed(1)}초. 가장 오래 걸린 구간은 「${top}」 ${avg[top].toFixed(1)}초(${Math.round((avg[top] / total) * 100)}%)입니다` : "끝까지 옮긴 기록이 없습니다";
  const shown = whole.slice(-10).reverse(), most = Math.max(1, total, ...shown.map((r) => r["합계"]));
  $("#timing-chart").replaceChildren(
    el("p", { className: "key" }, ...timing.parts.map((p) => { const dot = el("i"); dot.style.background = PART_COLOR[p]; return el("span", {}, dot, p); })),
    el("ol", {}, ...(whole.length ? [timingBar("평균", avg, most, `${whole.length}회`), ...shown.map((r) => timingBar(r["시각"], r.parts, most, r["속도"] ? `${r["속도"]} mm/s` : ""))] : [])),
  );
  const cell = (tag, text) => el(tag, { textContent: text });
  $("#timing-table").replaceChildren(
    el("tr", {}, ...["#", "종류", "시각", "속도", ...timing.cols].map((c) => cell("th", c))),
    ...rows.map((r, i) => el("tr", {}, cell("td", i + 1), cell("td", r["종류"]), cell("td", r["시각"]), cell("td", r["속도"] || "-"), ...timing.cols.map((c) => cell("td", r[c] ? r[c].toFixed(1) : "-")))),
  );
}

function wireTiming() {
  $("#timing-kind").addEventListener("change", drawTiming);
  $("#timing-swap").addEventListener("click", () => { timingAsTable = !timingAsTable; drawTiming(); });
  $("#timing-save").addEventListener("click", () => {
    const head = ["종류", "날짜", "시각", "속도(mm/s)", ...timing.parts, ...timing.cols];
    const lines = timingRows().map((r) => [r["종류"], r["날짜"], r["시각"], r["속도"] ?? "", ...timing.parts.map((p) => r.parts[p]), ...timing.cols.map((c) => r[c])].join(","));
    saveText(`time_log_${timing.rows.at(-1)["날짜"]}.csv`, `${[head.join(","), ...lines].join("\r\n")}\r\n`);
  });
}

window.addEventListener("load", wireTiming);
