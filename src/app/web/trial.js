"use strict";
// 「시험 결과」: 고정 주문을 되풀이한 결과(orders/trials.csv)를 발표에 바로 넣을 16:9 그림 한 장으로 그린다.

const GOAL_S = 90, GOAL_RATE = 95;  // 기획안의 목표
const TR_FONT = "'Malgun Gothic', 'Noto Sans KR', sans-serif", INK = "#1a1a18", SUB = "#6b6b64", LINE = "#dcdcd5", GREEN = "#13713a", RED = "#c81e1e", GRAY = "#8a8a82";
let trialData = null;

const trialPack = () => trialData[$("#tr-when").value][$("#tr-how").value];

function drawTrial() {
  const svg = $("#tr-pic"), { rows, sum } = trialPack();
  svg.replaceChildren();
  const text = (x, y, size, s, more = {}) => svgAdd(svg, "text", { x, y, "font-size": size, "font-family": TR_FONT, fill: INK, ...more }, s);
  svgAdd(svg, "rect", { width: 1600, height: 900, fill: "#ffffff" });
  if (!sum.tries) {
    text(800, 430, 44, "아직 시험한 기록이 없습니다", { "text-anchor": "middle", "font-weight": 700 });
    text(800, 490, 28, "「로봇 작업 → 고정 주문」에서 반복 횟수를 정하고 시작하세요", { "text-anchor": "middle", fill: SUB });
    return;
  }
  const kinds = [...new Set(rows.map((r) => r["방법"]).filter(Boolean))], speeds = [...new Set(rows.map((r) => r["속도(mm/s)"]).filter(Boolean))], days = [...new Set(rows.map((r) => r["시각"].slice(5, 10).replace("-", "/")))];
  text(80, 108, 52, `주문 ${sum.tries}번 가운데 ${sum.good}번을 멈추지 않고 담았습니다`, { "font-weight": 700 });
  text(80, 158, 26, `한 번에 물건 ${[...new Set(rows.map((r) => r["물건 수"]))].join(", ")}개 · 물건 놓는 자리: ${kinds.join(", ")} · ${speeds.join(", ")} mm/s · ${days.join(", ")}`, { fill: SUB });
  const box = [
    ["성공률", `${sum.rate}%`, `목표 ${GOAL_RATE}% · 물건 ${sum.items}개 중 ${sum.right}개`],
    ["평균 시간", sum.time === null ? "—" : `${Math.round(sum.time)}초`, sum.time === null ? "" : `목표 ${GOAL_S}초 · 담는 데만 ${Math.round(sum.work)}초`],
    ["가장 빠름 / 느림", sum.fast === null ? "—" : `${sum.fast} / ${sum.slow}초`, "주문 시작부터 사진 확인까지"],
    ["칸 가운데와 차이", sum.off === null ? "—" : `${sum.off.toFixed(1)} mm`, sum.off === null ? "" : `평균, 가장 큰 값 ${sum.off_max.toFixed(1)} mm · 사진으로 잼`],
  ];
  box.forEach(([label, value, small], i) => {
    const x = 80 + i * 365;
    if (i) svgAdd(svg, "line", { x1: x - 22, x2: x - 22, y1: 212, y2: 362, stroke: LINE, "stroke-width": 2 });
    text(x, 238, 26, label, { fill: SUB });
    text(x, 312, 62, value, { "font-weight": 700 });
    text(x, 354, 20, small, { fill: SUB });
  });
  // 회차별 시간 막대. 멈춘 회는 시간이 없으므로 이유를 적는다
  const shown = rows.filter((r) => r["결과"] !== "사람이 정지").slice(-20), left = 150, top = 440, bottom = 790, wide = 1370, step = wide / shown.length, high = Math.max(GOAL_S * 1.15, ...shown.map((r) => Number(r["확인까지(초)"]) || 0)) * 1.08, at = (v) => bottom - ((bottom - top) * v) / high;
  text(80, 416, 24, "회차별 걸린 시간(초)", { "font-weight": 700 });
  svgAdd(svg, "line", { x1: left, x2: left + wide, y1: bottom, y2: bottom, stroke: INK, "stroke-width": 2 });
  svgAdd(svg, "line", { x1: left, x2: left + wide, y1: at(GOAL_S), y2: at(GOAL_S), stroke: INK, "stroke-width": 2, "stroke-dasharray": "8 8" });
  text(left - 12, at(GOAL_S) + 8, 22, `목표 ${GOAL_S}`, { "text-anchor": "end" });
  shown.forEach((r, i) => {
    const mid = left + step * (i + 0.5), w = Math.min(70, step * 0.62), t = Number(r["확인까지(초)"]) || 0, good = r["결과"] === "성공";
    if (t) {
      svgAdd(svg, "rect", { x: mid - w / 2, y: at(t), width: w, height: bottom - at(t), fill: good ? GREEN : GRAY });
      text(mid, at(t) + 34, 24, t, { "text-anchor": "middle", "font-weight": 700, fill: "#ffffff" });
    } else text(mid, bottom - 14, 22, "멈춤", { "text-anchor": "middle", fill: RED, "font-weight": 700 });
    text(mid, bottom + 32, 20, `${rows.length > 20 ? rows.length - 20 + i + 1 : i + 1}`, { "text-anchor": "middle", fill: SUB });
  });
  const late = rows.filter((r) => r["결과"] === "멈춘 뒤 완료").length;
  text(80, 868, 20, `성공은 한 번도 멈추지 않고 모든 칸에 맞는 물건이 담긴 것을 사진으로 확인한 회입니다.${late ? " 회색 막대는 중간에 멈췄다가 이어서 끝낸 회입니다." : ""}${sum.human ? ` 사람이 정지한 ${sum.human}회는 뺐습니다.` : ""}`, { fill: SUB });
}

async function trialOpen() {
  const d = await api("/api/trials");
  if (!d.ok) return;
  trialData = d;
  if (!d.today.all.sum.tries && d.every.all.sum.tries) $("#tr-when").value = "every";
  drawTrial();
  $("#trial").showModal();
}

/** 보이는 그림을 1920×1080 PNG로 저장한다. */
function trialPng() {
  const svg = $("#tr-pic").cloneNode(true);
  svg.setAttribute("xmlns", SVG_NS);
  svg.setAttribute("width", 1920);
  svg.setAttribute("height", 1080);
  const img = new Image();
  img.onload = () => {
    const c = el("canvas", { width: 1920, height: 1080 });
    c.getContext("2d").drawImage(img, 0, 0, 1920, 1080);
    c.toBlob((b) => { const a = el("a", { href: URL.createObjectURL(b), download: "test_result.png" }); a.click(); URL.revokeObjectURL(a.href); });
  };
  img.src = `data:image/svg+xml;charset=utf-8,${encodeURIComponent(new XMLSerializer().serializeToString(svg))}`;
}

$("#tr-open").addEventListener("click", trialOpen);
$("#tr-close").addEventListener("click", () => $("#trial").close());
$("#tr-when").addEventListener("change", drawTrial);
$("#tr-how").addEventListener("change", drawTrial);
$("#tr-png").addEventListener("click", trialPng);
$("#tr-csv").addEventListener("click", () => {
  const cell = (v) => `"${String(v).replaceAll('"', '""')}"`, { rows } = trialPack();
  saveText("test_result.csv", [trialData.cols, ...rows.map((r) => trialData.cols.map((c) => r[c] || ""))].map((r) => r.map(cell).join(",")).join("\r\n"));
});
