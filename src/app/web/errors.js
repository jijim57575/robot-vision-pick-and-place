"use strict";
// 오류 모음(「작업 기록」 화면). 오류가 날 때마다 따로 남긴 사진, 이유, 프로그램 버전을 보고 무엇을 고쳤는지 적는다. 앱은 이 기록을 판단에 쓰지 않는다.

let errorNow = null;

function errorShow(e, row, states) {
  const svg = $("#er-view"), [w, h] = e.size || [1280, 1024];
  errorNow = e.key;
  [...$("#er-list").children].forEach((li) => li.classList.toggle("now", li === row));
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  svg.replaceChildren();
  if (e.image) svgAdd(svg, "image", { href: `/api/error/${e.key}`, width: w, height: h, style: "filter: brightness(1.6)" });
  else svgAdd(svg, "text", { x: w / 2, y: h / 2, "text-anchor": "middle", "font-size": 40, fill: "#46555f" }).textContent = "이 오류 때 새로 찍은 사진이 없습니다";
  for (const o of e.objects) {
    const odd = ["unknown", "edge", "tall", "size", "shape", "blocked"].includes(o.state), top = Math.min(...o.outline.map((q) => q[1])), left = Math.min(...o.outline.map((q) => q[0]));
    svgAdd(svg, "polygon", { points: o.outline.map((q) => q.join()).join(" "), fill: "none", stroke: odd ? "#ffb300" : "#4cc27a", "stroke-width": 6 });
    svgAdd(svg, "text", { x: left, y: Math.max(40, top - 12), fill: "#fff", stroke: "#1b2830", "stroke-width": 6, "paint-order": "stroke", "font-size": 34, "font-weight": 700 }).textContent = `${o.name} (${states[o.state] || o.state})`;
  }
  $("#er-note").value = e.note;
  $("#er-say").textContent = `${e.reason.split("\n")[0]} · 사진 ${e.shot || "없음"} · 버전 ${e.version}`;
}

async function errorLoad(key = "") {
  const data = await api("/api/errors");
  errorNow = null;
  if (!data.ok) { $("#er-say").textContent = data.reason; return; }
  const rows = data.errors.map((e) => {
    const row = el("li", { className: e.fixed ? "fixed" : "" }, el("button", { type: "button" }, el("strong", { textContent: `${e.time} · ${e.kind}${e.fixed ? " · 고쳤음" : ""}` }), el("span", { className: "why", textContent: e.note ? `${e.reason.split("\n")[0]} → ${e.note}` : e.reason.split("\n")[0] })));
    row.firstChild.addEventListener("click", () => errorShow(e, row, data.states));
    return row;
  });
  $("#er-list").replaceChildren(...rows);
  $("#er-fix").disabled = $("#er-back").disabled = $("#er-note").disabled = !rows.length;
  if (!rows.length) { $("#er-view").replaceChildren(); $("#er-note").value = ""; $("#er-say").textContent = "아직 오류가 없습니다. 실제 장비에서 오류가 나면 여기에 따로 모입니다"; return; }
  const at = Math.max(0, data.errors.findIndex((e) => e.key === key));
  errorShow(data.errors[at], rows[at], data.states);
  rows[at].scrollIntoView({ block: "nearest" });
}

function errorOpen(key = "") {
  $("#errors").showModal();
  return errorLoad(key);
}

async function errorSave(fixed) {
  if (!errorNow) return;
  if (fixed && !$("#er-note").value.trim()) { $("#er-say").textContent = "무엇을 고쳤는지 먼저 적으세요"; $("#er-note").focus(); return; }
  const key = errorNow, data = await api("/api/errors/fix", { key, fixed, note: $("#er-note").value });
  if (!data.ok) { $("#er-say").textContent = data.reason; return; }
  await errorLoad(key);
}

$("#er-open").addEventListener("click", () => errorOpen());
$("#er-close").addEventListener("click", () => $("#errors").close());
$("#er-fix").addEventListener("click", () => errorSave(true));
$("#er-back").addEventListener("click", () => errorSave(false));
