"use strict";
// 찍은 사진 모음(「작업 기록」 화면). 찍을 때마다 남긴 사진과 그때의 판단을 보고, 등록한 물건과 사진을 파일 하나로 다른 노트북에 옮긴다.

function photoShow(p, row) {
  const svg = $("#ph-view"), [w, h] = p.size;
  [...$("#ph-list").children].forEach((li) => li.classList.toggle("now", li === row));
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  svg.replaceChildren();
  svgAdd(svg, "image", { href: `/api/photo/${p.key}`, width: w, height: h, style: "filter: brightness(1.6)" });
  for (const o of p.objects) {
    const odd = ["unknown", "size", "tall"].includes(o.state), top = Math.min(...o.outline.map((q) => q[1])), left = Math.min(...o.outline.map((q) => q[0]));
    svgAdd(svg, "polygon", { points: o.outline.map((q) => q.join()).join(" "), fill: "none", stroke: odd ? "#ffb300" : "#4cc27a", "stroke-width": 6 });
    svgAdd(svg, "text", { x: left, y: Math.max(40, top - 12), fill: "#fff", stroke: "#1b2830", "stroke-width": 6, "paint-order": "stroke", "font-size": 34, "font-weight": 700 }).textContent = `${o.name} (${STATE_TEXT[o.state] || p.states[o.state]})`;
  }
}

async function photoLoad(say = "") {
  const data = await api("/api/photos");
  if (!data.ok) return photoSay(data.reason, "fail");
  $("#ph-list").replaceChildren(...data.photos.map((p) => {
    const row = el("li", {}, el("button", { type: "button" }, el("strong", { textContent: p.time }), el("span", { textContent: p.objects.length ? p.objects.map((o) => o.name).join(", ") : "아무것도 못 찾음" })));
    if (p.odd) row.classList.add("odd");
    row.firstChild.addEventListener("click", () => photoShow(p, row));
    return row;
  }));
  if (data.photos.length) photoShow(data.photos[0], $("#ph-list").firstChild);
  else $("#ph-view").replaceChildren();
  return photoSay(say || (data.photos.length ? "노란 줄은 못 찾았거나 모르는 물건이 있던 사진입니다" : "아직 사진이 없습니다. 실제 장비에서 찍으면 여기에 쌓입니다"), say ? "ok" : "");
}

function photoSay(text, kind = "") {
  $("#ph-say").textContent = text;
  $("#ph-say").dataset.kind = kind;
}

$("#ph-open").addEventListener("click", () => { $("#photos").showModal(); photoLoad(); });
$("#ph-close").addEventListener("click", () => $("#photos").close());
$("#ph-up").addEventListener("click", async () => {
  if (!(await confirmDialog("깃허브에 사진을 올립니다", "저장소가 공개라 누구나 볼 수 있습니다. 최근 사진 40장과 학습 사진이 올라갑니다.", ["사진에 사람 얼굴이나 개인정보가 없습니다"], "올리기"))) return;
  photoSay("올리는 중입니다. 1~2분 걸릴 수 있습니다");
  $("#ph-up").disabled = true;
  const data = await api("/api/photos/upload", {});
  $("#ph-up").disabled = false;
  photoSay(data.reason, data.ok ? "ok" : "fail");
});
$("#ph-in").addEventListener("click", () => $("#ph-file").click());
$("#ph-file").addEventListener("change", async () => {
  const [file] = $("#ph-file").files;
  $("#ph-file").value = "";
  if (!file) return undefined;
  photoSay("가져오는 중입니다");
  try {
    const data = await (await fetch("/api/unpack", { method: "POST", headers: { "Content-Type": "application/zip" }, body: file })).json();
    if (!data.ok) return photoSay(data.reason, "fail");
    await loadJob();
    loadOrders();
    return photoLoad(data.reason);
  } catch {
    return photoSay("앱과 연결이 끊겨 가져오지 못했습니다", "fail");
  }
});
