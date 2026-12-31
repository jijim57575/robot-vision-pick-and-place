// 설정 → 기록 파일: 로그, 표, 설정, 사진을 앱 안에서 바로 연다. 읽기만 한다
(() => {
const SHOW = 500;  // 한 번에 그리는 줄
let groups = [], now = null, data = null;
const url = (path, save) => `/api/files/raw?path=${encodeURIComponent(path)}${save ? "&save=1" : ""}`;
const size = (n) => (n < 1024 ? `${n} B` : n < 1048576 ? `${Math.round(n / 1024)} KB` : `${(n / 1048576).toFixed(1)} MB`);

async function load() {
  const d = await api("/api/files");
  if (!d.ok) return void ($("#fl-say").textContent = d.reason);
  groups = d.groups;
  drawList();
  const all = groups.flatMap((g) => g.files);
  if (now || all.length) open(all.find((f) => now && f.path === now.path) || all[0]);
}

function drawList() {
  $("#fl-list").replaceChildren(...groups.map((g, i) => el("details", { open: g.files.some((f) => now && f.path === now.path) || (!now && i === 0) },
    el("summary", {}, g.name, el("small", { textContent: `${g.files.length}개` })),
    ...g.files.map((f) => {
      const b = el("button", { type: "button", title: f.path }, el("span", { textContent: f.label + (f.kind === "json" && g.name === "오류" ? " 설명" : "") }), el("small", { textContent: g.name === "오류" || (g.name === "찍은 사진" && f.label.includes("/")) ? "" : f.time }));
      b.dataset.path = f.path;
      b.addEventListener("click", () => open(f));
      return b;
    }))));
}

async function open(f) {
  now = f;
  document.querySelectorAll("#fl-list button").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.path === f.path)));
  $("#fl-name").textContent = f.label;
  $("#fl-path").textContent = `${f.path} · ${size(f.size)} · ${f.time}`;
  $("#fl-save").href = url(f.path, true);
  $("#fl-new").href = url(f.path);
  $("#fl-find").value = "";
  $("#fl-find").hidden = f.kind === "image";
  if (f.kind === "image") {
    data = null;
    $("#fl-say").textContent = "";
    return $("#fl-body").replaceChildren(el("img", { src: `${url(f.path)}&t=${f.time}`, alt: f.label }));
  }
  const d = await api(`/api/files/read?path=${encodeURIComponent(f.path)}`);
  if (now !== f) return;  // 그 사이 다른 파일을 골랐다
  data = d.ok ? d : null;
  if (!d.ok) { $("#fl-say").textContent = d.reason; return $("#fl-body").replaceChildren(); }
  show();
}

function show() {
  if (!data) return;
  const word = $("#fl-find").value.trim().toLowerCase();
  if (data.kind !== "table") {
    const lines = data.text.split("\n"), kept = word ? lines.filter((l) => l.toLowerCase().includes(word)) : lines;
    $("#fl-say").textContent = word ? `「${word}」가 있는 줄 ${kept.length}개` : data.all ? "" : "너무 길어 일부만 보입니다. 전체는 내려받아 보세요";
    return $("#fl-body").replaceChildren(el("pre", { textContent: kept.join("\n") || "없습니다" }));
  }
  const found = word ? data.rows.filter((r) => r.some((c) => String(c).toLowerCase().includes(word))) : data.rows;
  $("#fl-say").textContent = word ? `${found.length}줄 찾음 (모두 ${data.total}줄)${found.length > SHOW ? `. 새 줄부터 ${SHOW}줄만 보임` : ""}` : `새 줄부터 ${Math.min(SHOW, data.total)}줄 (모두 ${data.total}줄)`;
  const cells = (tag, r) => el("tr", {}, ...data.head.map((_, i) => el(tag, { textContent: r[i] ?? "", title: String(r[i] ?? "").length > 40 ? r[i] : "" })));
  $("#fl-body").replaceChildren(el("table", {}, el("thead", {}, cells("th", data.head)), el("tbody", {}, ...found.slice(0, SHOW).map((r) => cells("td", r)))));
}

document.querySelector("[data-sub=files]").addEventListener("click", load);
$("#fl-again").addEventListener("click", load);
$("#fl-find").addEventListener("input", show);
$("#fl-folder").addEventListener("click", async () => {
  if (!now) return;
  const d = await api("/api/files/folder", { path: now.path });
  if (!d.ok) $("#fl-say").textContent = d.reason;
});
$("#rec-files").addEventListener("click", () => { $("#tab-engineer").click(); document.querySelector("[data-sub=files]").click(); });
})();
