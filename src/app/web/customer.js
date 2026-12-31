"use strict";
// 이 창은 주문 조회와 접수만 한다. 로봇 제어 코드는 불러오지 않는다.
const $ = (selector) => document.querySelector(selector);
const cart = Object.create(null);
const SVG_NS = "http://www.w3.org/2000/svg";
const colorBy = (name) => catalog.items.find(i => i.name === name)?.color || "#9aa7af";
let catalog, online = false, sending = false, reading = false;
const mine = new Set(JSON.parse(sessionStorage.getItem("customerOrders") || "[]"));
function el(tag, props, ...children) {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
}
function svgAdd(parent, tag, attrs) {
  const node = document.createElementNS(SVG_NS, tag);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, value);
  parent.append(node);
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
  if (!catalog) return;
  const { items, spots } = catalog;
  Object.keys(cart).forEach((n) => { if (!items.some((i) => i.name === n)) delete cart[n]; });
  const names = picked();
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
  }) : [el("p", { className: "none", textContent: "등록한 물건이 없습니다. 작업자에게 물건 등록을 요청하세요." })]));
  $("#od-lines").replaceChildren(...spots.map((s, k) => {
    const dot = el("span", { className: "dot" });
    dot.style.background = names[k] ? colorBy(names[k]) : "transparent";
    return el("li", { className: names[k] ? "" : "none" }, el("b", { textContent: `${s} 칸` }), dot, el("span", { textContent: names[k] || "비어 있음" }));
  }));
  $("#od-count").textContent = `${names.length}개 / ${spots.length}칸`;
  $("#od-send").disabled = sending || !online || !names.length || names.length > spots.length;
}

function display(data) {
  const changed = !online || JSON.stringify(catalog?.items) !== JSON.stringify(data.items)
    || JSON.stringify(catalog?.spots) !== JSON.stringify(data.spots);
  online = true;
  catalog = data;
  $("#connection").textContent = "작업자 연결됨";
  if (changed) drawShop();
  const own = data.orders.filter(o => mine.has(o.id)).reverse();
  $("#od-list").replaceChildren(...(own.length ? own.map(o => el("li", {},
    el("header", {}, el("strong", {textContent:o.id}), el("em", {textContent:o.state})),
    el("p", {textContent:o.lines.map(l => l.item).join(", ")})))
    : [el("li", {className:"none", textContent:"이 창에서 접수한 주문이 없습니다."})]));
}

async function refresh() {
  if (reading || sending) return;
  reading = true;
  const previous = catalog;
  try {
    const data = await fetch("/api/orders", {cache:"no-store", signal:AbortSignal.timeout(6000)}).then(r => r.json());
    if (!data.ok) throw new Error();
    if (!sending && previous === catalog) display(data);
  } catch {
    if (sending || previous !== catalog) return;
    online = false;
    $("#connection").textContent = "연결 대기 중 · start_worker.bat을 먼저 실행하세요.";
    $("#od-send").disabled = true;
  } finally { reading = false; }
}

$("#od-form").addEventListener("submit", async e => {
  e.preventDefault();
  if (sending || !online || $("#od-send").disabled) return;
  sending = true;
  $("#od-send").disabled = true;
  $("#od-items").inert = true;
  const msg = $("#od-say");
  msg.classList.remove("error");
  msg.textContent = "주문을 보내는 중입니다.";
  try {
    const data = await fetch("/api/orders/add", {
      method:"POST", headers:{"Content-Type":"application/json"},
      body:JSON.stringify({who:$("#od-who").value, names:picked()})
    }).then(r => r.json());
    if (!data.ok) {
      msg.classList.add("error");
      msg.textContent = data.reason || "주문 내용을 확인하세요.";
      return;
    }
    mine.add(data.made.id);
    sessionStorage.setItem("customerOrders", JSON.stringify([...mine]));
    for (const key of Object.keys(cart)) delete cart[key];
    $("#od-no").textContent = data.made.id;
    msg.textContent = "주문 " + data.made.id + "을 접수했습니다.";
    display(data);
  } catch {
    msg.classList.add("error");
    msg.textContent = "접수 여부를 작업자에게 확인한 뒤 다시 시도하세요.";
  } finally {
    sending = false;
    $("#od-items").inert = false;
    drawShop();
  }
});
refresh();
setInterval(refresh, 2000);
