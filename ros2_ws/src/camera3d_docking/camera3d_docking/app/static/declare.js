// Màn hình khai báo vật: chọn loại, nhập kích thước, xem hình khối ngay, lưu và đo.
import { $, api, el, field, number, relate, svg } from "./util.js";
import { describePlan, drawEnter } from "./enter.js";
import { Solid } from "./solid.js";

const ICONS = {                                              // hình nhìn từ phía trước
  pallet: "M3 9h22M3 12h22M4 12v6h3v-6M12.5 12v6h3v-6M21 12v6h3v-6M4 18h3M12.5 18h3M21 18h3",
  box: "M4 9l10-4 10 4v11l-10 4-10-4zM4 9l10 4 10-4M14 13v11",
  legs: "M3 9h22v3H3zM5 12v12M23 12v12M5 19h18",
  rack: "M5 3v22M23 3v22M5 9h18M5 17h18M5 25h18",
  vdock: "M3 6l11 15L25 6M7 6l7 9.5L21 6M3 6h4M21 6h4",
  blocks: "M3 15h10v9H3zM13 18h12v6H13zM8 6h9v9H8z",
  mesh: "M14 4l10 6v9l-10 6-10-6v-9zM14 4v9M14 13l10-3M14 13L4 10M14 13v12M14 13l10 6M14 13L4 19",
  scan: "M4 9V4h5M19 4h5v5M24 19v5h-5M9 24H4v-5M4 14h20",
};
const SCAN_HOW = "Đặt vật ngay trước camera, cách 1 đến 2 m, mặt phẳng nhất quay về phía camera. Để trống 10 cm xung quanh và phải nhìn thấy mặt sàn.";
let kinds = null, solid = null, spec = null, inputs = [], ways = [], shown = null, asked = 0, opened = 0;

export const listObjects = () => api("GET", "objects");

export async function openEditor(key) {
  const turn = ++opened;                                     // mở hai vật liền nhau: chỉ hiện vật sau
  $("editor").inert = true;                                  // đang tải mà cho bấm thì lựa chọn bị đặt lại
  try {
    kinds ??= await api("GET", "kinds");
    const { objects } = await listObjects();
    if (turn !== opened) return;
    const known = objects.find((o) => o.id === key);
    if (!key || (key !== "moi" && !known)) { location.replace("#vat/" + (objects[0] ? objects[0].id : "moi")); return; }
    $("objects").replaceChildren(...objects.map((o) => {
      const size = o.size_mm ? o.size_mm.map((v) => number(v)).join(" × ") + " mm" : o.title;
      const a = el("a", { href: "#vat/" + o.id, textContent: o.name }, el("small", { textContent: `${o.code} · ${size}` }));
      if (o.id === key) a.setAttribute("aria-current", "true");
      return el("li", {}, a);
    }));
    solid ??= new Solid($("stage"), $("solid"), $("dims"));
    $("editor-title").textContent = known ? "Sửa vật" : "Khai báo vật mới";
    $("remove").hidden = !known || objects.length < 2;
    $("kinds").hidden = !!known;
    spec = known ? { id: known.id, name: known.name, kind: known.kind, code: known.code, params: { ...known.params }, dock: { ...known.dock } }
      : { id: "", name: "", kind: "pallet", code: "", params: {}, dock: {} };
    if (!known) fillKinds();
    fillFields();
  } catch (ex) { if (turn === opened) fail(ex); } finally { if (turn === opened) $("editor").inert = false; }
}

const fail = (ex) => { $("editor-error").textContent = ex ? ex.message : ""; };

function fillKinds() {
  $("kinds").replaceChildren($("kinds").firstElementChild, ...Object.entries(kinds).map(([key, k]) => {
    const radio = el("input", { type: "radio", name: "kind", value: key, checked: key === spec.kind });
    radio.addEventListener("change", () => { spec.kind = key; spec.params = {}; spec.dock = {}; spec.file = null; fillFields(); });
    return el("label", {}, radio, svg("svg", { viewBox: "0 0 28 28", "aria-hidden": "true" }, svg("path", { d: ICONS[key] })), el("span", { textContent: k.title }));
  }));
}

function fillFields() {
  const kind = kinds[spec.kind], scan = spec.kind === "scan" && !spec.id;
  fail();
  $("kind-hint").textContent = spec.kind === "scan" && spec.id ? "Vật đã quét. Xem hình và kích thước bên cạnh có đúng không rồi bấm Lưu và đo." : kind.hint;
  $("name").value = spec.name;
  $("name").placeholder = kind.title;
  $("code").value = spec.code;
  $("code").placeholder = "tự đặt";
  const change = (key) => (value) => { spec.params[key] = value; preview(); };
  const make = (f) => field(f, spec.params[f.key] ?? f.default, change(f.key));
  inputs = kind.fields.map(make);
  $("fields").replaceChildren(...inputs.filter((i) => !i.spec.advanced));
  $("more-fields").replaceChildren(...inputs.filter((i) => i.spec.advanced));
  $("more").hidden = !inputs.some((i) => i.spec.advanced);
  $("presets").replaceChildren(...(spec.id ? [] : kind.presets).map((p) => {
    const b = el("button", { type: "button", className: "button", textContent: p.name });
    b.addEventListener("click", () => { spec.params = { ...p.params }; spec.name = p.name; fillFields(); });
    return b;
  }));
  if (spec.kind === "blocks") fillBlocks(kind.block);
  if (spec.kind === "mesh") $("fields").prepend(fileField());
  if (scan) $("fields").append(el("p", { className: "hint wide", textContent: SCAN_HOW }));
  ways = kind.dock.map((f) => field(f, spec.dock[f.key] ?? f.default, (v) => { spec.dock[f.key] = v; relate(ways); preview(); }));
  $("way-fields").replaceChildren(...ways.filter((i) => !i.spec.advanced));
  $("way-more").replaceChildren(...ways.filter((i) => i.spec.advanced));
  relate(ways);
  $("way").hidden = $("code-box").hidden = scan;             // quét xong mới khai được
  $("scan").hidden = !scan;
  $("save").hidden = scan;
  $("save-measure").textContent = scan ? "Quét vật" : "Lưu và đo";
  preview();
}

function fillBlocks(fields) {
  const rows = spec.params.blocks ??= [{}];
  const list = el("div", { className: "blocks" });
  rows.forEach((row, k) => {
    const drop = el("button", { type: "button", className: "button", textContent: "Bỏ khối này", hidden: rows.length < 2 });
    drop.addEventListener("click", () => { rows.splice(k, 1); fillFields(); });
    list.append(el("div", { className: "block" }, el("header", {}, el("span", { textContent: `Khối ${k + 1}` }), drop),
      el("div", { className: "grid" }, ...fields.map((f) => field({ ...f, hint: "" }, row[f.key] ?? f.default, (v) => { row[f.key] = v; preview(); })))));
  });
  const add = el("button", { type: "button", className: "button", textContent: "Thêm khối" });
  add.addEventListener("click", () => { rows.push({ from_left: 200 * rows.length }); fillFields(); });
  list.append(add);
  $("fields").replaceChildren(list);
}

function fileField() {
  const input = el("input", { type: "file", accept: ".stl,.obj" });
  input.addEventListener("change", () => {
    spec.file = input.files[0];
    if (spec.file && !$("name").value) spec.name = $("name").value = spec.file.name.replace(/\.\w+$/, "");
    preview();
  });
  return el("label", { className: "field" }, el("span", { textContent: spec.id ? "Thay bản vẽ khác" : "File STL hoặc OBJ" }), input);
}

// Bản vẽ CAD gửi nguyên file, phần khai báo nằm trong đường dẫn.
async function send(path, more = {}) {
  const q = new URLSearchParams({ ...more, code: spec.code, dock: JSON.stringify(spec.dock), suffix: spec.file.name.match(/\.\w+$/)?.[0] ?? "",
    ...Object.fromEntries(inputs.map((i) => [i.spec.key, i.read()])) });
  let r;
  try {
    r = await fetch(`/api/${path}?${q}`, { method: "POST", body: spec.file, headers: { "Content-Type": "application/octet-stream" } });
  } catch { throw new Error("Không gửi được file"); }
  const out = await r.json();
  if (!r.ok) throw new Error(out.error);
  return out;
}

// ---- xem trước: chỉ vẽ câu trả lời của lần hỏi mới nhất
let timer = 0;
function preview() {
  clearTimeout(timer);
  asked++;                                                   // câu trả lời còn đang chờ của loại vật cũ: bỏ
  const nothing = !spec.id && (spec.kind === "scan" || (spec.kind === "mesh" && !spec.file));
  $("stage").parentElement.hidden = nothing;
  if (nothing) return;
  timer = setTimeout(async () => {
    const turn = asked;
    try {
      const view = await (spec.file ? send("preview/file") : api("POST", "preview", { id: spec.id, kind: spec.kind, params: spec.params, dock: spec.dock }));
      if (turn === asked) { fail(); solid.show(view); showPlan(shown = view); }
    } catch (ex) { if (turn === asked) fail(ex); }
  }, 150);
}

function showPlan(view) {
  const p = view.plan, own = view.robot_ready, line = (className) => (textContent) => el("li", { className, textContent });
  drawEnter($("enter"), view);
  $("enter-facts").replaceChildren(...p.problems.map(line(own ? "bad" : "")), ...p.notes.map(line("warn")), ...(p.problems.length ? [] : describePlan(p).map(line(""))));
  $("enter-whose").textContent = own ? "Vẽ theo số đo xe của bạn." : "Đang vẽ bằng xe mẫu, không ảnh hưởng tới việc đo góc. Khai xe của bạn thì mới đúng.";
}
addEventListener("resize", () => { if (shown && $("enter").clientWidth) showPlan(shown); });

async function save() {
  const name = $("name").value;
  if (spec.kind === "scan" && !spec.id) return api("POST", "scan", { name });
  if (spec.kind === "mesh" && (spec.file || !spec.id)) {
    if (!spec.file) throw new Error("Chọn file STL hoặc OBJ trước");
    return send("objects/file", { id: spec.id, name });
  }
  return api("POST", "objects", { id: spec.id, name, code: spec.code, kind: spec.kind, params: spec.params, dock: spec.dock });
}

async function submit(measure) {
  const buttons = document.querySelectorAll("#editor .actions button"), main = $("save-measure"), text = main.textContent;
  const scanning = spec.kind === "scan" && !spec.id;
  buttons.forEach((b) => { b.disabled = true; });
  if (scanning) main.textContent = "Đang quét…";
  fail();
  try {
    const saved = await save();
    if (measure && !scanning) { await api("POST", "select", { id: saved.id }); location.hash = "#do"; }
    else if (location.hash === "#vat/" + saved.id) await openEditor(saved.id);
    else location.hash = "#vat/" + saved.id;                 // quét xong thì cho xem vật vừa quét trước khi đo
  } catch (ex) { fail(ex); } finally {
    buttons.forEach((b) => { b.disabled = false; });
    if (main.textContent === "Đang quét…") main.textContent = text;
  }
}

$("editor").addEventListener("submit", (e) => { e.preventDefault(); submit(true); });
$("save").addEventListener("click", () => submit(false));
$("name").addEventListener("input", (e) => { spec.name = e.target.value; });
$("code").addEventListener("input", (e) => { spec.code = e.target.value; });
$("remove").addEventListener("click", async () => {
  if (!confirm(`Xóa "${spec.name}"? Không lấy lại được.`)) return;
  try { await api("DELETE", "objects/" + spec.id); location.hash = "#vat"; } catch (ex) { fail(ex); }
});
