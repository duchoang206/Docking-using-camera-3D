// Màn hình đo kiểm: nhập số đo bằng thước, đo liền nhiều khung hình, so hai bên và lưu thành bảng.
import { $, api, el, field, icon, number } from "./util.js";

const FRAMES = 100;
const SIDES = [["left", "sang trái"], ["right", "sang phải"]];
const FIELDS = {
  left: { key: "left", label: "1. Từ vạch tới góc trước bên trái", type: "number", unit: "mm" },
  right: { key: "right", label: "2. Từ vạch tới góc trước bên phải", type: "number", unit: "mm" },
  angle: { key: "angle", label: "Góc thật", type: "number", unit: "°" },
  turn: { key: "turn", label: "Xe phải xoay", type: "choice", choices: SIDES },
  side: { key: "side", label: "3. Tâm vật lệch khỏi đường giữa", type: "number", unit: "mm", hint: "không đo thì bỏ trống" },
  toward: { key: "toward", label: "Lệch về phía", type: "choice", choices: SIDES },
  note: { key: "note", label: "Ghi chú", type: "text" },
};
const inputs = {}, signed = (v, digits) => (v > 0 && number(v, digits) !== number(0, digits) ? "+" : "") + number(v, digits);
let width = null, state = null, object = "", running = false, rows = [];

for (const [box, keys] of [["check-by-ruler", ["left", "right"]], ["check-by-angle", ["angle", "turn"]], ["check-more", ["side", "toward", "note"]]]) {
  $(box).append(...keys.map((k) => (inputs[k] = field(FIELDS[k], k === "turn" || k === "toward" ? "left" : "", showTruth))));
}
for (const radio of document.querySelectorAll("[name=check-how]")) radio.addEventListener("change", showTruth);

const how = () => document.querySelector("[name=check-how]:checked").value;                  // ruler, angle, other
const value = (key) => { const v = inputs[key].read(); return v === "" ? null : Number(v); };
const turned = (v, way) => (v === null ? null : inputs[way].read() === "right" ? -v : v);

// Góc thật tính ngay lúc gõ, để thấy nhầm trái phải hay gõ thừa số trước khi đo. Máy đo tính lại lần nữa.
function trueAngle() {
  if (how() !== "ruler") return how() === "angle" ? turned(value("angle"), "turn") : null;
  const l = value("left"), r = value("right");
  return l === null || r === null || !width ? null : Math.asin((r - l) / width) * 180 / Math.PI;
}

function showTruth() {
  $("check-by-ruler").hidden = how() !== "ruler";
  $("check-by-angle").hidden = how() !== "angle";
  inputs.side.hidden = inputs.toward.hidden = how() === "other";
  const a = trueAngle();
  $("check-truth").textContent = how() === "other" ? "Đặt một vật khác vào chỗ đó. Đạt khi không khung hình nào nhận ra."
    : a === null ? "" : Number.isNaN(a) ? "Hai số chênh nhau quá nhiều so với bề rộng vật, xem lại."
    : `Góc thật ${number(Math.abs(a), 2)}°` + (Math.abs(a) < 0.005 ? "" : `, xe phải xoay ${a > 0 ? "sang trái" : "sang phải"}`)
      + (how() === "ruler" ? ` (vật rộng ${number(width)} mm)` : "");
}

export async function openCheck() {
  showTruth();
  try {
    const out = await api("GET", "checks");
    width = out.width_mm;
    rows = out.rows;
    showTruth();
    showTable(out.overview);
  } catch (ex) { say("bad", ex.message); }
}

// ---- trạng thái trực tiếp
let last = 0;
export function showCheckState(s) {
  state = s;
  if (s.object && s.object.id !== object) { object = s.object.id; if (width !== null) openCheck(); }
  const job = s.checking;
  $("check-go").disabled = running || !!job || !s.camera.ok;
  $("check-go").textContent = job ? `Đang đo ${job.done}/${job.frames}` : `Đo ${FRAMES} khung hình`;
  $("check-bar").hidden = !job;
  if (job) { $("check-bar").max = job.frames; $("check-bar").value = job.done; }
  $("check-zero").disabled = !s.pose || !!job;
  $("check-zeroed").textContent = s.mount.zeroed ? "Đã đặt. Dời camera thì đặt lại." : "Chưa đặt.";
  if (performance.now() - last < 250) return;                // số nhảy chậm lại cho dễ đọc
  last = performance.now();
  $("check-object").textContent = s.object ? s.object.name : "";
  $("check-live").textContent = s.pose ? `Đang thấy: góc ${signed(s.pose.angle_deg, 1)}°, cách ${number(s.pose.distance_mm)} mm` : s.title;
}

function say(kind, text) {
  $("check-said").className = "said " + kind;
  $("check-said").replaceChildren(...(text ? [icon(kind === "good" ? "check" : "warn"), el("span", { textContent: text })] : []));
}

// ---- bảng
const pair = (q, digits, unit) => (q.true === null ? "" : number(q.true, digits) + unit);

function showTable({ runs, passed, judged, worst, advice }) {
  $("check-empty").hidden = runs > 0;
  for (const id of ["check-table", "check-tools", "check-kept"]) $(id).hidden = !runs;
  $("check-sum").textContent = !judged ? "" : `Đạt ${passed} trên ${judged} lần chấm được.` + (worst === null ? "" : ` Góc sai nhiều nhất ${number(worst, 2)}°.`);
  $("check-advice").textContent = advice;
  $("check-rows").replaceChildren(...rows.map((r, k) => {
    const drop = el("button", { type: "button", className: "drop", textContent: "Bỏ", ariaLabel: `Bỏ lần đo ${k + 1}` });
    drop.addEventListener("click", () => remove("checks/" + r.id));
    const verdict = el("td", { className: r.passed === null ? "" : r.passed ? "good" : "bad" },
      el("b", { textContent: r.passed === null ? "Không nhập số thật" : r.passed ? "Đạt" : "Không đạt" }));
    const why = r.other && r.passed ? "đặt vật khác, không nhận nhầm" : r.why.join("; ");
    if (why) verdict.append(el("small", { textContent: why }));
    const cell = (text) => el("td", { className: "n", textContent: text });
    return el("tr", {}, el("th", { scope: "row", textContent: k + 1, title: r.time }), verdict,
      cell(pair(r.angle, 2, "°")), cell(r.angle.mean === null ? "" : number(r.angle.mean, 2) + "°"),
      cell(r.angle.error === null ? "" : signed(r.angle.error, 2) + "°"), cell(r.angle.std === null ? "" : "±" + number(r.angle.std, 2) + "°"),
      cell(r.side.error === null ? "" : signed(r.side.error, 1) + " mm"), cell(`${number(100 * r.share)}%`),
      el("td", {}, el("span", { textContent: r.note || r.object }), el("small", { textContent: r.note ? r.object : r.time.slice(5, 16) })), el("td", {}, drop));
  }).reverse());
}

async function remove(path) {
  try { await api("DELETE", path); await openCheck(); } catch (ex) { say("bad", ex.message); }
}

// ---- nút
$("check-form").addEventListener("submit", async (e) => {
  e.preventDefault();
  if (running) return;
  running = true;
  say("", "");
  const truth = how() === "other" ? { other: true } : how() === "ruler" ? { left: inputs.left.read(), right: inputs.right.read() }
    : { angle: turned(value("angle"), "turn") };
  try {
    const row = await api("POST", "check", { ...truth, side: turned(value("side"), "toward"), note: inputs.note.read(), frames: FRAMES,
      time: new Date().toLocaleString("sv-SE") });             // giờ của người đo: đồng hồ trong Docker lệch múi giờ
    await openCheck();
    const n = rows.length;
    if (row.other && row.passed) say("good", `Lần ${n} đạt: không nhận nhầm khung hình nào.`);
    else if (row.passed === null) say("", `Lần ${n}: góc trung bình ${signed(row.angle.mean ?? 0, 2)}°, dao động ±${number(row.angle.std ?? 0, 2)}°.`);
    else say(row.passed ? "good" : "bad", row.passed
      ? `Lần ${n} đạt` + (row.angle.error === null ? "." : `: góc sai ${signed(row.angle.error, 2)}°.`) : `Lần ${n} không đạt: ${row.why.join("; ")}.`);
  } catch (ex) { say("bad", ex.message); } finally {
    running = false;
    if (state) showCheckState(state);
  }
});
$("check-zero").addEventListener("click", () => api("POST", "zero", {}).then(() => say("good", "Đã đặt mốc 0 ở chỗ này."), (ex) => say("bad", ex.message)));
$("check-clear").addEventListener("click", () => { if (confirm("Xóa hết các lần đo trong bảng, kể cả hình đã ghi? Không lấy lại được.")) remove("checks"); });
