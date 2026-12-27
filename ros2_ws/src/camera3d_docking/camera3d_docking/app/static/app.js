// Màn hình đo: nhận kết quả đẩy liên tục từ máy đo và vẽ ra. Ba màn hình kia ở declare.js, check.js và settings.js.
import { $, api, icon, number, el } from "./util.js";
import { drawPlan } from "./plan.js";
import { describePlan } from "./enter.js";
import { openEditor, listObjects } from "./declare.js";
import { openCheck, showCheckState } from "./check.js";
import { openSettings, showSettingsState } from "./settings.js";

const PAGES = ["do", "vat", "dokiem", "caidat"];

let state = null, smooth = null, page = "";

// ---- chuyển trang theo địa chỉ: #do, #vat, #vat/<mã>, #dokiem, #caidat
function route() {
  const [name, key] = location.hash.slice(1).split("/");
  const next = PAGES.includes(name) ? name : "do";
  if (next !== page) scrollTo(0, 0);
  page = next;
  for (const p of PAGES) $("page-" + p).hidden = p !== page;
  for (const a of document.querySelectorAll(".top nav a")) {
    if (a.hash === "#" + page) a.setAttribute("aria-current", "page"); else a.removeAttribute("aria-current");
  }
  if (page === "vat") openEditor(key || "");
  if (page === "caidat") openSettings();
  if (page === "dokiem") openCheck();
  if (page === "do") fillObjects();
  if (state) show(state);                                    // máy đo đang bận dựng vật thì phải chờ mới có trạng thái mới
}

async function fillObjects() {
  try {
    const { objects, selected } = await listObjects();
    $("object").replaceChildren(...objects.map((o) => el("option", { value: o.id, textContent: `${o.name} (${o.code})` })));
    $("object").value = selected;
  } catch (ex) { notice(ex.message); }
}

// ---- số đo
function notice(text) {
  $("notice").textContent = text || "";
  $("notice").hidden = !text;
}

function say(box, style, name, text, ...more) {
  const key = [style, name, text, ...more.map((m) => m.textContent)].join("|");
  if (box.dataset.key === key) return;                       // chỉ đổi khi nội dung đổi, để máy đọc màn hình không đọc liên tục
  box.dataset.key = key;
  box.className = style;
  box.replaceChildren(...(name ? [icon(name)] : []), el("span", { textContent: text }, ...more));
}
const advise = (kind, name, text, more) => say($("advice"), "advice " + kind, name, text, ...(more ? [el("small", { textContent: more })] : []));

function showNumbers(now) {
  const pose = state.pose, dock = state.dock;
  if (!pose) {
    smooth = null;
    $("angle").textContent = $("lateral").textContent = $("distance").textContent = "––";
    $("lateral-hint").textContent = "";
    if (dock && dock.state === "DOCKED") advise("good", "check", dock.title);
    else advise("warn", "warn", state.title, state.camera.ok ? state.message : "");
    return;
  }
  // Làm mượt 0,3 giây cho dễ đọc; robot nhận số gốc của từng khung hình.
  if (smooth && now - smooth.at < 1000) {
    const k = 1 - Math.exp(-(now - smooth.at) / 300);
    for (const q of ["angle_deg", "lateral_mm", "distance_mm"]) {
      const jump = Math.abs(pose[q] - smooth[q]) > (q === "angle_deg" ? 2 : 30);
      smooth[q] = jump ? pose[q] : smooth[q] + k * (pose[q] - smooth[q]);
    }
    smooth.at = now;
  } else smooth = { ...pose, at: now };
  const { angle_deg: a, lateral_mm: y, distance_mm: d } = smooth;
  $("angle").textContent = number(Math.abs(a), 1) + "°";
  $("lateral").textContent = number(Math.abs(y));
  $("distance").textContent = number(d);
  if (dock && dock.running) advise("", "", dock.title);
  else if (Math.abs(a) < 0.5) advise("good", "check", "Xe đã thẳng với vật");
  else advise("", a > 0 ? "left" : "right", a > 0 ? "Xoay xe sang trái" : "Xoay xe sang phải");
  $("lateral-hint").textContent = Math.abs(y) < 5 ? "đúng tâm vật" : y > 0 ? "xe cần dịch sang phải" : "xe cần dịch sang trái";
}

// ---- cho xe vào vật
function showDock(s) {
  const plan = s.plan, d = s.dock, on = !!d && d.running, go = $("dock-go"), said = $("dock-said");
  $("dock").hidden = !plan || !s.object;
  if ($("dock").hidden) return;
  const setup = () => el("a", { href: "#caidat", textContent: "Mở Cài đặt" });
  const bare = !on && !s.camera.demo && !s.robot.length;       // thiết bị thật, chưa khai xe: đang chỉ đo góc
  $("dock-title").textContent = on ? `Xe đang vào ${d.code}` : `Cho xe vào ${s.object.code}`;
  $("dock-how").textContent = bare ? "" : !on ? `${plan.title}. ${plan.problems.length ? "" : describePlan(plan)[0]}`
    : d.remaining_mm === null ? "Đang chờ thấy vật" : `Còn ${number(Math.max(d.remaining_mm, 0))} mm, đang chạy ${number(1000 * Math.abs(d.v))} mm/s`;
  go.textContent = on ? "Dừng xe" : "Cho xe vào";
  go.className = "button " + (on ? "stop" : "primary");
  go.disabled = !on && !!plan.blocked;
  go.hidden = bare;
  $("dock-out").hidden = on || !d || !s.camera.demo;
  const result = () => `Đã vào đúng chỗ, lệch ngang ${number(Math.abs(d.lateral_mm))} mm, góc ${number(Math.abs(d.angle_deg), 1)}°.`
    + (d.lift_mm ? ` Nâng tới ${number(d.lift_mm)} mm.` : "");
  if (on) say(said, "said", "", "");
  else if (bare) say(said, "hint", "", "Chỉ đo góc thì bỏ qua phần này. Muốn xe tự vào vật thì khai số đo của xe. ", setup());
  else if (d && d.state === "DOCKED") say(said, "said good", "check", result());
  else if (d && d.state === "FAILED") say(said, "said bad", "warn", d.message);
  else if (plan.blocked) say(said, "hint", "", plan.blocked + " ", ...(plan.problems.length || plan.blocked.includes("Cài đặt") ? [setup()] : []));
  else say(said, "said", "", d ? d.message : "");
}

const driving = (data) => api("POST", "dock", data).then(() => notice(""), (ex) => notice(ex.message));
$("dock-go").addEventListener("click", () => driving(state.dock && state.dock.running ? { stop: true } : { code: state.object.code }));
$("dock-out").addEventListener("click", () => api("POST", "settings", { section: "demo", values: {} }).catch((ex) => notice(ex.message)));

// ---- hình từ camera hoặc lidar: hình và viền của cùng một khung được vẽ cùng lúc
let fetching = false;
async function showPicture() {
  if (fetching || document.hidden || page === "caidat" || (page === "vat" && $("scan").hidden) || !state.camera.ok) return;
  fetching = true;
  try {
    const outline = state.outline, scanning = page === "vat";
    const r = await fetch("/api/picture.png");
    if (!r.ok) return;
    const bitmap = await createImageBitmap(await r.blob());
    const canvas = $({ vat: "scan-view", dokiem: "check-view" }[page] ?? "view");
    if (canvas.clientWidth) paint(canvas, bitmap, scanning ? [] : outline, scanning);
    bitmap.close();
  } catch { /* máy đo vừa khởi động lại: khung sau vẽ tiếp */ } finally { fetching = false; }
}

function paint(canvas, bitmap, outline, center) {
  const w = canvas.width = Math.round(canvas.clientWidth * devicePixelRatio);
  const h = canvas.height = Math.round(w * bitmap.height / bitmap.width);
  canvas.style.aspectRatio = `${bitmap.width} / ${bitmap.height}`;
  const c = canvas.getContext("2d");
  c.imageSmoothingQuality = "high";
  c.drawImage(bitmap, 0, 0, w, h);
  c.lineCap = "round";
  const stroke = (width, color) => {
    c.beginPath();
    for (const [x1, y1, x2, y2] of outline) { c.moveTo(x1 * w, y1 * h); c.lineTo(x2 * w, y2 * h); }
    c.lineWidth = width * devicePixelRatio;
    c.strokeStyle = color;
    c.stroke();
  };
  stroke(6, "rgba(10, 21, 33, .55)");
  stroke(2.5, "#ff8a33");
  if (center) {                                              // khung ngắm khi quét vật
    c.strokeStyle = "#ff8a33"; c.lineWidth = 2 * devicePixelRatio;
    c.beginPath(); c.moveTo(w / 2, 0.2 * h); c.lineTo(w / 2, 0.8 * h); c.stroke();
  }
}

// ---- nhận trạng thái
function show(s) {
  const before = state && state.object && state.object.id;
  state = s;
  const cam = s.camera, link = $("link");
  link.className = "link " + (cam.ok ? "good" : "bad");
  link.lastElementChild.textContent = cam.ok ? `${cam.name}, ${number(cam.fps)} ${cam.lidar ? "vòng quét" : "hình"} mỗi giây` : s.title;
  if (page === "caidat") showSettingsState(s);
  if (page === "dokiem") showCheckState(s);
  if (page === "vat") {
    $("scan-note").textContent = !cam.ok ? s.title : cam.lidar ? "Quét vật cần camera 3D. Dùng lidar thì khai báo bằng kích thước hoặc bản vẽ CAD."
      : "Vạch cam phải đi qua vật.";
  }
  if (page === "do") {
    showNumbers(performance.now());
    showDock(s);
    if (s.object && s.object.id !== before && $("object").value !== s.object.id) fillObjects();
    $("empty").hidden = cam.ok || s.status === "PREPARING";
    $("empty-title").textContent = s.title;
    $("empty-text").textContent = s.message;
    $("empty-detail").textContent = s.detail;
    $("tries").hidden = s.status !== "NO_CAMERA";
    $("view-what").textContent = cam.lidar ? "Điểm lidar nhìn từ phía sau xe: càng gần càng sáng" : "Ảnh độ sâu: càng gần càng sáng";
    $("view-info").textContent = !cam.ok ? "" : cam.lidar ? `${number(cam.points)} điểm, ${number(s.ms)} ms mỗi vòng`
      : `${cam.size[0]} × ${cam.size[1]}, ${number(s.ms)} ms mỗi khung`;
    $("distance-hint").textContent = `từ ${s.mount.x_mm ? "tâm xe" : cam.lidar ? "lidar" : "camera"} tới mặt trước vật`;
    $("demo").hidden = !cam.demo;
    $("demo-title").textContent = cam.name;
    $("demo-how").textContent = s.dock ? "Đây là chỗ xe xuất phát. Kéo là xe ra lại chỗ đó." : "Kéo để đổi vị trí thật của vật rồi so với số đo được.";
    $("plan-what").textContent = "Nhìn từ trên xuống. " + (s.dock && (s.dock.running || s.dock.state === "DOCKED") ? "Xe vẽ đúng cỡ đã khai." : "Kim cam chỉ hướng xe cần quay tới.");
    if (cam.demo && !filled) fillDemo().catch((ex) => { filled = false; notice(ex.message); });
    for (const [key, set] of Object.entries(cam.demo ? sliders : {})) set(cam.demo[key]);
    $("zero").textContent = s.checking ? `Đang đo ${s.checking.done}/${s.checking.frames}` : s.mount.zeroed ? "Đặt lại mốc 0 ở đây" : "Đặt chỗ này làm mốc 0";
    $("zero").disabled = !s.pose || !!s.checking;
    if (s.link_error) notice(s.link_error); else if ($("notice").textContent.includes("robot")) notice("");
    drawPlan($("plan"), smooth ? { ...s, pose: smooth } : s);      // cùng một con số với phần chữ to
  }
  showPicture();
}

// ---- camera ảo, lidar ảo
const sliders = {};                                          // tên -> hàm đặt số, để theo kịp khi máy khác kéo
let filled = false;                                          // camera ảo có thể đã bật từ trang khác, nên không chờ lúc nó vừa bật
async function fillDemo() {
  filled = true;
  const { values, fields } = await api("GET", "settings");
  $("sliders").replaceChildren(...fields.demo.map((f) => {
    const out = el("output");
    const input = el("input", { type: "range", min: f.lo, max: f.hi, step: f.unit === "°" ? 0.5 : 10, value: values.demo[f.key] });
    const write = () => { out.textContent = `${number(+input.value, f.unit === "°" ? 1 : 0)} ${f.unit}`; };
    write();
    sliders[f.key] = (v) => { if (document.activeElement !== input) { input.value = v; write(); } };
    input.addEventListener("input", () => {
      write();
      api("POST", "settings", { section: "demo", values: { [f.key]: +input.value } }).catch((ex) => notice(ex.message));
    });
    return el("label", { textContent: f.label }, input, out);
  }));
}

const camera = (kind) => api("POST", "settings", { section: "camera", values: { kind } }).catch((ex) => notice(ex.message));
$("use-demo").addEventListener("click", () => camera("synthetic"));
$("use-lidar").addEventListener("click", () => camera("lidar-3d-16"));
$("stop-demo").addEventListener("click", () => camera("auto"));
$("zero").addEventListener("click", () => api("POST", "zero", {}).then(() => notice(""), (ex) => notice(ex.message)));
$("object").addEventListener("change", (e) => api("POST", "select", { id: e.target.value }).then(() => notice(""), (ex) => { notice(ex.message); fillObjects(); }));
addEventListener("hashchange", route);

const stream = new EventSource("/api/stream");
stream.onmessage = (e) => show(JSON.parse(e.data));
stream.onerror = () => {
  $("link").className = "link bad";
  $("link").lastElementChild.textContent = "Mất kết nối với máy đo, đang nối lại";
};
route();
