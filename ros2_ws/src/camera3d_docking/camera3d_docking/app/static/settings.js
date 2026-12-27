// Màn hình cài đặt: mỗi ô tự lưu khi đổi xong và báo kết quả ngay dưới ô đó.
import { $, api, el, field, number, relate, svg } from "./util.js";

export async function openSettings() {
  $("page-caidat").inert = true;                             // số cũ đang chờ thay bằng số mới: chưa cho sửa
  const { values, fields, robots } = await api("GET", "settings").finally(() => { $("page-caidat").inert = false; });
  for (const box of document.querySelectorAll("[data-section]")) {
    const section = box.dataset.section;
    const rows = fields[section].map((f) => {
      const row = field(f, values[section][f.key]);
      const note = el("span", { className: "state", role: "status" });
      row.append(note);
      row.input.addEventListener("change", async () => {
        try {
          const saved = await api("POST", "settings", { section, values: { [f.key]: row.read() } });
          for (const r of f.key === "auto" ? rows : [row]) {     // bỏ tự tính: các ô kia nhận số đang dùng
            if (r.spec.type !== "bool" && r.spec.type !== "choice") r.input.value = saved.values[r.spec.key];
          }
          note.className = "state"; note.textContent = "Đã lưu";
          row.input.removeAttribute("aria-invalid");
          setTimeout(() => { note.textContent = ""; }, 2000);
          lock(rows);
          relate(rows);
          values[section] = saved.values;
          if (section === "robot" || section === "mount") drawCar(values);
        } catch (ex) {
          note.className = "state bad"; note.textContent = ex.message;
          row.input.setAttribute("aria-invalid", "true");
        }
      });
      return row;
    });
    box.replaceChildren(...rows);
    lock(rows);
    relate(rows);
  }
  $("robots").replaceChildren(...robots.map((r) => {
    const b = el("button", { type: "button", className: "button", textContent: r.name });
    b.addEventListener("click", async () => { await api("POST", "settings", { section: "robot", values: r.values }); openSettings(); });
    return b;
  }));
  drawCar(values);
}

// Xe theo số đang khai: mỗi số nằm ở đâu trên xe. x tới phía vào vật (bên phải hình), y sang trái (lên trên).
function drawCar({ robot: r, mount }) {
  const root = $("car"), forks = r.forks ? r.fork_length : 0, right = r.front + forks, half = Math.max(r.width, forks && r.fork_outer) / 2;
  const px = (right + r.back) / Math.max(root.clientWidth - 90, 120);              // 1 px bằng bao nhiêu mm
  const under = r.front < 0, rows = 1 + !!forks + under, box = [-r.back - 64 * px, -half - 14 * px, right + r.back + 90 * px, 2 * half + (30 + 30 * rows) * px];
  root.setAttribute("viewBox", box.join(" "));
  root.style.aspectRatio = `${box[2]} / ${box[3]}`;
  const rect = (x, y, w, h) => svg("rect", { class: "car", x, y, width: w, height: h });
  const out = [rect(-r.back, -r.width / 2, Math.max(r.back + r.front, 0), r.width)];
  if (forks) for (const y of [-r.fork_outer / 2, r.fork_outer / 2 - r.fork_width]) out.push(rect(r.front, y, forks, r.fork_width));
  const dim = (x1, y1, x2, y2, value, dx, dy) => {
    const flat = y1 === y2, k = 5 * px;
    out.push(svg("path", { class: "dim", d: `M${x1} ${y1}L${x2} ${y2}` + [[x1, y1], [x2, y2]].map(([x, y]) => (flat ? `M${x} ${y - k}V${y + k}` : `M${x - k} ${y}H${x + k}`)).join("") }));
    const t = svg("text", { x: (x1 + x2) / 2 + dx * px, y: (y1 + y2) / 2 + dy * px, "font-size": 14 * px, "stroke-width": 5 * px });
    t.textContent = number(value);
    out.push(t);
  };
  const low = half + 14 * px;
  dim(-r.back, low, 0, low, r.back, 0, 17);
  dim(0, low + under * 60 * px, r.front, low + under * 60 * px, r.front, 0, 17);       // bánh dưới càng: tâm xe ở trước lưng càng
  dim(-r.back - 16 * px, -r.width / 2, -r.back - 16 * px, r.width / 2, r.width, -24, 5);
  if (forks) dim(r.front, low + 30 * px, right, low + 30 * px, r.fork_length, 0, 17);
  const c = 7 * px;
  out.push(svg("path", { class: "centre", d: `M${-c} 0H${c}M0 ${-c}V${c}` }), svg("circle", { class: "eye", cx: mount.x, cy: -mount.y, r: 4.5 * px }));
  root.replaceChildren(...out);
}

function lock(rows) {                                        // tự tính từ sàn thì ba ô kia chỉ để xem
  const auto = rows.find((r) => r.spec.key === "auto");
  if (auto) for (const r of rows) if (["height", "pitch", "roll"].includes(r.spec.key)) r.input.disabled = auto.input.checked;
}

let last = 0;
export async function showSettingsState(s) {
  const m = s.mount;
  $("mount-now").textContent = m.height_mm === undefined ? "Chưa đo được vị trí lắp."
    : `Đang dùng: cao ${number(m.height_mm)} mm, chúc xuống ${number(m.pitch_deg, 1)}°, nghiêng bên ${number(m.roll_deg, 1)}°` + (m.auto ? " (tự tính từ mặt sàn)." : ".");
  $("clear-zero").disabled = !m.zeroed;
  if (performance.now() - last < 500) return;
  last = performance.now();
  try { $("sample").textContent = JSON.stringify(await api("GET", "pose")); } catch { /* đang nối lại */ }
}

$("clear-zero").addEventListener("click", async () => { await api("POST", "zero", { clear: true }); openSettings(); });
