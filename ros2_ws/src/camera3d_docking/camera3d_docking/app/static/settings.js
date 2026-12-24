// Màn hình cài đặt: mỗi ô tự lưu khi đổi xong và báo kết quả ngay dưới ô đó.
import { $, api, el, field, number } from "./util.js";

export async function openSettings() {
  $("page-caidat").inert = true;                             // số cũ đang chờ thay bằng số mới: chưa cho sửa
  const { values, fields } = await api("GET", "settings").finally(() => { $("page-caidat").inert = false; });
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
        } catch (ex) {
          note.className = "state bad"; note.textContent = ex.message;
          row.input.setAttribute("aria-invalid", "true");
        }
      });
      return row;
    });
    box.replaceChildren(...rows);
    lock(rows);
  }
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
