// Những thứ dùng chung: gọi máy đo, tạo phần tử, viết số kiểu Việt Nam.
export const $ = (id) => document.getElementById(id);

export async function api(method, path, data) {
  let r;
  try {
    r = await fetch("/api/" + path, data === undefined ? { method }
      : { method, body: JSON.stringify(data), headers: { "Content-Type": "application/json" } });
  } catch {
    throw new Error("Mất kết nối với máy đo");
  }
  const out = await r.json();
  if (!r.ok) throw new Error(out.error || "Máy đo báo lỗi " + r.status);
  return out;
}

// Tên vật do người dùng đặt nên luôn đưa vào dạng chữ, không bao giờ ghép vào HTML.
export function el(tag, props = {}, ...children) {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
}

export function svg(tag, attrs = {}, ...children) {
  const e = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  e.append(...children);
  return e;
}

const NUMBER = [0, 1, 2].map((d) => new Intl.NumberFormat("vi-VN",
  { minimumFractionDigits: d, maximumFractionDigits: d, useGrouping: false }));
export const number = (v, digits = 0) => NUMBER[digits].format(Math.abs(v) < 0.5 / 10 ** digits ? 0 : v);      // không viết -0,0

const PATHS = {
  left: "M4 12a8 8 0 1 0 3-6.2M4 4v5h5",            // xoay trái (ngược chiều kim đồng hồ)
  right: "M20 12a8 8 0 1 1-3-6.2M20 4v5h-5",
  check: "M4 12.5l5.5 5.5L20 7",
  warn: "M12 3.5L2.5 20h19zM12 10v4.5M12 17.4v.1",
};
export const icon = (name) => svg("svg", { viewBox: "0 0 24 24", "aria-hidden": "true" }, svg("path", { d: PATHS[name] }));

// Một ô nhập theo mô tả từ máy đo: {key, label, default, lo, hi, unit, type, choices, hint}.
export function field(f, value, onchange) {
  let input;
  if (f.type === "choice") {
    input = el("select", {}, ...f.choices.map(([v, name]) => el("option", { value: v, textContent: name })));
    input.value = value;
  } else if (f.type === "bool") {
    input = el("input", { type: "checkbox", checked: value });
  } else {
    input = el("input", { type: "text", autocomplete: "off", value: Array.isArray(value) ? value.join(", ") : value });
    if (f.type === "number") input.inputMode = "decimal";
  }
  input.name = f.key;
  const label = el("span", { textContent: f.label });
  const read = () => (f.type === "bool" ? input.checked : f.type === "number" ? input.value.trim().replace(",", ".") : input.value);
  if (onchange) input.addEventListener(f.type === "number" || f.type === "heights" || f.type === "text" ? "input" : "change", () => onchange(read(), input));
  const box = f.type === "bool" ? el("label", { className: "field check" }, input, label)
    : el("label", { className: "field" }, label, f.type === "number" ? el("span", { className: "unit" }, input, el("span", { textContent: f.unit })) : input);
  if (f.hint) box.append(el("span", { className: "hint", textContent: f.hint }));
  return Object.assign(box, { read, input, spec: f });
}

// Ô có điều kiện chỉ hiện khi ô kia đang mang một trong các giá trị đó: spec.when = [khóa ô kia, [giá trị, ...]].
export function relate(rows) {
  for (const r of rows) {
    const [key, values] = r.spec.when ?? [];
    if (key) r.hidden = !values.includes(rows.find((q) => q.spec.key === key).read());
  }
}
