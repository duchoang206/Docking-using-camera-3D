// Hình xe đứng ở chỗ dừng, nhìn từ trên xuống, đúng tỷ lệ (mm): xe đi từ trái sang phải, vào vật.
import { svg, number } from "./util.js";

const rect = (cls, [x1, y1, x2, y2]) => svg("rect", { class: cls, x: x1, y: -y2, width: x2 - x1, height: y2 - y1 });

// view: câu trả lời của /api/preview, gồm hình khối của vật, chỗ xe dừng (plan) và cỡ xe (robot).
export function drawEnter(root, { boxes, dots, size_mm: [wide, deep], plan, robot, robot_ready }) {
  const cars = robot.map(([x1, y1, x2, y2]) => [x1 + plan.goal_mm, y1, x2 + plan.goal_mm, y2]);
  const long = Math.max(...cars.map((r) => r[2]), deep) - Math.min(...cars.map((r) => r[0]), 0);
  const left = Math.min(...cars.map((r) => r[0]), 0) - 0.03 * long, right = Math.max(...cars.map((r) => r[2]), deep) + 0.03 * long;
  const half = Math.max(wide / 2, ...cars.map((r) => Math.abs(r[1])), ...cars.map((r) => Math.abs(r[3])));
  const px = (right - left) / Math.max(root.clientWidth, 1);              // 1 px trên màn hình bằng bao nhiêu mm
  const top = -half - 12 * px, height = 2 * half + 62 * px;
  root.setAttribute("viewBox", `${left} ${top} ${right - left} ${height}`);
  root.style.aspectRatio = `${right - left} / ${height}`;
  const [low, high] = plan.band_mm, out = [];
  const faint = svg("g", { class: "faint" }), solid = svg("g", { class: "solid-part" });     // phần nằm ngang tầm với càng hoặc thân xe thì vẽ đậm
  for (const [x, y, z, sx, sy, sz, yaw] of boxes) {
    const hit = z - sz / 2 < high && z + sz / 2 > low;
    (hit ? solid : faint).append(svg("rect", { x: x - sx / 2, y: -y - sy / 2, width: sx, height: sy, transform: `rotate(${-yaw * 180 / Math.PI} ${x} ${-y})` }));
  }
  let d = "";
  for (const [x, y, z] of dots) if (z > low && z < high) d += `M${x} ${-y}h0`;
  if (d) solid.append(svg("path", { d, "stroke-width": 3 * px }));
  out.push(faint, ...cars.map((r) => rect(robot_ready && plan.problems.length ? "car bad" : "car", r)), solid);      // vật chắn vẽ đè lên xe: vướng chỗ nào thấy chỗ đó
  // Tâm xe, mặt trước vật, và khoảng cách giữa hai chỗ đó.
  const x = plan.goal_mm, y = half + 26 * px, c = 7 * px;
  out.push(svg("path", { class: "centre", d: `M${x - c} 0H${x + c}M${x} ${-c}V${c}` }));
  out.push(svg("path", { class: "dim", d: `M${x} ${c * 1.6}V${y + 6 * px}M0 ${half}V${y + 6 * px}M${x} ${y}H0` }));
  out.push(svg("path", { class: "front", d: `M0 ${-wide / 2}V${wide / 2}` }));
  const t = svg("text", { x: x / 2, y: y + 17 * px, "font-size": 14 * px, "stroke-width": 5 * px });
  t.textContent = number(Math.abs(x)) + " mm";
  out.push(t);
  root.replaceChildren(...out);
}

// Những con số xe sẽ dùng, viết thành câu.
export function describePlan(p) {
  const mm = (v) => number(v) + " mm", out = [];
  out.push(p.goal_mm > 0 ? `Tâm xe dừng ở trong vật, cách mặt trước ${mm(p.goal_mm)}.` : `Tâm xe dừng cách mặt trước vật ${mm(-p.goal_mm)}.`);
  out.push(`Bắt đầu vào khi tâm xe cách mặt vật ${mm(-p.start_mm)}.`);
  if (p.way === "fork" && p.lift_in_mm !== null) out.push(`Mặt trên càng ở ${mm(p.lift_in_mm)} lúc vào, xong thì nâng tới ${mm(p.lift_up_mm)}.`);
  if (p.way === "under" && p.lift_up_mm !== null) out.push(`Mặt nâng ở ${mm(p.lift_in_mm)} lúc vào, xong thì nâng tới ${mm(p.lift_up_mm)}.`);
  if (p.clear_mm !== null && p.clear_mm >= 0) out.push(`Khe hở nhỏ nhất mỗi bên ${mm(p.clear_mm)}.`);
  if (p.needs_odom) out.push("Đoạn cuối camera quá gần vật nên xe phải gửi odometry.");
  return out;
}
