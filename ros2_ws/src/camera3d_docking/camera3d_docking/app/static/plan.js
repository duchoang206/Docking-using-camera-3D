// Hình chiếu bằng đúng tỷ lệ (mm): xe ở dưới nhìn lên, thước đo góc quanh xe, kim chỉ hướng cần quay tới.
import { svg, number } from "./util.js";

const RAD = Math.PI / 180;
// Hệ của xe: x tới trước, y sang trái. Trên hình: x đi lên, y đi sang trái.
const P = (x, y) => [-y, -x];
const at = (deg, r) => P(r * Math.cos(deg * RAD), r * Math.sin(deg * RAD));
const line = (cls, [x1, y1], [x2, y2]) => svg("line", { class: cls, x1, y1, x2, y2 });

const REACH = [2200, 3000, 4000, 5000];
let reach = REACH[1];

// Nấc nhỏ nhất chứa đủ vật; chỉ thu lại khi dư hẳn, để hình không giật qua lại giữa hai nấc.
function fit(top) {
  const far = top.object.length ? Math.max(...top.object.map(([x]) => x)) + 150 : 0;
  const want = REACH.find((r) => r >= far) ?? REACH.at(-1);
  if (far && (want > reach || far < 0.93 * want)) reach = want;
}

export function drawPlan(root, state) {
  const { pose, top, dock } = state;
  const inside = dock && (dock.running || dock.state === "DOCKED") && state.robot.length;       // xe đang vào vật: vẽ xe đúng cỡ, bỏ thước đo góc
  if (top) fit(top);
  const box = root.getBoundingClientRect();
  const height = reach + Math.max(0.2 * reach, ...(inside ? state.robot.map(([x]) => 100 - x) : [])), width = height * box.width / Math.max(box.height, 1);
  root.setAttribute("viewBox", `${-width / 2} ${-reach} ${width} ${height}`);
  const mm = height / Math.max(box.height, 1);                                  // 1 px trên màn hình bằng bao nhiêu mm
  const label = (text, [x, y], cls = "", size = 14, anchor = "middle") => {
    const t = svg("text", { class: cls, x, y: y + 0.35 * size * mm, "font-size": size * mm, "stroke-width": 5 * mm, "text-anchor": anchor });
    t.textContent = text;
    return t;
  };
  const out = [];
  for (let x = 500; x < reach; x += 500) out.push(line("grid-line", [-width / 2, -x], [width / 2, -x]));
  if (top) {
    let d = "";
    for (let k = 0; k < top.points.length; k += 2) d += `M${-top.points[k + 1]} ${-top.points[k]}h0`;
    out.push(svg("path", { class: "cloud", d, "stroke-width": 3 * mm }));
  }
  if (inside) {
    if (top && top.object.length) {
      const corners = top.object.map(([x, y]) => P(x, y));
      out.push(svg("polygon", { class: "body", points: corners.join(" ") }), line("face", corners[0], corners[1]));
    }
    for (const [x1, y1, x2, y2] of state.robot) out.push(svg("rect", { class: "robot real", x: -y2, y: -x2, width: y2 - y1, height: x2 - x1 }));
    if (top) out.push(svg("circle", { class: "eye", cx: -top.camera[1], cy: -top.camera[0], r: 4 * mm }));
    root.replaceChildren(...out);
    return;
  }
  const r = 0.3 * reach;
  // Thân xe chỉ để dễ hình dung, vẽ lùi sau camera; cỡ không đổi trên màn hình.
  const w = 26 * mm, l = 40 * mm, eye = top ? P(...top.camera) : [0, 0];
  out.push(svg("path", { class: "robot", d: `M${-w} ${l}V${10 * mm}L${-0.7 * w} ${4 * mm}H${0.7 * w}L${w} ${10 * mm}V${l}Z` }));
  for (let a = -45; a <= 45; a += 5) {
    const major = a % 15 === 0;
    out.push(line("tick", at(a, r), at(a, r + (major ? 14 : 7) * mm)));
    if (major && !(pose && Math.abs(a - pose.angle_deg) * RAD * r < 34 * mm)) out.push(label(Math.abs(a) + "°", at(a, r + 25 * mm), "", 12));
  }
  out.push(line("ahead", P(0, 0), P(r, 0)));
  if (pose && top && top.object.length) {
    const a = pose.angle_deg, corners = top.object.map(([x, y]) => P(x, y));
    const [ax, ay] = at(0, r), [bx, by] = at(a, r);
    out.push(svg("path", { class: "sector", d: `M0 0L${ax} ${ay}A${r} ${r} 0 0 ${a > 0 ? 0 : 1} ${bx} ${by}Z` }));
    out.push(svg("polygon", { class: "body", points: corners.join(" ") }), line("face", corners[0], corners[1]));
    // Đường tâm của vật kéo về phía xe, và hai kích thước vuông góc với nhau.
    const c = Math.cos(a * RAD), s = Math.sin(a * RAD);
    const fx = (top.object[0][0] + top.object[1][0]) / 2, fy = (top.object[0][1] + top.object[1][1]) / 2;
    const foot = [fx - pose.distance_mm * c, fy - pose.distance_mm * s];        // chân đường vuông góc hạ từ camera
    out.push(line("axis", P(...foot), P(fx, fy)));
    const cam = P(...top.camera);
    if (Math.abs(pose.lateral_mm) > 20 * mm) {
      const side = Math.sign(pose.lateral_mm);
      out.push(line("dim", cam, P(...foot)));
      for (const [q, k] of [[cam, 1], [P(...foot), -1]]) {                      // mũi tên hai đầu
        const [ux, uy] = P(-s * side * k, c * side * k), h = 7 * mm;
        out.push(line("dim", q, [q[0] - ux * h - uy * h * 0.4, q[1] - uy * h + ux * h * 0.4]),
          line("dim", q, [q[0] - ux * h + uy * h * 0.4, q[1] - uy * h - ux * h * 0.4]));
      }
    }
    out.push(line("needle", P(0, 0), [bx, by]), label(number(Math.abs(a), 1) + "°", at(a, r + 26 * mm), "on", 16));
    // Khoảng cách ghi cạnh đường tâm, trong lòng thước, ở phía vướng ít đường hơn (hướng xe, kim).
    const [tx, ty] = P(foot[0] + 0.5 * r * c, foot[1] + 0.5 * r * s);
    const crossed = (side) => [0, -0.5 * r * s].filter((x) => (x - tx) * side > -4 * mm && (x - tx) * side < 48 * mm).length;
    const right = crossed(1) <= crossed(-1);
    out.push(label(number(pose.distance_mm), [tx + (right ? 9 : -9) * mm, ty], "on", 14, right ? "start" : "end"));
    if (Math.abs(pose.lateral_mm) > 20 * mm) {
      const [qx, qy] = P(...foot);
      out.push(label(number(Math.abs(pose.lateral_mm)), [(eye[0] + qx) / 2, Math.max(eye[1], qy) + 24 * mm], "on"));
    }
  }
  out.push(svg("circle", { class: "eye", cx: eye[0], cy: eye[1], r: 4 * mm }));
  root.replaceChildren(...out);
}
