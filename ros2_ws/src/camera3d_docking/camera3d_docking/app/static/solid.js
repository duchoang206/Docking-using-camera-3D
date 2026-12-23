// Hình khối của vật đang khai báo: WebGL phép chiếu vuông góc như bản vẽ kỹ thuật, kéo để xoay, có ghi kích thước.
import { svg, number } from "./util.js";

const VERTEX = `attribute vec3 p, n; attribute float f; uniform mat3 r; uniform vec3 mid, scale; uniform float dot_size;
varying vec3 color; uniform vec3 body, face; uniform float flat_color;
void main() {
  vec3 q = r * (p - mid), m = r * n;
  gl_Position = vec4(q.xy * scale.xy, -q.z * scale.z, 1.0);
  gl_PointSize = dot_size;
  float light = 0.62 + 0.38 * max(dot(m, normalize(vec3(-0.35, 0.75, 0.6))), 0.0) + 0.1 * m.z;
  color = mix(mix(body * light, face * (0.55 + 0.5 * light), f), mix(body, face, f), flat_color);
}`;
const FRAGMENT = "precision mediump float; varying vec3 color; void main() { gl_FragColor = vec4(color, 1.0); }";

export class Solid {
  constructor(stage, canvas, dims) {
    Object.assign(this, { stage, canvas, dims, turn: 0.62, tilt: 0.42, view: null });
    this.gl = canvas.getContext("webgl", { antialias: true, alpha: true });
    if (this.gl) this.compile();
    let last = null;
    stage.addEventListener("pointerdown", (e) => { last = [e.clientX, e.clientY]; stage.setPointerCapture(e.pointerId); });
    stage.addEventListener("pointermove", (e) => {
      if (!last) return;
      this.turn += (e.clientX - last[0]) * 0.01;
      this.tilt = Math.min(1.5, Math.max(-0.2, this.tilt + (e.clientY - last[1]) * 0.01));
      last = [e.clientX, e.clientY];
      this.draw();
    });
    for (const k of ["pointerup", "pointercancel"]) stage.addEventListener(k, () => { last = null; });
    new ResizeObserver(() => this.draw()).observe(stage);
  }

  compile() {
    const gl = this.gl, program = this.program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, VERTEX], [gl.FRAGMENT_SHADER, FRAGMENT]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, source); gl.compileShader(s); gl.attachShader(program, s);
    }
    gl.linkProgram(program); gl.useProgram(program);
    this.at = Object.fromEntries(["r", "mid", "scale", "dot_size", "body", "face", "flat_color"].map((k) => [k, gl.getUniformLocation(program, k)]));
    this.buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    ["p", "n", "f"].forEach((k, i) => {
      const a = gl.getAttribLocation(program, k);
      gl.enableVertexAttribArray(a);
      gl.vertexAttribPointer(a, i < 2 ? 3 : 1, gl.FLOAT, false, 28, [0, 12, 24][i]);
    });
  }

  show(view) {                                               // {boxes, dots, size_mm} từ /api/preview
    this.view = view;
    const tri = [], lines = [];
    const front = Math.min(...view.boxes.map((b) => b[0] - b[3] / 2));
    this.lo = [Infinity, Infinity, Infinity]; this.hi = this.lo.map((v) => -v);
    const grow = (p) => p.forEach((v, k) => { this.lo[k] = Math.min(this.lo[k], v); this.hi[k] = Math.max(this.hi[k], v); });
    for (const [cx, cy, cz, sx, sy, sz, yaw] of view.boxes) {
      const c = Math.cos(yaw), s = Math.sin(yaw);
      const at = (x, y, z) => { const u = x * sx / 2, v = y * sy / 2; return [cx + c * u - s * v, cy + s * u + c * v, cz + z * sz / 2]; };
      for (let axis = 0; axis < 3; axis++) for (const side of [-1, 1]) {
        const corner = (a, b) => { const q = [0, 0, 0]; q[axis] = side; q[(axis + 1) % 3] = a; q[(axis + 2) % 3] = b; return at(...q); };
        const V = [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)];
        const u = [0, 0, 0]; u[axis] = side;
        const n = [c * u[0] - s * u[1], s * u[0] + c * u[1], u[2]];
        const isFront = n[0] < -0.3 && (yaw !== 0 || cx - sx / 2 < front + 30) ? 1 : 0;      // khối đặt chéo: hai cánh chữ V
        for (const k of [0, 1, 2, 0, 2, 3]) tri.push(...V[k], ...n, isFront);
        for (let k = 0; k < 4; k++) lines.push(...V[k], ...n, 0, ...V[(k + 1) % 4], ...n, 0);
        V.forEach(grow);
      }
    }
    const dots = [];
    const near = Math.min(...view.dots.map((p) => p[0])) + 0.02 * view.size_mm[1] + 15;
    for (const p of view.dots) { dots.push(...p, 0, 0, 1, p[0] < near ? 1 : 0); grow(p); }
    this.parts = [[tri, 4], [lines, 1], [dots, 0]];          // 4: TRIANGLES, 1: LINES, 0: POINTS
    this.draw();
  }

  draw() {
    if (!this.view || !this.parts.some(([d]) => d.length)) return;
    const w = this.stage.clientWidth, h = this.stage.clientHeight, dpr = devicePixelRatio;
    if (!w) return;
    const [ct, st, cp, sp] = [Math.cos(this.turn), Math.sin(this.turn), Math.cos(this.tilt), Math.sin(this.tilt)];
    // Nhìn vào mặt trước (vật nằm phía +x): phải màn hình = -y, lên = z, về phía người xem = -x; rồi xoay và ngửa.
    const right = [-st, -ct, 0], up = [ct * sp, -st * sp, cp], near = [-ct * cp, st * cp, sp];
    const mid = this.lo.map((v, k) => (v + this.hi[k]) / 2), size = this.hi.map((v, k) => v - this.lo[k]);
    const extent = (axis) => axis.reduce((s, v, k) => s + Math.abs(v) * size[k], 0);
    const scale = Math.min((w - 130) / extent(right), (h - 110) / extent(up));                         // px mỗi mm
    const flat = (p) => [w / 2 + scale * right.reduce((s, v, k) => s + v * (p[k] - mid[k]), 0),
      h / 2 - scale * up.reduce((s, v, k) => s + v * (p[k] - mid[k]), 0)];
    this.label(flat, w, h);
    const gl = this.gl;
    if (!gl) return;
    this.canvas.width = w * dpr; this.canvas.height = h * dpr;
    gl.viewport(0, 0, w * dpr, h * dpr);
    gl.enable(gl.DEPTH_TEST); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1, 1);
    gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.uniformMatrix3fv(this.at.r, false, [0, 1, 2].flatMap((k) => [right[k], up[k], near[k]]));
    gl.uniform3fv(this.at.mid, mid);
    gl.uniform3f(this.at.scale, 2 * scale / w, 2 * scale / h, 1 / (extent(near) + 1));
    gl.uniform1f(this.at.dot_size, 3 * dpr);
    gl.uniform3f(this.at.face, 0.98, 0.55, 0.22);
    const dark = matchMedia("(prefers-color-scheme: dark)").matches;
    for (const [data, mode] of this.parts) {
      if (!data.length) continue;
      gl.uniform1f(this.at.flat_color, mode === 4 ? 0 : 1);
      gl.uniform3f(this.at.body, ...(mode === 4 ? [0.76, 0.82, 0.87] : mode === 1 ? [0.16, 0.25, 0.33] : dark ? [0.55, 0.75, 0.92] : [0.1, 0.29, 0.47]));
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(data), gl.STATIC_DRAW);
      gl.drawArrays(mode, 0, data.length / 7);
    }
  }

  label(flat, w, h) {                                        // ba kích thước đặt ở ba cạnh dưới và cạnh đứng ngoài cùng
    const { lo, hi } = this, [rong, sau, cao] = this.view.size_mm, out = [];
    const center = flat(lo.map((v, k) => (v + hi[k]) / 2));
    const seen = Math.sin(this.turn) >= 0 ? hi[1] : lo[1], other = seen === hi[1] ? lo[1] : hi[1];
    const edges = [[[lo[0], lo[1], lo[2]], [lo[0], hi[1], lo[2]], rong], [[lo[0], seen, lo[2]], [hi[0], seen, lo[2]], sau],
      [[lo[0], other, lo[2]], [lo[0], other, hi[2]], cao]];
    for (const [a, b, value] of edges) {
      const [x1, y1] = flat(a), [x2, y2] = flat(b), length = Math.hypot(x2 - x1, y2 - y1);
      if (length < 22) continue;                             // nhìn dọc theo cạnh đó: không ghi
      let nx = (y2 - y1) / length, ny = (x1 - x2) / length;
      if (nx * ((x1 + x2) / 2 - center[0]) + ny * ((y1 + y2) / 2 - center[1]) < 0) { nx = -nx; ny = -ny; }
      const off = 16, tag = 22 + 8 * Math.abs(ny) + 5 * number(value).length * Math.abs(nx);       // số không chạm đường kích thước
      out.push(svg("line", { x1: x1 + nx * off, y1: y1 + ny * off, x2: x2 + nx * off, y2: y2 + ny * off }));
      for (const [x, y] of [[x1, y1], [x2, y2]]) out.push(svg("line", { x1: x + nx * 6, y1: y + ny * 6, x2: x + nx * 21, y2: y + ny * 21 }));
      const t = svg("text", { x: (x1 + x2) / 2 + nx * tag, y: (y1 + y2) / 2 + ny * tag + 5 });
      t.textContent = number(value);
      out.push(t);
    }
    this.dims.setAttribute("viewBox", `0 0 ${w} ${h}`);
    this.dims.replaceChildren(...out);
  }
}
