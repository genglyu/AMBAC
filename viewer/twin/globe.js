import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { unzlibSync } from 'three/addons/libs/fflate.module.js';

const $ = (s) => document.querySelector(s);
export function unpack(s, kind = Float32Array) {
  const bytes = unzlibSync(Uint8Array.from(atob(s), (c) => c.charCodeAt(0)));
  return new kind(bytes.buffer, bytes.byteOffset, bytes.byteLength / kind.BYTES_PER_ELEMENT);
}
const stops = [0.12, 0.2, 0.32, 0.5, 0.8, 1.25, 2, 4, 9.5],
  shades = [
    '#283059',
    '#324f99',
    '#317eba',
    '#25b5bf',
    '#6bd6b3',
    '#d3de82',
    '#ffc16a',
    '#f27a4f',
    '#ffe0ba',
  ];
const colors = shades.map((c) => new T.Color(c)),
  ln = (t) => Math.log(t / stops[0]) / Math.log(stops.at(-1) / stops[0]);
function color(v) {
  const j = Math.max(
    0,
    Math.min(
      stops.length - 2,
      stops.findLastIndex((a) => v >= a),
    ),
  );
  return colors[j]
    .clone()
    .lerp(
      colors[j + 1],
      T.MathUtils.clamp(Math.log(v / stops[j]) / Math.log(stops[j + 1] / stops[j]), 0, 1),
    );
}
const poles = ['前 +X', '左 +Y', '上 +Z', '后 −X', '右 −Y', '下 −Z'].map((name, i) => {
  const p = new T.Vector3().setComponent(i % 3, i < 3 ? 1 : -1);
  return { p, name };
});
function dpr() {
  return Math.min(2, devicePixelRatio || 1);
}
const rad = Math.PI / 180;
export class Globe {
  constructor(data, inspect) {
    this.dirs = unpack(data.d);
    this.faces = unpack(data.faces, Uint16Array);
    this.n = data.count;
    this.flat = unpack(data.map, Uint16Array);
    this.nx = data.nx;
    this.ny = data.ny;
    this.inspect = inspect;
    this.root = $('#viewport');
    this.map = $('#map2');
    this.canvas = $('#space');
    this.overlay = $('#annotations');
    this.probe = new T.Vector3(1, 0, 0);
    this.axes = poles.map(({ name }) => {
      const tag = document.createElement('span');
      tag.textContent = name;
      this.overlay.appendChild(tag);
      return tag;
    });
    this.dot = document.createElement('span');
    this.dot.className = 'probe';
    this.overlay.appendChild(this.dot);
    this.mode = 'sphere';
    $('#keyscale').style.background =
      'linear-gradient(90deg,' + shades.map((s, i) => s + ' ' + ln(stops[i]) * 100 + '%').join(',') + ')';
    $('#keyticks').innerHTML = [0.12, 0.25, 0.5, 1, 2, 4, 9.5]
      .map((v) => '<span style="left:' + ln(v) * 100 + '%">' + v + '</span>')
      .join('');
    if (this.canvas.getContext('webgl2', { antialias: true, alpha: true })) {
      this.renderer = new T.WebGLRenderer({ canvas: this.canvas, alpha: true, antialias: true });
      this.renderer.setPixelRatio(dpr());
      this.camera = new T.OrthographicCamera(-2, 2, 1.4, -1.4, 0.1, 40);
      this.camera.up.set(0, 0, 1);
      this.scene = new T.Scene();
      this.controls = new OrbitControls(this.camera, this.canvas);
      this.controls.enablePan = false;
      this.controls.enableZoom = false;
      this.controls.rotateSpeed = 0.7;
      this.controls.addEventListener('change', () => this.render());
      this.ray = new T.Raycaster();
      this.home();
    } else {
      for (const node of document.querySelectorAll('#modes button'))
        node.disabled = node.dataset.mode !== 'flat';
      this.mode = 'flat';
    }
    let down = null;
    for (const el of [this.canvas, this.map]) {
      el.onpointerdown = (e) => {
        down = [e.clientX, e.clientY];
      };
      el.onpointerup = (e) => {
        if (down && Math.hypot(down[0] - e.clientX, down[1] - e.clientY) < 5) this.read(e);
        down = null;
      };
      el.onpointercancel = () => {
        down = null;
      };
      el.onpointermove = (e) => {
        if (!e.buttons && e.pointerType === 'mouse' && !down) this.read(e);
      };
    }
    new ResizeObserver(() => this.resize()).observe(this.root);
  }
  home() {
    if (!this.camera) return;
    this.camera.position.set(3.55, -4.2, 2.2);
    this.camera.lookAt(0, 0, 0);
    this.controls.update();
    this.render();
  }
  resize() {
    const w = this.root.clientWidth,
      h = this.root.clientHeight;
    if (!w || !h) return;
    this.w = w;
    this.h = h;
    if (this.renderer) {
      const a = w / h,
        half = Math.max(1.26, 1.32 / a);
      Object.assign(this.camera, { left: -half * a, right: half * a, top: half, bottom: -half });
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h, false);
    }
    this.render();
  }
  nearest(x, y, z) {
    let best = -Infinity,
      id = 0;
    const a = this.dirs;
    for (let i = 0; i < a.length; i += 3) {
      const d = a[i] * x + a[i + 1] * y + a[i + 2] * z;
      if (d > best) {
        best = d;
        id = i / 3;
      }
    }
    return id;
  }
  read(e) {
    const box = e.target.getBoundingClientRect(),
      x = e.clientX - box.left,
      y = e.clientY - box.top;
    let id;
    if (this.mode === 'flat') {
      const [l, t, w, h] = this.area;
      if (x < l || x >= l + w || y < t || y >= t + h) return;
      id = this.flat[Math.floor(((y - t) * this.ny) / h) * this.nx + Math.floor(((x - l) * this.nx) / w)];
    } else {
      this.ray.setFromCamera({ x: (2 * x) / box.width - 1, y: 1 - (2 * y) / box.height }, this.camera);
      const hit = this.ray.intersectObject(this.mesh)[0];
      if (!hit) return;
      const p = hit.point.normalize();
      id = this.nearest(p.x, p.y, p.z);
    }
    this.inspect(id);
  }
  set(data, maximum, mode) {
    if (!this.renderer) mode = 'flat';
    this.values = data;
    this.max = maximum;
    this.mode = mode;
    this.map.hidden = mode !== 'flat';
    this.canvas.hidden = !this.map.hidden;
    $('#reset').hidden = mode === 'flat';
    $('#rotateHint').textContent =
      mode === 'flat'
        ? '横轴为方位角，纵轴为仰角 · 点按读数'
        : mode === 'polar'
          ? '半径与加速度成正比 · 拖动旋转'
          : '拖动旋转 · 移动指针或点按读数';
    if (mode === 'flat') this.createMap();
    else this.createMesh();
    this.resize();
  }
  createMap() {
    const img = (this.img = document.createElement('canvas'));
    img.width = this.nx;
    img.height = this.ny;
    const c = img.getContext('2d');
    const bitmap = c.createImageData(img.width, img.height);
    const rgb = Uint32Array.from(this.values, (x) => {
      const h = color(x).getHex();
      return (255 << 24) | ((h & 255) << 16) | (h & 65280) | (h >> 16);
    });
    const ints = new Uint32Array(bitmap.data.buffer);
    this.flat.forEach((id, i) => (ints[i] = rgb[id]));
    c.putImageData(bitmap, 0, 0);
  }
  createMesh() {
    this.scene.children.slice().forEach((o) => {
      o.geometry.dispose();
      o.material.dispose();
      this.scene.remove(o);
    });
    const geometry = new T.BufferGeometry(),
      d = this.dirs,
      n = this.n;
    const rgb = new Float32Array(d.length),
      pos = new Float32Array(d.length);
    const radial = this.mode === 'polar';
    for (let i = 0; i < n; i++) {
      const a = this.values[i],
        r = radial ? a / this.max : 1;
      color(a).toArray(rgb, 3 * i);
      for (let k = 0; k < 3; k++) pos[3 * i + k] = d[3 * i + k] * r;
    }
    geometry.setIndex(new T.BufferAttribute(this.faces, 1));
    geometry.setAttribute('position', new T.BufferAttribute(pos, 3));
    geometry.setAttribute('color', new T.BufferAttribute(rgb, 3));
    const mat = new T.MeshBasicMaterial({
      vertexColors: true,
      side: T.DoubleSide,
      polygonOffset: true,
      polygonOffsetUnits: 1,
      polygonOffsetFactor: 1,
    });
    this.mesh = new T.Mesh(geometry, mat);
    this.scene.add(this.mesh);
    const add = (coords, color, opacity = 1) => {
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.Float32BufferAttribute(coords, 3));
      this.scene.add(
        new T.LineSegments(
          g,
          new T.LineBasicMaterial({ color, opacity, transparent: true, depthWrite: false }),
        ),
      );
    };
    // Marching triangles keeps the contours on the same linear mesh in both views.
    const lines = (levels, data, color, opacity) => {
      const pts = [],
        faces = this.faces;
      for (const level of levels) {
        for (let j = 0; j < faces.length; j += 3) {
          const i0 = faces[j],
            i1 = faces[j + 1],
            i2 = faces[j + 2],
            v0 = data[i0],
            v1 = data[i1],
            v2 = data[i2];
          if (Math.min(v0, v1, v2) > level || Math.max(v0, v1, v2) <= level) continue;
          for (let k = 0; k < 3; k++) {
            const a = faces[j + k],
              b = faces[j + ((k + 1) % 3)];
            if (data[a] > level === data[b] > level) continue;
            const f = (level - data[a]) / (data[b] - data[a]);
            for (let t = 0; t < 3; t++) pts.push((pos[3 * a + t] * (1 - f) + pos[3 * b + t] * f) * 1.001);
          }
        }
      }
      if (pts.length) add(pts, color, opacity);
    };
    const lat = Float32Array.from({ length: n }, (_, i) => d[i * 3 + 2]);
    lines([-0.866025, -0.5, 0.5, 0.866025], lat, 0xedfbff, 0.21);
    lines([0], lat, 0xf5ffff, 0.49);
    for (let j = 0; j < 6; j++) {
      const v = Float32Array.from(
        { length: n },
        (_, i) => d[i * 3] * Math.sin((j * Math.PI) / 6) + d[i * 3 + 1] * Math.cos((j * Math.PI) / 6),
      );
      lines([0], v, 0xe5ffff, j % 3 ? 0.2 : 0.42);
    }
    lines([0.25, 0.5, 1, 2, 4, 8], this.values, 0x092033, 0.53);
    const axes = [];
    for (const { p } of poles) axes.push(0, 0, 0, ...p.clone().multiplyScalar(1.12).toArray());
    add(axes, 0x96bccd, 0.73);
    if (radial) {
      const rings = [];
      for (const r of [0.25, 0.5, 0.75, 1]) {
        for (let i = 0; i < 96; i++)
          for (const j of [i, i + 1])
            rings.push(r * Math.cos((j * Math.PI) / 48), r * Math.sin((j * Math.PI) / 48), 0);
      }
      add(rings, 0x95b2c6, 0.21);
    }
  }
  drawMap() {
    if (!this.img) return;
    const d = dpr(),
      w = this.w,
      h = this.h;
    const c = this.map.getContext('2d');
    this.map.width = Math.floor(w * d);
    this.map.height = Math.floor(h * d);
    c.scale(d, d);
    const width = Math.min(w - (w < 500 ? 60 : 105), (h - 72) * 2),
      height = width / 2,
      l = (w - width) * 0.5 + 4,
      t = (h - height) * 0.5 - 6;
    this.area = [l, t, width, height];
    c.drawImage(this.img, l, t, width, height);
    c.textAlign = 'center';
    c.textBaseline = 'middle';
    c.font = '11px monospace';
    for (let i = 0; i <= 12; i++) {
      const x = l + (i * width) / 12;
      c.fillStyle = i % 3 ? '#edf8ff38' : '#eff9ff99';
      c.fillRect(x, t, 1, height);
      if (!(i % 3)) {
        c.fillStyle = '#bdcfdb';
        c.fillText(['后', '右', '前', '左', '后'][i / 3] + ' ' + (i - 6) * 30 + '°', x, t + height + 17);
      }
    }
    c.textAlign = 'right';
    for (let i = 0; i <= 6; i++) {
      const y = t + (i * height) / 6;
      c.fillStyle = i === 3 ? '#e4f7ff99' : '#e4f7ff45';
      c.fillRect(l, y, width, 1);
      if (!(i % 3)) {
        c.fillStyle = '#bdcfdb';
        c.fillText((3 - i) * 30 + '°', l - 5, y);
      }
    }
  }
  place(el, x, y, opacity = 1) {
    el.hidden = false;
    el.style.left = x + 'px';
    el.style.top = y + 'px';
    el.style.opacity = opacity;
  }
  project(p) {
    const u = p.clone().project(this.camera);
    return [((1 + u.x) * this.w) / 2, ((1 - u.y) * this.h) / 2];
  }
  aim(dir, a) {
    this.probe.fromArray(dir);
    this.a = a;
    this.mark();
  }
  mark() {
    if (!this.a || !this.w) return;
    const p = this.probe;
    if (this.mode === 'flat') {
      if (!this.area) return;
      const [l, t, w, h] = this.area;
      this.place(
        this.dot,
        l + w * (0.5 + Math.atan2(p.y, p.x) / (2 * Math.PI)),
        t + h * (0.5 - Math.asin(Math.min(1, Math.max(-1, p.z))) / Math.PI),
      );
    } else {
      const s = this.mode === 'polar' ? this.a / this.max : 1;
      const focus = p.clone().multiplyScalar(s);
      const facing = p.dot(this.camera.position) > 0;
      this.place(this.dot, ...this.project(focus), facing ? 1 : 0.31);
    }
  }
  render() {
    if (!this.w || !this.values) return;
    if (this.mode === 'flat') {
      this.axes.forEach((tag) => (tag.hidden = true));
      this.drawMap();
    } else {
      this.renderer.render(this.scene, this.camera);
      for (const [i, { p }] of poles.entries()) {
        const o = p.dot(this.camera.position) / this.camera.position.length();
        this.place(this.axes[i], ...this.project(p.clone().multiplyScalar(1.2)), o < 0 ? 0.55 : 1);
      }
    }
    this.mark();
  }
}
