import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { bind, transforms, handFrames } from './ms/model.js';

const v = (x = 0, y = 0, z = 0) => new T.Vector3(x, y, z);
const sim = (a, i = 0) => v(a[i + 1], a[i + 2], a[i]);
const norm = (x) => x.normalize();
export const colors = { main: '#71d9f1', sole: '#ffb76c', calf: '#ffa26f', kit: '#89dfa6', rcs: '#b9b4e9' };
export const binary = (s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));
const G = new T.CylinderGeometry(1, 0.14, 1, 20, 1, true).rotateX(Math.PI / 2).translate(0, 0, -0.5);
const base = new T.CylinderGeometry(1, 1, 0.22, 20).rotateX(Math.PI / 2);
const material = new T.MeshStandardMaterial({ color: 0x415461, roughness: 0.63, metalness: 0.64 });
const bore = new T.MeshStandardMaterial({ color: 0x142433, roughness: 0.8, metalness: 0.25 });
const edgeMaterial = new T.MeshStandardMaterial({ color: 0x9cb9cb, roughness: 0.34, metalness: 0.67 });
function heatMap() {
  const c = document.createElement('canvas');
  c.width = c.height = 128;
  const ctx = c.getContext('2d'),
    g = ctx.createRadialGradient(64, 64, 0, 64, 64, 64);
  for (const [r, a] of [
    [0, 1],
    [0.12, 0.92],
    [0.25, 0.44],
    [0.48, 0.18],
    [0.77, 0.04],
    [1, 0],
  ])
    g.addColorStop(r, 'rgba(255,255,255,' + a + ')');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, 128, 128);
  return new T.CanvasTexture(c);
}
const heat = heatMap();
function plume(color) {
  const m = new T.ShaderMaterial({
    uniforms: { ink: { value: new T.Color(color) } },
    transparent: true,
    depthWrite: false,
    side: T.DoubleSide,
    forceSinglePass: true,
    blending: T.AdditiveBlending,
    vertexShader:
      'varying vec2 vUV;varying float side;void main(){vUV=uv;vec3 n=normalize(normalMatrix*normal);side=abs(n.z);gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}',
    fragmentShader:
      'varying vec2 vUV;varying float side;uniform vec3 ink;void main(){float t=vUV.y;float a=pow(t,1.3)*(.3+.7*side);vec3 c=mix(ink,vec3(1.),.6*pow(t,3.));gl_FragColor=vec4(c,a);}',
  });
  return new T.Mesh(G, m);
}
class Jet {
  constructor(group, point, physical, surveyed = false) {
    this.group = group;
    const m = group === 'main',
      u = group === 'rcs';
    this.radius = m ? 0.52 : u ? 0.092 : group === 'calf' ? 0.235 : 0.205;
    this.extent = m ? 9.8 : u ? 1.8 : 5.4;
    this.point = point;
    this.neutral = point.quaternion.clone();
    this.holder = new T.Group();
    point.add(this.holder);
    if (physical || (!surveyed && !['main', 'calf'].includes(group))) {
      const ring = new T.Mesh(base, material);
      ring.scale.setScalar(this.radius * 1.09);
      this.holder.add(ring);
      const pad = new T.Mesh(base, bore);
      pad.scale.set(this.radius * 0.87, this.radius * 0.87, 0.04);
      pad.position.z = -0.125 * this.radius;
      this.holder.add(pad);
    }
    this.beam = new T.Group();
    this.holder.add(this.beam);
    if (!u && !surveyed) {
      this.length = m ? 0.34 : 0.13;
      this.tip = new T.Group();
      const r = 0.82 * this.radius;
      const bell = new T.Mesh(
        new T.CylinderGeometry(0.72 * r, r, this.length, 32, 1, true).rotateX(Math.PI / 2),
        material,
      );
      bell.position.z = -this.length * 0.5;
      const edge = new T.Mesh(new T.TorusGeometry(r, 0.065 * r, 8, 32), edgeMaterial);
      edge.position.z = -this.length;
      const aperture = new T.Mesh(new T.CircleGeometry(r * 0.97, 32).rotateX(Math.PI), bore);
      aperture.position.z = -this.length + 0.006;
      this.tip.add(bell, edge, aperture);
      this.holder.add(this.tip);
    }
    this.outer = plume(colors[group]);
    this.inner = plume('#fff6d9');
    this.glow = new T.Sprite(
      new T.SpriteMaterial({
        map: heat,
        color: colors[group],
        blending: T.AdditiveBlending,
        transparent: true,
        opacity: 0.92,
        depthWrite: false,
      }),
    );
    this.beam.add(this.outer, this.inner, this.glow);
  }
  steer(frame, g, k, start) {
    if (!this.tip) return;
    this.tip.visible = k >= 0;
    this.beam.position.z = k >= 0 ? -this.length : 0;
    this.point.quaternion.copy(this.neutral);
    if (k >= 0) {
      const nominal = norm(sim(g.nominal_axes[k]));
      const actual = norm(sim(frame, start + 3 * k));
      const delta = new T.Quaternion().setFromUnitVectors(nominal, actual);
      this.point.quaternion.premultiply(delta);
    }
  }
  set(f, cap, enabled) {
    this.holder.visible = cap > 0;
    this.beam.visible = enabled && f > 0.25 && cap > 0;
    if (!this.beam.visible) return;
    const a = Math.sqrt(Math.min(1, f / cap));
    const r = this.radius * (0.65 + 0.35 * a),
      l = this.extent * (0.12 + 0.88 * a);
    this.outer.scale.set(r, r, l);
    this.inner.scale.set(0.47 * r, 0.47 * r, 0.62 * l);
    this.glow.position.z = -r * 0.65;
    this.glow.scale.setScalar((5.2 + 4.7 * a) * r);
    this.glow.material.opacity = 0.33 + 0.61 * a;
  }
}
function mechanical(plant, framesOnly = false) {
  const root = new T.Group(),
    tree = { hull: new T.Group() };
  tree.hull.name = 'hull';
  root.add(tree.hull);
  const hingeM = new T.MeshStandardMaterial({ color: 0x79e7f2, roughness: 0.35, metalness: 0.1 });
  const bearing = new T.SphereGeometry(0.24, 14, 10);
  for (const j of plant.joints) {
    const group = (tree[j.link] = new T.Group());
    group.name = j.link;
    group.position.copy(sim(j.origin));
    tree[j.parent].add(group);
    if (!framesOnly && !j.link.includes('bearing')) group.add(new T.Mesh(bearing, hingeM));
  }
  for (const [k, link] of Object.entries(framesOnly ? {} : plant.links)) {
    for (const b of link.boxes) {
      const box = new T.BoxGeometry(...sim(b.size).toArray());
      const face = new T.Mesh(
        box,
        new T.MeshStandardMaterial({
          color: k === 'hull' ? 0x536d7a : k.includes('_l') ? 0x64848b : 0x708091,
          flatShading: true,
          roughness: 0.64,
          metalness: 0.25,
          transparent: true,
          opacity: 0.68,
        }),
      );
      face.position.copy(sim(b.center));
      tree[k].add(face);
      face.add(
        new T.LineSegments(
          new T.EdgesGeometry(box),
          new T.LineBasicMaterial({ color: 0xa6c5ce, transparent: true, opacity: 0.72 }),
        ),
      );
    }
  }
  for (const j of plant.ports) {
    const n = new T.Group();
    n.name = 'jet_' + j.name;
    n.position.copy(sim(j.pos));
    if (framesOnly) {
      const mark = plant.registration.find((m) => m.name === j.name);
      n.position.addScaledVector(sim(j.axis), mark.exit_extension_m || 0);
    }
    n.quaternion.setFromUnitVectors(v(0, 0, 1), norm(sim(j.axis)));
    tree[j.link].add(n);
  }
  return root;
}
class Rig {
  constructor(object, data, phy) {
    this.obj = object;
    this.hull = object.getObjectByName('hull');
    this.bones = data.joints.map((p, i) => [
      object.getObjectByName(p.link),
      sim(p.axis),
      phy ? 0 : data.rig_offset_rad[i],
      phy ? null : data.inward_soft_limit_rad?.[p.name],
    ]);
    this.jets = data.ports.map(
      (p) => new Jet(p.group, object.getObjectByName('jet_' + p.name), phy, !!data.installation),
    );
    this.obj.traverse((o) => {
      if (o.isSkinnedMesh) o.frustumCulled = false;
      if (o.material?.isMeshStandardMaterial) o.material.envMapIntensity = data.key === 'rx78' ? 0.2 : 0.48;
      if (o.material?.name === 'GUNDAM') o.material.emissiveIntensity = 2;
    });
  }
  draw(frame, caps, plumes, gimbal) {
    this.hull.position.copy(sim(frame));
    this.hull.quaternion.set(frame[5], frame[6], frame[4], frame[3]).normalize();
    this.bones.forEach(([bone, axis, extra, limit], i) => {
      let a = frame[i + 7] + extra;
      if (limit && (a - limit[0]) * limit[1] < 0)
        a = limit[0] + limit[1] * Math.tanh((a - limit[0]) / limit[1]);
      bone.quaternion.setFromAxisAngle(axis, a);
    });
    for (let i = 0; i < this.jets.length; i++) {
      this.jets[i].steer(frame, gimbal, gimbal?.ids.indexOf(i) ?? -1, 42 + caps.length);
      this.jets[i].set(frame[42 + i], caps[i], plumes);
    }
  }
}

async function surveyedRig(data) {
  // X forward, Y left, Z up. The two-craft replay displays YZX.
  const { plant, appearance } = data;
  const skin = await bind(plant.key, appearance, { read: async () => binary(data.bin).buffer });
  const body = new T.Group();
  body.matrixAutoUpdate = false;
  body.matrix.makeBasis(v(0, 0, 1), v(1, 0, 0), v(0, 1, 0));
  const rig = new Rig(mechanical(plant, true), { ...plant, rig_offset_rad: plant.joints.map(() => 0) }, false);
  rig.hull.add(body);
  body.add(skin.group);
  const draw = rig.draw.bind(rig);
  rig.draw = (frame, caps, plumes, gimbal) => {
    if (gimbal) throw Error('该双机试验只记录测绘固定轴');
    draw(frame, caps, plumes);
    body.updateWorldMatrix(true, true);
    const pose = transforms(appearance, frame.slice(7, 7 + plant.joints.length));
    skin.rebind(pose, 0, handFrames(appearance, pose, 'mounted'));
  };
  return rig;
}

function background(scene) {
  const sphere = new T.SphereGeometry(700, 32, 18);
  scene.add(
    new T.Mesh(
      sphere,
      new T.ShaderMaterial({
        side: T.BackSide,
        depthWrite: false,
        vertexShader:
          'varying vec3 horizon;void main(){horizon=position;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}',
        fragmentShader:
          'varying vec3 horizon;void main(){vec3 n=normalize(horizon);float t=exp(-9.*(n.y+.19)*(n.y+.19));float g=max(0.,dot(n,normalize(vec3(.3,.25,-.75))));gl_FragColor=vec4(vec3(.018,.034,.052)+vec3(.05,.085,.114)*t+vec3(.04,.05,.05)*g,1.);}',
      }),
    ),
  );
  let s = 1864;
  const rand = () => (s = (Math.imul(1664525, s) + 1013904223) >>> 0) / 4294967296;
  for (const [size, num, opacity] of [
    [0.83, 16200, 0.44],
    [1.38, 5200, 0.74],
    [2.16, 770, 0.93],
  ]) {
    const a = [],
      colors = [];
    for (let i = 0; i < num; i++) {
      const p = rand() * 2 * Math.PI,
        h = rand() * 2 - 1,
        l = Math.sqrt(1 - h * h),
        r = 410 + rand() * 140;
      a.push(r * l * Math.cos(p), r * h, r * l * Math.sin(p));
      const c = new T.Color().setHSL(0.56 + 0.13 * rand(), 0.18 + 0.48 * rand(), 0.57 + 0.42 * rand());
      colors.push(...c.toArray());
    }
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(a, 3));
    g.setAttribute('color', new T.Float32BufferAttribute(colors, 3));
    scene.add(
      new T.Points(
        g,
        new T.PointsMaterial({
          size,
          opacity,
          transparent: true,
          vertexColors: true,
          sizeAttenuation: false,
          depthWrite: false,
        }),
      ),
    );
  }
  const floor = new T.Mesh(
    new T.PlaneGeometry(800, 800),
    new T.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      side: T.DoubleSide,
      vertexShader:
        'varying vec3 wp;void main(){wp=(modelMatrix*vec4(position,1.)).xyz;gl_Position=projectionMatrix*viewMatrix*vec4(wp,1.);}',
      fragmentShader:
        'varying vec3 wp;void main(){vec2 p=wp.xz*.1;vec2 f=abs(fract(p-.5)-.5)/max(fwidth(p),vec2(.0002));float dist=length(wp-cameraPosition);float v=1.-smoothstep(.1,1.,min(f.x,f.y));float dot0=1.-smoothstep(.7,1.7,length(f));gl_FragColor=vec4(.46,.67,.76,(.22*v+.62*dot0)*exp(-dist*.013));}',
    }),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.y = -13;
  const sky = scene.children.slice();
  scene.add(floor);
  return { sky, floor };
}
function arcPoints(samples) {
  // Resample by distance so tube progress tracks arc length and dense stops
  // cannot create degenerate triangles.
  const result = [];
  let prev = -1;
  for (const a of samples)
    if (a[39] - prev > 0.16) {
      result.push(sim(a, 27));
      prev = a[39];
    }
  result.push(sim(samples[samples.length - 1], 27));
  return result;
}
function track(samples, meta) {
  const group = new T.Group(),
    pts = arcPoints(samples);
  const point = sim(samples[0], 27);
  let tube = null;
  const box = new T.Box3().setFromPoints(pts);
  if (meta.distance_m > 1 && pts.length > 3) {
    const curve = new T.CatmullRomCurve3(pts);
    const geom = new T.TubeGeometry(curve, 512, 0.063, 8, false);
    tube = new T.Mesh(
      geom,
      new T.MeshBasicMaterial({ color: 0xe7bd78, transparent: true, opacity: 0.91, depthWrite: false }),
    );
    group.add(tube);
    const future = new T.BufferGeometry().setFromPoints(curve.getSpacedPoints(512));
    const trail = new T.Line(
      future,
      new T.LineDashedMaterial({
        color: 0x9baeb7,
        dashSize: 0.64,
        gapSize: 0.32,
        transparent: true,
        opacity: 0.82,
      }),
    );
    trail.computeLineDistances();
    group.add(trail);
    for (const g of meta.gates) {
      const end = g.m < 0.01 || g.m > meta.distance_m - 0.01;
      const dot = new T.Mesh(
        new T.SphereGeometry(end ? 0.3 : 0.16, 12, 10),
        new T.MeshBasicMaterial({ color: end ? 0xdde7eb : 0xc3d9dc }),
      );
      dot.position.copy(sim(g.com));
      dot.userData.marker = true;
      group.add(dot);
    }
  }
  return { group, tube, center: box.getCenter(v()), span: box.getSize(v()).length(), point };
}
function teardown(o) {
  o.traverse((c) => {
    c.geometry?.dispose();
    c.material?.dispose();
  });
  o.removeFromParent();
}

// Inspection is drawn in the nozzle mount frame. The guide is on the
// exhaust side, so the reaction force has the opposite sign.
class PortGuide extends T.Group {
  constructor() {
    super();
    const line = new T.BufferGeometry().setFromPoints([v(), v(0, 0, -1)]);
    const opt = { transparent: true, depthTest: false, depthWrite: false };
    this.axis = new T.Line(
      line,
      new T.LineDashedMaterial({ ...opt, color: 0xe1eff3, dashSize: 0.05, gapSize: 0.03, opacity: 0.94 }),
    );
    this.axis.computeLineDistances();
    const rim = Array.from({ length: 72 }, (_, i) =>
      v(Math.cos((i * Math.PI) / 36), Math.sin((i * Math.PI) / 36), -1),
    );
    this.ring = new T.LineLoop(
      new T.BufferGeometry().setFromPoints(rim),
      new T.LineBasicMaterial({ ...opt, color: 0xffb970, opacity: 0.95 }),
    );
    this.actual = new T.Line(line, new T.LineBasicMaterial({ ...opt, color: 0x75edff, opacity: 0.95 }));
    this.dot = new T.Mesh(
      new T.SphereGeometry(1, 18, 12),
      new T.MeshBasicMaterial({ ...opt, color: 0xffb65b }),
    );
    this.end = new T.Mesh(
      new T.SphereGeometry(1, 18, 12),
      new T.MeshBasicMaterial({ ...opt, color: 0x082333 }),
    );
    this.add(this.axis, this.ring, this.actual, this.end, this.dot);
    this.children.forEach((o, i) => (o.renderOrder = 18 + i));
    this.visible = false;
  }
  pose(jet, degrees) {
    this.visible = true;
    const len = jet.group === 'main' ? 3.25 : 1.6;
    jet.point.getWorldPosition(this.position);
    this.quaternion.copy(jet.point.parent.getWorldQuaternion(new T.Quaternion())).multiply(jet.neutral);
    this.scale.setScalar(len);
    const radius = Math.tan(T.MathUtils.degToRad(degrees));
    this.ring.scale.set(radius, radius, 1);
    this.ring.visible = degrees > 0;
    const q = jet.neutral.clone().invert().multiply(jet.point.quaternion);
    const axis = v(0, 0, -1).applyQuaternion(q);
    this.actual.quaternion.copy(q);
    this.actual.scale.z = 1 / -axis.z;
    this.dot.position.copy(axis).multiplyScalar(this.actual.scale.z);
    this.end.position.copy(this.dot.position);
    this.dot.scale.setScalar(0.024);
    this.end.scale.setScalar(0.034);
    return T.MathUtils.radToDeg(Math.acos(Math.min(1, -axis.z)));
  }
}

export class Stage {
  constructor(container, models) {
    this.el = container;
    this.models = models;
    this.rigs = {};
    this.portIndex = 0;
    this.mode = 'follow';
    this.look = 'paint';
    this.plumes = true;
    this.vectors = false;
    const renderer = (this.renderer = new T.WebGLRenderer({
      antialias: true,
      preserveDrawingBuffer: true,
      alpha: false,
      powerPreference: 'high-performance',
    }));
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    container.appendChild(renderer.domElement);
    const scene = (this.scene = new T.Scene());
    this.camera = new T.PerspectiveCamera(37, 1, 0.1, 1000);
    renderer.toneMapping = T.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.02;
    this.environment = background(scene);
    this.guide = new PortGuide();
    scene.add(this.guide);
    const room = new RoomEnvironment(),
      gen = new T.PMREMGenerator(renderer);
    this.env = gen.fromScene(room, 0.05);
    scene.environment = this.env.texture;
    room.dispose();
    gen.dispose();
    const light = (color, intensity, x, y, z) => {
      const a = new T.DirectionalLight(color, intensity);
      a.position.set(x, y, z);
      scene.add(a);
    };
    scene.add(new T.HemisphereLight(0xe5f1ff, 0x8295bc, 0.88));
    light(0xfff1d8, 2.25, 4, 5, 3);
    light(0x92cbff, 2.25, -4, 2, -5);
    light(0xd7d8ff, 0.48, 1, -3, 3);
    this.vel = new T.ArrowHelper(v(0, 1, 0), v(), 5, 0xffb76c);
    this.force = new T.ArrowHelper(v(0, 1, 0), v(), 5, 0x6ddfee);
    this.marker = new T.Sprite(
      new T.SpriteMaterial({ map: heat, color: 0xffcb80, depthTest: false, transparent: true }),
    );
    this.marker.scale.setScalar(1.5);
    for (const arrow of [this.vel, this.force]) {
      arrow.traverse((o) => {
        if (o.material) {
          o.material.depthTest = false;
          o.material.transparent = true;
          o.renderOrder = 8;
        }
      });
      scene.add(arrow);
    }
    scene.add(this.marker);
    this.home();
    this.bind();
  }
  async load(key) {
    if (!this.rigs[key]) {
      const data = this.models[key];
      this.rigs[key] = (async () => {
        const paint = data.plant.installation
          ? await surveyedRig(data)
          : new Rig((await new GLTFLoader().parseAsync(binary(data.bin).buffer, '')).scene, data.appearance, false);
        const m = {
          paint,
          blocks: new Rig(mechanical(data.plant), data.plant, true),
        };
        for (const shape of Object.values(m)) {
          shape.obj.visible = false;
          this.scene.add(shape.obj);
        }
        return m;
      })();
    }
    return this.rigs[key];
  }
  use(rig, meta, samples) {
    if (this.rig) for (const shape of Object.values(this.rig)) shape.obj.visible = false;
    if (this.track) teardown(this.track.group);
    this.rig = rig;
    this.meta = meta;
    this.track = track(samples, meta);
    this.scene.add(this.track.group);
    this.home();
  }
  home() {
    const rear = this.mode === 'rear',
      wide = this.mode === 'wide';
    this.az = rear ? Math.PI - 0.86 : wide ? -1.06 : 0.89;
    this.alt = rear ? -0.22 : wide ? 0.49 : 0.16;
    if (this.mode === 'port') {
      const id = this.meta?.ports[this.portIndex] || 'main_l';
      this.az =
        (id.endsWith('_l') ? 1 : -1) * (id.startsWith('sole') || id.startsWith('kit') ? 1.34 : 2.27);
      this.alt = id.startsWith('main') ? -0.42 : id.startsWith('calf') ? -0.26 : -0.65;
      if (id.startsWith('calf'))
        this.az = (id.endsWith('_l') ? 1 : -1) * (id.startsWith('calf1') ? 3.48 : 2.36);
    }
    this.zoom = 1;
    this.dirty = true;
  }
  bind() {
    const el = this.renderer.domElement,
      pts = new Map();
    const span = () => {
      const [a, b] = pts.values();
      return Math.hypot(a.x - b.x, a.y - b.y);
    };
    el.addEventListener('pointerdown', (e) => {
      el.setPointerCapture(e.pointerId);
      pts.set(e.pointerId, e);
    });
    el.addEventListener('pointermove', (e) => {
      const p = pts.get(e.pointerId);
      if (!p) return;
      if (pts.size === 1) {
        this.az -= (e.x - p.x) * 0.006;
        this.alt = T.MathUtils.clamp(this.alt + (e.y - p.y) * 0.006, -1.54, 1.54);
        pts.set(e.pointerId, e);
      } else {
        const d = span();
        pts.set(e.pointerId, e);
        this.zoom = T.MathUtils.clamp((this.zoom * d) / Math.max(2, span()), 0.21, 4);
      }
      this.dirty = true;
    });
    for (const evt of ['pointercancel', 'pointerup', 'lostpointercapture'])
      el.addEventListener(evt, (e) => pts.delete(e.pointerId));
    el.addEventListener(
      'wheel',
      (e) => {
        e.preventDefault();
        this.zoom = T.MathUtils.clamp(this.zoom * Math.exp(e.deltaY * 0.001), 0.21, 4);
        this.dirty = true;
      },
      { passive: false },
    );
    el.addEventListener('dblclick', () => this.home());
  }
  resize() {
    const w = this.el.clientWidth,
      h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }
  render(a) {
    const meta = this.meta,
      rig = this.rig[this.look];
    this.rig.paint.obj.visible = this.look === 'paint';
    this.rig.blocks.obj.visible = this.look === 'blocks';
    rig.draw(a, meta.caps, this.plumes, meta.gimbal);
    const x = sim(a, 27);
    const drawVector = (arrow, vec, mag) => {
      arrow.visible = this.vectors && vec.length() > 1e-6;
      if (!arrow.visible) return;
      arrow.position.copy(x);
      arrow.setLength(4 + Math.min(12, vec.length() * mag), 0.97, 0.48);
      arrow.setDirection(norm(vec));
    };
    drawVector(this.vel, sim(a, 30), 1.8);
    drawVector(this.force, sim(a, 36), 0.000058);
    this.marker.visible = this.vectors || this.mode === 'wide';
    this.marker.position.copy(x);
    const tr = this.track;
    if (tr.tube)
      tr.tube.geometry.setDrawRange(0, Math.min(512, Math.ceil((a[39] / meta.distance_m) * 512)) * 48);
    const cam = this.camera,
      sz = meta.key === 'zaku' && this.look === 'paint' ? 30.6 : 24.55;
    const inspect = this.mode === 'port';
    const orbit = this.mode === 'rear' || this.mode === 'body' || inspect,
      wide = this.mode === 'wide';
    const focus = wide
      ? tr.center.clone()
      : rig.hull.position
          .clone()
          .add(v(0, meta.key === 'zaku' ? 0 : -1.2, 0).applyQuaternion(rig.hull.quaternion));
    let extent = wide ? Math.max(sz, (tr.span + 18) / Math.min(1.5, cam.aspect)) : sz;
    this.guide.visible = inspect;
    if (inspect) {
      const jet = rig.jets[this.portIndex];
      const g = meta.gimbal;
      this.portLimit = g?.ids.includes(this.portIndex)
        ? jet.group === 'main'
          ? g.limits.main_deg
          : g.limits.leg_deg
        : 0;
      this.portAngle = this.guide.pose(jet, this.portLimit);
      focus
        .copy(this.guide.position)
        .add(v(0, 0, -this.guide.scale.x * 0.56).applyQuaternion(this.guide.quaternion));
      extent = jet.group === 'main' ? 7.6 : 4.25;
    }
    const distance =
      ((this.zoom * extent * 0.5) / Math.tan((cam.fov * Math.PI) / 360)) *
      Math.max(1, (wide ? 0.75 : 0.87) / cam.aspect);
    const dir = v().setFromSphericalCoords(distance, Math.PI / 2 - this.alt, this.az);
    cam.up.set(0, 1, 0);
    if (orbit) {
      const basis = inspect
        ? rig.jets[this.portIndex].point.parent.getWorldQuaternion(new T.Quaternion())
        : rig.hull.quaternion;
      dir.applyQuaternion(basis);
      cam.up.applyQuaternion(basis);
    }
    cam.position.copy(focus).add(dir);
    cam.lookAt(focus);
    for (const mesh of tr.group.children)
      if (mesh.userData.marker) {
        const distance = cam.position.distanceTo(mesh.position);
        mesh.scale.setScalar(Math.min(1, distance / 60));
        mesh.visible = wide || distance > cam.position.distanceTo(focus) * 0.97;
      }
    this.renderer.toneMappingExposure = meta.key === 'rx78' && this.look === 'paint' ? 0.54 : 0.95;
    this.renderer.render(this.scene, cam);
    this.dirty = false;
  }
}
