import * as T from 'three';
import { Stage } from './stage.js';

const v = (...x) => new T.Vector3(...x);
const toScene = (f, i) => v(f[i + 1], f[i + 2], f[i]);
const color = [0x78e4ef, 0xffb16c];

function vector(scene, arrow, pos, d, len, enabled) {
  arrow.visible = enabled && d.lengthSq() > 1e-9;
  if (!arrow.visible) return;
  arrow.position.copy(pos);
  arrow.setDirection(d.normalize());
  arrow.setLength(len, Math.min(0.95, len * 0.36), Math.min(0.54, len * 0.2));
}
function floor() {
  const obj = new T.Group();
  const pad = new T.Mesh(
    new T.PlaneGeometry(360, 360),
    new T.ShaderMaterial({
      side: T.DoubleSide,
      vertexShader:
        'varying vec3 wp;void main(){wp=(modelMatrix*vec4(position,1.)).xyz;gl_Position=projectionMatrix*viewMatrix*vec4(wp,1.);}',
      fragmentShader: `varying vec3 wp;
    float grid(vec2 p){
       vec2 w=max(fwidth(p),vec2(.0001)),s=abs(fract(p+.5)-.5)/w;
       return (1.-smoothstep(.18,1.,min(s.x,s.y)))*(1.-smoothstep(.28,.57,max(w.x,w.y)));
    }
    void main(){vec2 p=wp.xz;float r=length(p);
       float line=.12*grid(p)+.34*grid(p*.2);
       float fall=exp(-.011*r);float glow=exp(-r*r*.01);
       float mark=1.-smoothstep(.02,.06,abs(r-6.));
       vec3 base=mix(vec3(.079,.124,.154),vec3(.155,.212,.255),fall);
       base+=fall*line*vec3(.24,.32,.36)+mark*vec3(.08,.18,.20);
       gl_FragColor=vec4(base*(1.-.32*glow),1.);
    }`,
    }),
  );
  pad.rotation.x = -Math.PI / 2;
  pad.position.y = -0.002;
  obj.add(pad);
  const load = color.map((c) => {
    const ring = new T.Mesh(
      new T.RingGeometry(0.78, 1, 48),
      new T.MeshBasicMaterial({ color: c, transparent: true, depthWrite: false, side: T.DoubleSide }),
    );
    ring.rotation.x = -Math.PI / 2;
    obj.add(ring);
    const arrow = new T.ArrowHelper(v(0, 1, 0), v(), 4, c);
    arrow.traverse((o) => {
      if (o.material) {
        o.material.depthTest = false;
        o.material.transparent = true;
        o.renderOrder = 10;
      }
    });
    obj.add(arrow);
    return { ring, arrow };
  });
  const point = new T.Mesh(
    new T.SphereGeometry(0.185, 15, 10),
    new T.MeshBasicMaterial({ color: 0xffcf82, depthTest: false, transparent: true }),
  );
  point.renderOrder = 11;
  obj.add(point);
  return { obj, load, point };
}
function line(points, material) {
  const result = new T.Line(new T.BufferGeometry().setFromPoints(points), material);
  result.computeLineDistances();
  return result;
}
export async function openStage(element, bundle) {
  const stage = new Stage(element, bundle.rigs);
  const rigs = Object.fromEntries(
    await Promise.all(Object.keys(bundle.rigs).map(async (k) => [k, await stage.load(k)])),
  );
  let rig, caps, B;
  stage.camera.far = 10000;
  stage.camera.near = 0.15;
  const base = floor();
  stage.scene.add(base.obj);
  const trail = new T.Group();
  let path, ball, frames, meta, ground, center, extent;
  stage.scene.add(trail);
  stage.vectors = true;
  stage.resize();
  stage.home = () => {
    const a =
      stage.mode === 'wide'
        ? ground
          ? [0.07, 0.4]
          : [1.39, 0.44]
        : stage.mode === 'body'
          ? [2.55, -0.25]
          : ground
            ? [0.47, 0.13]
            : [1.18, 0.15];
    [stage.az, stage.alt] = a;
    stage.zoom = 1;
    stage.dirty = true;
  };
  function activate(c) {
    meta = c.meta;
    if (rig) for (const shape of Object.values(rig)) shape.obj.visible = false;
    rig = rigs[meta.key === 'zaku' ? 'zaku' : 'rx78'];
    caps = meta.caps || bundle.caps;
    B = 42 + caps.length;
    ground = c.group === 'surface';
    base.obj.visible = ground;
    stage.environment.floor.visible = !ground;
  }
  function reset(c, rows) {
    frames = rows;
    activate(c);
    trail.children.forEach((o) => {
      o.geometry.dispose();
      o.material.dispose();
    });
    trail.clear();
    const points = rows.map((x) => toScene(x, 27));
    const box = new T.Box3().setFromPoints(points);
    center = box.getCenter(v());
    extent = box.getSize(v()).length();
    path = line(
      points,
      new T.LineBasicMaterial({ color: 0xf6bc7d, transparent: true, opacity: 0.94, depthWrite: false }),
    );
    if (!ground) {
      trail.add(
        line(
          points,
          new T.LineDashedMaterial({
            color: 0xa3bccb,
            transparent: true,
            opacity: 0.62,
            depthWrite: false,
            dashSize: 1,
            gapSize: 0.72,
          }),
        ),
      );
      for (const s of [0, ...meta.stages.map((p) => p.t_s)]) {
        const o = new T.Mesh(
          new T.OctahedronGeometry(0.19),
          new T.MeshBasicMaterial({ color: 0xa6ccda }),
        );
        o.position.copy(points[Math.round(s / c.step)]);
        trail.add(o);
      }
    }
    trail.add(path);
    ball = new T.Mesh(
      new T.SphereGeometry(0.22, 15, 11),
      new T.MeshBasicMaterial({ color: 0xffc281, depthTest: false, transparent: true }),
    );
    ball.renderOrder = 10;
    trail.add(ball);
    stage.home();
  }
  function draw(f, i, independent = false) {
    const { camera: cam, mode, look, scene } = stage;
    const wide = mode === 'wide',
      body = mode === 'body';
    const paint = look === 'paint';
    rig.paint.obj.visible = paint;
    rig.blocks.obj.visible = !paint;
    const shape = rig[look];
    shape.draw(f, caps, stage.plumes, meta.gimbal);
    // Keep all force arrows and telemetry on the analytical frame.
    // Only the skin is registered to the planted feet near the floor.
    if (ground && paint) shape.hull.position.add(toScene(f, f.length - 4));
    const com = toScene(f, 27),
      force = toScene(f, 36),
      vel = toScene(f, 30);
    const orbit = shape.hull.position.clone().add(v(0, -0.84, 0).applyQuaternion(shape.hull.quaternion));
    const target = ground ? v(0, 8.64, 0) : wide ? center : orbit;
    const size = ground
      ? wide
        ? 34
        : 24.1
      : wide
        ? Math.max(26, (extent + 19) / Math.min(1.52, cam.aspect))
        : 26;
    const view = stage.zoom * size * Math.max(1, (wide ? 0.66 : 0.9) / cam.aspect);
    const arm = (view * 0.5) / Math.tan((cam.fov * Math.PI) / 360);
    const aim = v().setFromSphericalCoords(arm, Math.PI / 2 - stage.alt, stage.az);
    cam.up.set(0, 1, 0);
    if (body) {
      aim.applyQuaternion(shape.hull.quaternion);
      cam.up.applyQuaternion(shape.hull.quaternion);
    }
    cam.position.copy(target).add(aim);
    if (ground) cam.position.y = Math.max(0.25, cam.position.y);
    cam.lookAt(target);
    stage.environment.sky.forEach((o) => o.position.copy(cam.position));
    stage.environment.floor.position.set(
      Math.round(com.x * 0.1) * 10,
      -13,
      Math.round(com.z * 0.1) * 10,
    );
    path.geometry.setDrawRange(0, i + 1);
    trail.visible = !independent && (ground ? stage.vectors : stage.plumes || wide);
    if (!ground)
      trail.children.forEach((m, j) => {
        if (j && m !== path && m !== ball) m.scale.setScalar(Math.max(1, view / 91));
      });
    ball.position.copy(com);
    ball.scale.setScalar(Math.max(1, view / 54));
    ball.visible = wide || stage.vectors;
    stage.marker.visible = false;
    vector(
      scene,
      stage.vel,
      com,
      vel,
      Math.min(11, 2.4 + vel.length() * (ground ? 1.9 : 0.19)),
      stage.vectors && !wide,
    );
    vector(
      scene,
      stage.force,
      com,
      force,
      Math.min(11, 2.4 + force.length() * 0.000016),
      !ground && stage.vectors && !wide,
    );
    if (ground) {
      for (let k = 0; k < 2; k++) {
        const { ring, arrow } = base.load[k],
          p = toScene(f, B + 5 + k * 3),
          a = f[B + k] / 60000 / meta.settings.g;
        p.y = 0.021;
        ring.position.copy(p);
        ring.material.opacity = Math.min(1, 0.12 + a * 0.88);
        ring.scale.setScalar(0.93 + 0.32 * Math.sqrt(a));
        vector(scene, arrow, p, v(0, 1, 0), Math.min(10, 1 + 4 * a), stage.vectors && a > 0.001);
      }
      base.point.position.copy(toScene(f, B + 2));
      base.point.position.y = 0.11;
      base.point.visible = stage.vectors && f[B] + f[B + 1] > 0.01 * 60000 * meta.settings.g;
    }
    stage.renderer.toneMappingExposure = paint ? 0.54 : 0.95;
    stage.renderer.render(scene, cam);
    stage.dirty = false;
  }
  return { stage, reset, draw, activate };
}
