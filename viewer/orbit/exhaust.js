// Draw the measured aperture in its moving flange plane. The third basis
// column follows the negative of the actual reaction axis, also for a vane.
import * as T from 'three'

const V = (...a) => new T.Vector3(...a)
function stream(rect) {
  const g = new T.BufferGeometry(),
    p = [],
    faces = []
  const n = 32,
    rings = 28
  for (let j = 0; j <= rings; j++) {
    for (let i = 0; i < n; i++) {
      const a = (2 * Math.PI * i) / n
      const x = Math.cos(a),
        y = Math.sin(a)
      const size = rect ? Math.max(Math.abs(x), Math.abs(y)) : 1
      p.push(x / size, y / size, j / rings)
      if (j === rings) continue
      const a0 = j * n + i,
        a1 = j * n + ((i + 1) % n)
      faces.push(a0, a1, a1 + n, a0, a1 + n, a0 + n)
    }
  }
  g.setAttribute('position', new T.Float32BufferAttribute(p, 3))
  g.setIndex(faces)
  return g
}

function coating(i, halo) {
  return new T.ShaderMaterial({
    uniforms: {
      offset: { value: i * 2.37 },
      time: { value: 0 },
      power: { value: 0 },
      outer: { value: halo ? 1 : 0 },
    },
    vertexShader: `
    varying float axial;
    varying vec3 uvw;
    uniform float offset,time,power,outer;
    void main(){
      float h=position.z;
      axial=h;
      uvw=position;
      float cell=0.05*sin(31.0*h-2.*time+offset)*exp(-h*3.);
      float body=(1.+cell)*(1.-0.88*pow(h,1.42))+.05*sin(10.*h+1.);
      float falloff= mix(0.78,1.08+0.3*h,outer)*body;
      vec3 p=vec3(position.xy*falloff,h*mix(0.78,1.,outer));
      gl_Position=projectionMatrix*modelViewMatrix*vec4(p,1.);
    }`,
    fragmentShader: `
    varying float axial;
    varying vec3 uvw;
    uniform float time,offset,power,outer;
    void main(){
      float t=axial;
      float cell=0.86+0.14*sin(31.*t-2.*time+offset);
      float glow=0.93+0.07*sin(18.*time+offset+dot(uvw.xy,vec2(2.,4.)));
      float fade=pow(1.-t,1.8)*glow;
      vec3 core=mix(vec3(1.,1.,1.),vec3(.08,.55,1.),smoothstep(.02,.56,t));
      vec3 color=mix(core,vec3(.12,.49,1.),outer);
      float opacity=mix(1.24*cell,.37,outer)*fade*power;
      gl_FragColor=vec4(color,opacity);
    }`,
    transparent: true,
    side: T.DoubleSide,
    depthWrite: false,
    blending: T.AdditiveBlending,
    toneMapped: false,
  })
}

export function exhaust(src) {
  const group = new T.Group()
  group.name = 'measured-exhaust'
  const geom = [stream(false), stream(true)]
  const jets = src.ports.map((p, i) => {
    const obj = new T.Group()
    obj.name = p.name
    obj.matrixAutoUpdate = false
    for (const halo of [false, true]) {
      const m = new T.Mesh(geom[Number(!!p.half)], coating(i, halo))
      m.frustumCulled = false
      obj.add(m)
    }
    group.add(obj)
    return obj
  })
  const x = V(),
    y = V(),
    z = V()
  return {
    group,
    jets,
    draw(pilot) {
      for (const [i, obj] of jets.entries()) {
        const p = pilot.manifold.ports[i]
        obj.visible = p.force > 0
        if (!obj.visible) continue
        if (p.blocked) throw Error('受阻喷口不能显示推力')
        const ratio = Math.sqrt(p.force / p.cap),
          r = p.radius
        const a = p.half?.[0] ?? r,
          b = p.half?.[1] ?? r
        const reach = (1 + 3 * Math.sqrt(a * b)) * (0.65 + 2.85 * ratio)
        if (p.half) x.copy(p.tangentNow)
        else x.set(1, 0, 0).cross(p.flange)
        if (x.lengthSq() < 1e-8) x.set(0, 1, 0).cross(p.flange)
        x.normalize()
        y.crossVectors(p.flange, x).normalize()
        z.copy(p.f).multiplyScalar(-reach)
        obj.matrix.makeBasis(x.multiplyScalar(a), y.multiplyScalar(b), z).setPosition(p.at)
        obj.matrixWorldNeedsUpdate = true
        for (const node of obj.children) {
          const u = node.material.uniforms
          u.time.value = pilot.time
          u.power.value = Math.min(1, ratio * 3.3)
        }
      }
    },
    dispose() {
      for (const g of geom) g.dispose()
      group.traverse((node) => node.material?.dispose())
    },
  }
}
