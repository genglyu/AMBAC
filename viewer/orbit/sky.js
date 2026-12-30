// Procedural orbital backdrop. Geometry in the test range is always in metres.
// The distant astronomical scene is camera-relative, with no implied scale.
import * as T from 'three'

export function sequence(seed) {
  let x = seed
  return () => {
    x = (Math.imul(x, 1664525) + 1013904223) >>> 0
    return x / 4294967296
  }
}
function field(random) {
  const p = new Uint8Array(256 * 256 * 4)
  for (let i = 0; i < p.length; i += 4) {
    p[i] = Math.floor(random() * 256)
    p[i + 2] = 0
    p[i + 3] = 255
  }
  for (let i = 0; i < 256; i++)
    for (let j = 0; j < 256; j++)
      p[(i * 256 + j) * 4 + 1] = p[(((i + 17) % 256) * 256 + ((j + 37) % 256)) * 4]
  const noise = new T.DataTexture(p, 256, 256)
  noise.magFilter = noise.minFilter = T.LinearFilter
  noise.wrapS = noise.wrapT = T.RepeatWrapping
  noise.needsUpdate = true
  return noise
}
const vertexShader = `
varying vec3 ray;
void main(){
  ray = position;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.);
}
`
const noiseCode = `
uniform sampler2D tex;
float noise3(vec3 p){
  vec3 i=floor(p), f=fract(p);
  f=f*f*(3.-2.*f);
  vec2 uv=i.xy+vec2(37.,17.)*i.z+f.xy;
  vec2 a=texture2D(tex,(uv+.5)/256.).rg;
  return mix(a.x,a.y,f.z);
}
float cloud(vec3 p){
  float a=.52,v=0.;
  mat3 r=mat3(0.,.8,.6,-.8,.36,-.48,-.6,-.48,.64);
  for(int i=0;i<7;i++){
    v+=a*noise3(p);
    p=r*p*2.13+vec3(12.1,33.8,9.2);
    a*=.493;
  }
  return v;
}
`
const backdrop =
  `
varying vec3 ray;
uniform vec3 planet;
uniform float size;
uniform vec3 sun;
` +
  noiseCode +
  `
void main(){
  vec3 d=normalize(ray);
  float angle=length(cross(d,normalize(planet)));
  float light=max(0.,dot(sun,d));
  float side=clamp(dot(d,normalize(planet))*4.,0.,1.);
  float outside=max(0.,angle-size);
  float glow=exp(-outside*45.)*side;
  float edge=exp(-outside*315.)*side;
  float band=dot(d,normalize(vec3(.23,.42,.83)));
  float dust=cloud(d*4.+18.);
  vec3 sky=vec3(.0015,.0032,.008)+vec3(.004,.010,.020)*dust;
  sky+=exp(-abs(band+.2)*5.)*pow(dust,4.)*vec3(.09,.12,.18);
  sky+=vec3(.02,.125,.37)*glow+vec3(.24,.61,1.)*edge;
  sky+=vec3(1.,.71,.43)*(.18*pow(light,14.)+1.0*pow(light,480.)+8.*pow(light,6400.));
  gl_FragColor=vec4(sky,1.);
  #include <colorspace_fragment>
}
`
const terrain =
  `
varying vec3 ray;
uniform vec3 planet;
uniform float radius;
uniform vec3 sun;
` +
  noiseCode +
  `
void main(){
  vec3 n=normalize(ray);
  vec3 v=normalize(-planet-radius*n);
  float horizon=1.-max(0.,dot(v,n));
  float incidence=dot(n,sun);
  float lit=smoothstep(-.18,.38,incidence);
  float diffuse=max(incidence,0.);
  vec3 p=n*26.+vec3(1.,7.,3.);
  float continents=cloud(n*5.5+33.);
  float soil=cloud(p*3.);
  vec3 water=mix(vec3(.003,.023,.075),vec3(.006,.125,.22),smoothstep(.39,.60,continents));
  vec3 rock=mix(vec3(.024,.066,.065),vec3(.25,.21,.145),soil);
  float land=smoothstep(.54,.57,continents+.11*(soil-.55));
  float snow=smoothstep(.66,.76,soil+.22*(continents-.5));
  vec3 base=mix(water,mix(rock,vec3(.6,.69,.71),snow),land);
  vec3 warp=vec3(soil,noise3(p*.71),noise3(p*.89));
  float storm=cloud(p*3.62+warp*2.8);
  float bands=cloud(p*1.82+2.*warp);
  float cover=smoothstep(.51,.705,.48*bands+.52*storm);
  float wisp=smoothstep(.565,.79,cloud(5.*p+3.*warp));
  base=mix(base,vec3(.53,.65,.77)*(.58+.72*storm),cover);
  base+=vec3(.18,.23,.29)*wisp;
  vec3 spec=reflect(-v,n);
  float glint=pow(max(dot(spec,sun),0.),90.);
  vec3 color=base*(.16+.86*diffuse)+vec3(.36,.44,.48)*glint*(1.-land)*(1.-cover);
  float haze=pow(horizon,3.);
  color=mix(color,vec3(.025,.19,.42),haze*.76);
  color+=pow(horizon,6.)*vec3(.11,.35,.61)+pow(horizon,20.)*vec3(.64,.95,1.);
  color*=.3+.7*lit;
  gl_FragColor=vec4(color,1.);
  #include <colorspace_fragment>
}
`

export function skybox(scene) {
  const group = new T.Group()
  scene.add(group)
  const seed = sequence(364932)
  const planet = new T.Vector3(5300, -4310, -12480)
  const sun = new T.Vector3(-0.11, 0.83, 0.75).normalize()
  const radius = 12540
  const uniforms = {
    tex: { value: field(seed) },
    planet: { value: planet },
    size: { value: radius / planet.length() },
    radius: { value: radius },
    sun: { value: sun },
  }
  const earth = new T.Mesh(
    new T.SphereGeometry(radius, 192, 128),
    new T.ShaderMaterial({
      uniforms,
      vertexShader,
      fragmentShader: terrain,
      depthWrite: true,
    }),
  )
  earth.position.copy(planet)
  earth.frustumCulled = false
  group.add(earth)
  const bg = new T.Mesh(
    new T.SphereGeometry(45000, 48, 32),
    new T.ShaderMaterial({
      side: T.BackSide,
      depthWrite: false,
      uniforms,
      vertexShader,
      fragmentShader: backdrop,
    }),
  )
  bg.frustumCulled = false
  bg.renderOrder = -100
  group.add(bg)
  const pos = [],
    color = [],
    size = []
  for (let i = 0; i < 11700; i++) {
    const v = new T.Vector3().setFromSphericalCoords(
      36500,
      Math.acos(2 * seed() - 1),
      2 * Math.PI * seed(),
    )
    pos.push(...v.toArray())
    const lum = 0.12 + 0.87 * seed() ** 3,
      hue = seed()
    color.push(lum * (0.74 + 0.45 * hue), lum, lum * (1.19 - 0.48 * hue))
    size.push(0.6 + 0.68 * seed() + 2.5 * seed() ** 16)
  }
  const geo = new T.BufferGeometry()
  for (const [name, values, d] of [
    ['position', pos, 3],
    ['tint', color, 3],
    ['width', size, 1],
  ])
    geo.setAttribute(name, new T.Float32BufferAttribute(values, d))
  const stars = new T.Points(
    geo,
    new T.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      blending: T.AdditiveBlending,
      vertexShader: `attribute vec3 tint; attribute float width; varying vec3 t;
    void main(){t=tint;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);gl_PointSize=width;}`,
      fragmentShader: `varying vec3 t;
    void main(){float r=length(gl_PointCoord-.5); gl_FragColor=vec4(t,(1.-smoothstep(.11,.52,r))*.9);}`,
    }),
  )
  group.add(stars)
  return group
}
