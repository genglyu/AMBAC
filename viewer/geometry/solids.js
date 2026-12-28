// Geometry primitives in metres, with +X forward and +Z up. Geometry only.
// Optional transforms are baked before merging, avoiding a draw call per bolt.
import * as T from 'three';
export const rad=Math.PI/180, X=[1,0,0], Y=[0,1,0], Z=[0,0,1], O=[0,0,0], sides=[-1,1];
const vec=a=>new T.Vector3(...a);
export const along=a=>new T.Quaternion().setFromUnitVectors(vec(Z),vec(a).normalize());
function transform(p,r){
 const q=r?.isQuaternion?r:new T.Quaternion().setFromEuler(new T.Euler(...r));
 return new T.Matrix4().compose(vec(p),q,new T.Vector3(1,1,1));
}
function crossSection(depth,width,cut,x,y,z){
 const a=depth/2,b=width/2,k=Math.min(cut,.98*a,.98*b);
 return [[a,b-k],[a-k,b],[-a+k,b],[-a,b-k],[-a,-b+k],[-a+k,-b],[a-k,-b],[a,-b+k]].map(([u,v])=>[x+u,y+v,z]);
}
// Each ring is [height, fore-aft span, transverse span, chamfer, dx, dy].
function loft(rings){
 const coords=[],rows=rings.map(([z,a,b,k=.05,x=0,y=0])=>crossSection(a,b,k,x,y,z));
 const face=(a,b,c)=>coords.push(...a,...b,...c);
 const row0=rows[0],row1=rows.at(-1);
 for(let j=1;j<7;j++){
  face(row0[0],row0[j+1],row0[j]);face(row1[0],row1[j],row1[j+1]);
 }
 for(let i=1;i<rows.length;i++)for(let j=0;j<8;j++){
    const k=(j+1)%8,a=rows[i-1],b=rows[i];
    face(a[j],a[k],b[j]);face(b[j],a[k],b[k]);
 }
 const g=new T.BufferGeometry();
 g.setAttribute('position',new T.Float32BufferAttribute(coords,3));g.computeVertexNormals();return g;
}
export class Solid {
 constructor(){this.points=[];this.normals=[];this.colors=[];this.frame=new T.Matrix4();this.count=0}
 local(p,r,fn){const old=this.frame;this.frame=old.clone().multiply(transform(p,r));fn(this);this.frame=old;return this}
 add(geo,c,p=O,r=O){
   const tint=new T.Color(c);
   geo.applyMatrix4(this.frame.clone().multiply(transform(p,r)));
   const a=geo.attributes.position.array,n=geo.attributes.normal.array,id=geo.index?.array;
   const N=id?.length??a.length/3;
   for(let i=0;i<N;i++){
     const t=(id?id[i]:i)*3;
     this.points.push(a[t],a[t+1],a[t+2]);this.normals.push(n[t],n[t+1],n[t+2]);
     this.colors.push(tint.r,tint.g,tint.b);
   }
   this.count++;
   return this;
 }
 stack(p,rings,c,r=O){return this.add(loft(rings),c,p,r)}
 box(p,d,c,b=.03,r=O,cut){
    const [x,y,z]=d;
    if(!b)return this.add(new T.BoxGeometry(x,y,z),c,p,r);
    const k=Math.min(b,.39*x,.39*y,.39*z),u=cut??1.2*k,f=Math.max(.0001,u-k*.59);
    return this.stack(p,[[-z/2,x-2*k,y-2*k,f],[-z/2+k,x,y,u],[z/2-k,x,y,u],[z/2,x-2*k,y-2*k,f]],c,r);
 }
 // The surface for axis 0 uses (Y,Z), 1 uses (X,Z), 2 uses (X,Y).
 panel(axis,offset,depth,polygon,c,edge=.0){
   const shape=new T.Shape(polygon.map(p=>new T.Vector2(...p)));
   const geo=new T.ExtrudeGeometry(shape,{depth,steps:1,bevelEnabled:edge>0,bevelSize:edge,bevelThickness:edge,bevelSegments:1});
   geo.translate(0,0,-depth/2);
   if(axis===0)geo.applyMatrix4(new T.Matrix4().makeBasis(vec(Y),vec(Z),vec(X)));
   if(axis===1)geo.rotateX(Math.PI*.5);
   const pt=[0,0,0];pt[axis]=offset;
   return this.add(geo,c,pt);
 }
 disc(p,axis,r,h,c,n=18,end=r){
    const g=new T.CylinderGeometry(end,r,h,n,1,false);g.rotateX(Math.PI*.5);
    return this.add(g,c,p,along(axis));
 }
 rod(a,b,r,c,n=12,end=r){
   const v=b.map((v,i)=>v-a[i]);
   return this.disc(a.map((v,i)=>v+.5*(b[i]-v)),v,r,Math.hypot(...v),c,n,end);
 }
 path(points,r,c,n=5){
   for(let i=1;i<points.length;i++)this.rod(points[i-1],points[i],r,c,n);
   return this;
 }
 ring(p,a,r,d,c,n=22){
    return this.add(new T.TorusGeometry(r,d,6,n),c,p,along(a));
 }
 bell(p,a,profile,c,n=20){
    const g=new T.LatheGeometry(profile.map(([z,r])=>new T.Vector2(r,z)),n);
    return this.add(g.rotateX(Math.PI*.5),c,p,along(a));
 }
 ball(p,d,c,n=16){
   const g=new T.SphereGeometry(1,n,Math.ceil(.6*n));g.scale(...d);return this.add(g,c,p);
 }
 build(){
   const g=new T.BufferGeometry();
   for(let [attr,v] of Object.entries({position:this.points,normal:this.normals,color:this.colors}))g.setAttribute(attr,new T.Float32BufferAttribute(v,3));
   g.computeBoundingBox();g.computeBoundingSphere();g.userData.elements=this.count;
   return g;
 }
}
