// O-series experimental dynamics renderer. All transforms are supplied by the
// measured free-base state. The industrial ceramic covers have no inertia.
import * as T from 'three';
import { Solid, X,Y,Z,O,rad,sides } from '../geometry/solids.js';
const snow=0xf4f5ef,coat=0xc3d4df,grey=0x8096ab,steel=0x526574,blue=0x185257,
    black=0x14212e,rubber=0x08141c,gold=0xff9824,yellow=0xffcc70,hot=0xf36f29,
    light=0x72fff2,mint=0x25c8bf,glass=0x097285,white=0xffffff;

function bolt(s,p,a,r){
 s.disc(p,a,r,.041,black,10);
 s.disc(p,a,.65*r,.052,grey,6);
}
function joint(s,p,r,d){
 s.disc(p,Y,r,d,black,16);
 for(let k of sides){
   const y=p[1]+k*d/2;
   s.disc([p[0],y,p[2]],Y,.94*r,.087,steel,20);
   s.disc([p[0],y+k*.04,p[2]],Y,.747*r,.089,black,18);
   s.disc([p[0],y+k*.081,p[2]],Y,.609*r,.038,mint,18);
   s.disc([p[0],y+k*.107,p[2]],Y,.414*r,.053,blue,16);
   s.disc([p[0],y+k*.137,p[2]],Y,.216*r,.032,light,10);
 }
}
function bell(s,x,y,z,r){
 s.bell([x,y,z],Z,[[-.012,.864*r],[-.008,r],[.184*r,r],[.901*r,.592*r],[1.156*r,.694*r],[1.417*r,.665*r]],grey,22);
 s.bell([x,y,z],Z,[[.947*r,.37*r],[.885*r,.464*r],[.166*r,.82*r],[-.012,.875*r]],black,22);
 s.disc([x,y,z+.846*r],Z,r*.443,.04,glass,20);
 s.disc([x,y,z+.79*r],Z,r*.295,.058,light,16);
 for(let j of [0,1])s.ring([x,y,z+r*(.12+.107*j)],Z,(1.00-.027*j)*r,.044*r,j?black:coat,20);
 s.ring([x,y,z+.42*r],Z,r*.62,.031*r,hot,18);
}
function trunk(s){
 // The spine encloses a service tunnel; the dorsal unit is a tank module.
 s.stack(O,[[.119,1.741,2.824,.404],[.488,2.31,3.52,.413],[1.456,2.38,3.568,.44],[1.803,2.011,3.022,.356]],steel);
 s.disc([0,0,1.878],Z,1.162,1.787,black,16);
 for(let z of [1.82,2.23,2.65])s.disc([0,0,z],Z,1.202,.214,grey,16);
 s.stack(O,[[2.524,2.131,2.738,.382],[3.321,2.626,3.672,.433],[4.916,2.696,3.736,.442],[5.417,2.36,3.30,.381],[5.575,1.717,2.43,.342]],blue);
 s.box([1.24,0,4.038],[.401,2.236,1.81],steel,.122);
 s.box([1.433,0,4.107],[.344,2.101,1.497],black,.099);
 s.box([1.581,0,4.213],[.158,1.843,1.048],blue,.054);
 s.box([1.678,0,4.014],[.114,1.446,.218],mint,.027);
 for(let i=-2;i<=2;i++)s.box([1.674,.329*i,4.41],[.093,.173,.068],i===-2?yellow:coat,.017);
 s.box([1.156,0,1.028],[.213,1.211,1.291],coat,.086);
 s.box([1.267,0,1.193],[.162,.86,.517],black,.048);
 s.box([1.359,0,1.198],[.059,.41,.162],gold,.017);
 for(let k of sides){
   s.disc([0,2.215*k,4.81],Y,.478,1.55,steel,16);
   s.disc([0,1.953*k,4.81],Y,.567,.222,black,20);
   s.disc([0,k*1.263,.061],Y,.512,1.105,black,17);
   s.box([.429,1.362*k,1.034],[1.417,.912,1.438],snow,.128);
   s.box([1.162,1.316*k,1.001],[.112,.78,.417],grey,.045);
   s.box([1.214,1.317*k,1.082],[.116,.621,.153],gold,.014);
   s.box([.416,1.383*k,3.992],[1.673,.934,2.092],coat,.161);
   s.box([1.209,1.369*k,4.194],[.291,.797,1.768],snow,.127);
   s.box([1.368,1.456*k,4.417],[.072,.441,.648],black,.063);
   for(let z of [4.197,4.394,4.591])s.box([1.407,1.456*k,z],[.089,.386,.068],grey,.018,[0,-.248,0]);
   s.box([.347,1.361*k,5.092],[1.603,.969,.355],gold,.084);
   s.rod([.887,1.306*k,1.54],[.89,1.392*k,3.195],.135,black);
   s.rod([.89,1.314*k,1.709],[.906,1.378*k,2.504],.149,grey);
   s.box([-.901,k*1.127,4.349],[.755,1.213,2.026],grey,.13);
 }
 // Compact optical block with one gimballed survey telescope and status bar.
 s.disc([0,0,5.619],Z,.567,.557,steel,16);
 s.disc([0,0,5.824],Z,.643,.261,black,16);
 s.box([-.039,0,6.54],[1.557,1.682,1.239],coat,.181,O,.289);
 s.box([.492,.017,6.57],[.622,1.573,.999],black,.141);
 s.disc([.711,.192,6.574],X,.461,.284,grey,24);
 s.disc([.846,.192,6.574],X,.396,.164,rubber,24);
 s.disc([.947,.192,6.574],X,.317,.092,glass,20);
 s.disc([1.003,.192,6.574],X,.182,.052,light,20);
 s.box([.801,-.454,6.506],[.106,.21,.365],blue,.037);
 s.box([.879,-.454,6.516],[.079,.139,.249],mint,.021);
 s.box([-.031,0,7.172],[1.303,1.444,.255],snow,.074);
 s.box([-.029,0,7.318],[.836,.588,.123],gold,.038);
 for(let k of sides){
   s.box([0,.793*k,6.597],[.902,.254,.807],steel,.055);
   s.box([.081,.911*k,6.699],[.596,.114,.265],hot,.025);
 }
 s.box([-.448,-.489,7.363],[.296,.211,.422],grey,.04);
 // The jet bells are separately aligned to the selected installation pitch.
 s.box([-1.984,0,4.259],[1.222,3.235,2.478],black,.148);
 s.box([-2.58,0,4.722],[.329,1.292,1.486],steel,.084);
 for(let i=0;i<4;i++)s.box([-2.731,0,4.266+i*.243],[.106,1.053,.106],grey,.026);
 for(let k of sides){
   s.disc([-2.051,1.361*k,4.021],Z,.417,2.012,grey,18);
   s.disc([-2.051,1.361*k,4.859],Z,.454,.427,coat,18);
   s.disc([-2.051,1.361*k,3.261],Z,.454,.143,gold,18);
   s.box([-2.467,k*.926,4.067],[.574,.644,1.111],blue,.097);
   s.box([-2.629,k*.963,4.039],[.299,.397,.674],black,.067);
   s.box([-2.786,k*.966,4.232],[.066,.236,.136],light,.014);
 }
}
function mast(s){
 s.box([-2,1.22,5.705],[.806,.684,2.357],steel,.123);
 s.box([-2,1.22,7.076],[.493,.487,2.025],black,.081);
 for(let z of [6.509,6.87,7.228])s.box([-2,1.22,z],[.685,.639,.129],grey,.041);
 s.box([-2,1.22,8.206],[.764,.672,.847],blue,.081);
 s.box([-2,1.22,8.424],[.776,.68,.134],gold,.044);
 s.disc([-1.609,1.22,8.128],X,.257,.155,black,16);s.disc([-1.533,1.22,8.128],X,.184,.048,mint,16);
}
function proximal(s,k,leg,rcs=false){
 const L=leg?3.5:2.5,r=leg?.598:.51;
 joint(s,O,r,leg?1.007:.969);
 s.disc([0,0,-L*.526],Z,.368,L*.78,black,14);
 const end=leg?2.66:1.907;
 if(!leg){
   if(rcs){
     s.stack(O,[[-.786,1.124,1.019,.234],[-.524,1.558,1.248,.25],[.309,1.646,1.25,.299],[.673,1.209,1.187,.258]],coat);
   }else s.stack(O,[[-.786,1.124,1.129,.234],[-.524,1.558,1.487,.309],[.309,1.646,1.601,.299],[.673,1.209,1.307,.258]],coat);
   s.box([.681,0,.017],[.271,1.329,.792],snow,.096);
   s.box([.801,0,.114],[.11,1.112,.209],k>0?hot:blue,.023);
   if(!rcs){
   s.box([-.113,.774*k,.1],[1.157,.189,.977],blue,.089);
   s.disc([0,k*.887,.06],Y,.327,.161,black,16);s.disc([0,k*.977,.06],Y,.232,.041,gold,16);
   }
   for(let j of sides)bolt(s,[.843,j*.327,-.139],X,.046);
 }
 s.stack(O,[[-end,.83,.845,.132],[-end+.289,leg?1.172:.927,leg?1.073:.909,.175],[-.973,leg?1.29:.967,leg?1.195:.934,.222],[-.666,.844,.822,.166]],leg?coat:steel);
 const z=leg?-1.65:-1.22;
 s.box([leg?.539:.445,0,z],[.207,.847,leg?1.497:.766],snow,.064);
 s.box([leg?.644:.531,0,z+.106],[.081,.646,.178],blue,.019);
 if(leg){
   s.box([-.36,k*.425,-1.823],[.637,.314,1.076],grey,.079);
   s.box([.573,0,-2.291],[.188,.784,.22],gold,.042);
   s.box([.087,0,-2.943],[.783,.844,.82],black,.078);
 }
 for(let j of sides){
   s.rod([-.231,j*.323,-end+.36],[-.164,j*.287,-L+.144],.096,grey,10);
   s.rod([-.226,j*.315,-end+.188],[-.196,j*.309,-end-.121],.125,black,12);
 }
 joint(s,[0,0,-L],leg?.55:.427,leg?.949:.76);
}
function lower(s,k,leg){
 const L=leg?5.35:3.35,a=leg?.65:.48,z=leg?-2.34:-1.55;
 s.disc([0,0,-L*.487],Z,.324,L*.846,black,12);
 for(const i of sides)s.rod([-.22,i*.295,-.194],[-.374,i*.348,z],.127,grey);
 s.stack(O,[[.68-L,1.4*a,1.42*a,.13],[1.12-L,1.91*a,1.85*a,.19],[z,2.16*a,2.097*a,.26],[-.887,1.914*a,1.951*a,.168],[-.617,1.195*a,1.237*a,.136]],leg?coat:grey);
 const p=leg?-2.63:-1.76;
 s.box([a*.87,0,p],[a*.475,a*1.717,L*.516],snow,.095);
 s.box([a*1.089,0,p-.038],[.085,a*1.35,L*.321],leg?steel:blue,.031);
 s.box([a*1.13,0,p+L*.096],[.085,a*1.387,.161],leg?gold:mint,.021);
 s.box([-.15,k*.938*a,p],[a*1.312,.26,L*.513],blue,.083);
 for(let j=0;j<4;j++){
   s.box([-.183,k*(.938*a+.14),p+L*.103-j*.159],[a*.936,.042,.082],j?grey:gold,.008);
 }
 if(leg){
   s.box([.463,0,-.354],[.506,1.009,1.158],blue,.139,[0,.26,0]);
   s.box([.73,0,-.219],[.11,.661,.165],gold,.045,[0,.26,0]);
   s.box([-.585,0,-2.369],[.523,.923,1.856],steel,.118);
   for(let j of sides){
     s.rod([.084,.313*j,-3.788],[.108,.314*j,-5.23],.129,steel);
     s.disc([.095,.313*j,-4.597],Z,.142,.397,grey,12);
   }
 }else{
   s.disc([0,0,-2.713],Z,.425,.256,black,14);
   s.box([-.071,0,-3.281],[.813,1.084,.941],steel,.154);
   for(let n=-1;n<2;n++){
     s.box([.299,n*.317,-3.142],[.387,.268,.677],black,.045);
     s.box([.212,n*.317,-3.571],[.48,.268,.322],grey,.055);
   }
   s.box([.173,.417*k,-3.254],[.546,.369,.332],coat,.062);
   s.box([-.49,0,-3.219],[.115,.662,.253],gold,.031);
 }
}
function foot(s,k){
 joint(s,O,.382,.978);
 s.stack([.815,0,0],[[-1.597,3.693,1.857,.284],[-1.379,3.909,2.012,.351],[-1.124,3.866,1.958,.339],[-.846,3.407,1.773,.344]],black);
 s.stack([.81,0,0],[[-1.173,3.725,1.876,.304],[-.931,3.896,1.943,.361],[-.653,3.87,1.811,.339],[-.44,2.989,1.735,.31]],blue);
 s.box([-.36,0,-.547],[1.322,1.683,.49],grey,.132);
 s.box([.678,0,-.474],[1.277,1.676,.52],coat,.101,[0,.207,0]);
 s.box([1.862,0,-.573],[1.265,1.693,.435],snow,.099,[0,.112,0]);
 s.box([1.839,0,-.413],[.214,1.71,.189],gold,.041,[0,.112,0]);
 for(let w of [-.601,2.213])for(let j of [-1,0,1])s.box([w+.211*j,0,-1.577],[.131,1.534,.072],steel,.027);
 s.box([.73,k*.963,-.929],[.871,.081,.251],gold,.036);
}
function slab(s){
 // Removable load with trussed inner surface and sacrificial outer panels.
 s.box(O,[4.05,.311,10.5],blue,.081,O,.433);
 for(let j of [-1,1]){
   s.box([1.876*j,.046,0],[.286,.264,9.753],steel,.061);
   s.box([1.871*j,.176,0],[.224,.064,6.877],gold,.027);
   for(let i of sides)s.box([1.872*j,.168,4.206*i],[.201,.071,.592],coat,.02);
   for(let i=-2;i<=2;i++){
      s.box([j*.89,.167,i*1.936],[1.616,.071,1.805],i===-2?blue:steel,.028);
      s.box([j*.89,.204,i*1.936],[1.511,.04,1.698],i===1?coat:blue,.016);
      s.box([j*.93,-.179,i*1.922],[1.711,.071,.162],grey,.029,[0,.542*j,0]);
   }
 }
 s.box([0,.214,1.931],[1.172,.045,.627],grey,.017);
 s.box([0,.245,1.93],[.96,.03,.31],black,.012);
 for(let i=0;i<4;i++)s.box([-.307+.206*i,.272,1.93],[.12,.02,.197],i===0?gold:mint,0);
 for(let i of sides)s.box([0,0,5.039*i],[3.551,.39,.294],gold,.047);
}
function probe(s){
 s.box([.896,-.28,-4.534],[.434,.473,7.266],black,.072);
 for(let z of [-2.51,-4.119,-6.304]){
    s.box([.89,-.28,z],[.624,.562,1.069],steel,.082);
    s.box([.89,-.28,z+.28],[.644,.582,.167],gold,.041);
 }
 s.box([.618,-.28,-3.34],[.488,.401,.428],grey,.055);
 s.disc([.896,-.28,-8.089],Z,.243,.22,grey,16);
 s.disc([.896,-.28,-8.2],Z,.168,.039,light,16);
}
const vec=a=>new T.Vector3(...a);
const rootMatrix=new T.Matrix4();
function orient(obj,p,A){
 obj.position.set(...p);
 obj.quaternion.setFromRotationMatrix(rootMatrix.makeBasis(...A.map(vec)));
}
function scene(){
 const canvas=document.createElement('canvas');
 const gl=canvas.getContext('webgl2',{alpha:true,antialias:true,premultipliedAlpha:true});
 if(!gl)return null;
 const renderer=new T.WebGLRenderer({canvas,context:gl,alpha:true,antialias:true});
 renderer.setClearColor(0,0);
 const camera=new T.OrthographicCamera(-1,1,1,-1,.01,200),world=new T.Scene();
 const fill=new T.HemisphereLight(0xd9edff,0x818da2,1.41);
 const key=new T.DirectionalLight(0xfff9ed,2.32),rim=new T.DirectionalLight(0x97deff,2.34);
 world.add(fill,key,rim,camera);
 const shell=new T.MeshStandardMaterial({vertexColors:true,roughness:.64,metalness:.17,side:T.DoubleSide});
 const pieces=[];
 function part(tag,fn,when=()=>true){
   let s=new Solid();fn(s);
   const obj=new T.Mesh(s.build(),shell);world.add(obj);pieces.push({tag,obj,when});
 }
 const early=a=>a.stage!=='middle',held=a=>!['none','core'].includes(a.carry);
 part('trunk',trunk);part('trunk',mast,early);part('shield',slab);part('forearm_r',probe,held);
 part('forearm_l',s=>{s.box([.439,.123,-1.993],[.452,.794,2.469],coat,.082);s.box([.675,.121,-1.495],[.051,.618,.144],gold,.019)},early);
 for(let [k,side] of [[1,'l'],[-1,'r']]){
   part('arm_'+side,s=>proximal(s,k,false),c=>!c.rcs);
   part('arm_'+side,s=>proximal(s,k,false,true),c=>c.rcs);
   part('leg_'+side,s=>proximal(s,k,true));
   function lateral(s,offset,z){
     const p=[0,k*offset,z];
     s.disc(p,Y,.354,.09,black,20);s.ring(p,Y,.338,.041,gold,24);
     s.disc([0,k*(offset+.032),z],Y,.268,.079,steel,20);
     s.ring([0,k*(offset+.075),z],Y,.241,.033,white,20);
     s.disc([0,k*(offset+.072),z],Y,.215,.038,rubber,20);
     s.disc([0,k*(offset+.089),z],Y,.13,.023,glass,16);
   }
   part('arm_'+side,s=>lateral(s,.63,0),c=>c.rcs&&!c.collar);
   part('trunk',s=>lateral(s,3.6,4.8),c=>c.rcs&&c.collar);
   part('shin_'+side,s=>{s.box([-1.14,0,-2.25],[.22,.22,.22],steel,.02);s.disc([-1.23,0,-2.25],X,.106,.05,black,10)},c=>c.rcs);
   part('forearm_'+side,s=>lower(s,k,false));part('shin_'+side,s=>lower(s,k,true));
   part('foot_'+side,s=>foot(s,k));
   part('foot_'+side,s=>bell(s,.8,0,-1.618,.529),(a,n)=>n);
   part('shin_'+side,s=>s.local([-1.14,0,-2.25],[0,Math.PI*.5,0],o=>bell(o,0,0,0,.33)),(a,n)=>!n);
   part('nozzle_'+side,s=>bell(s,0,0,0,.516));
 }
 // Independently display the actual MuJoCo shells, with their own local poses.
 let proxies={};
 function shapes(defs,code){
   if(proxies[code])return proxies[code];
   const material=new T.MeshStandardMaterial({vertexColors:true,roughness:.57,metalness:.09});
   let groups={};
   for(const [name,tag,type,pos,quat,size] of defs){
     let s=groups[tag]??=new Solid();
     const q=new T.Quaternion(...quat.slice(1),quat[0]),v=name==='shield'?gold:
       name.includes('unit')||name==='hand_load'?hot:
       name.includes('sole')?mint:tag.endsWith('_r')?grey:tag==='trunk'?0x387788:coat;
     if(type===2)s.ball(pos,[size[0],size[0],size[0]],v,22);
     if(type===3)s.add(new T.CapsuleGeometry(size[0],size[1]*2,9,24).rotateX(Math.PI/2),v,pos,q);
     if(type===6)s.box(pos,size.map(z=>z*2),v,0,q);
   }
   return proxies[code]=Object.entries(groups).map(([tag,s])=>{
     let obj=new T.Mesh(s.build(),material);world.add(obj);return {obj,tag};
   });
 }
 const rendererState={draw(args){
   const {g,w,h,fit,size,center,ez,ey,ex,pose,view,ankles,shells}=args;
   const {root,B,plate,P,plateOn,arms,legs,pack}=pose,config=view.record.layout||{};
   const ratio=Math.min(1.65,window.devicePixelRatio||1);
   if(canvas.width!==Math.round(w*ratio)||canvas.height!==Math.round(h*ratio))renderer.setSize(Math.round(w*ratio),Math.round(h*ratio),false);
   camera.left=-fit.cx/size;camera.right=(w-fit.cx)/size;camera.top=fit.cy/size;camera.bottom=(fit.cy-h)/size;
   camera.up.set(...ey); camera.position.copy(vec(center)).addScaledVector(vec(ez),78);camera.lookAt(...center);camera.updateProjectionMatrix();
   key.position.copy(vec(ez)).addScaledVector(vec(ey),.72).addScaledVector(vec(ex),-.41);
   rim.position.copy(vec(ez)).negate().addScaledVector(vec(ex),.84).addScaledVector(vec(ey),.51);
   const pitch=(view.record.stats.pitch_deg??(ankles?90:30))*rad;
   const basis={trunk:[root,B],shield:[plate,P]};
   for(let j=0;j<2;j++){
     const a=arms[j],b=legs[j],k=j?'r':'l';
     basis['arm_'+k]=[a.a,a.A];basis['forearm_'+k]=[a.b,a.D];basis['leg_'+k]=[b.a,b.A];
     basis['shin_'+k]=[b.b,b.D];basis['foot_'+k]=[b.c,b.F];
     basis['nozzle_'+k]=[pack[j],[B[0].map((x,i)=>x*Math.cos(pitch)-B[2][i]*Math.sin(pitch)),B[1],B[2].map((x,i)=>x*Math.cos(pitch)+B[0][i]*Math.sin(pitch))]];
   }
   const allow=tag=>tag!=='shield'||plateOn;
   for(let {tag,obj,when} of pieces){
     obj.visible=view.mesh==='skin'&&allow(tag)&&when(config,ankles);
     if(obj.visible)orient(obj,...basis[tag]);
   }
   for(let k of Object.values(proxies))for(let {obj} of k)obj.visible=false;
   if(view.mesh==='shells'){
     const code=ankles?'feet':config.stage==='middle'?'middle':'base';
     for(let {tag,obj} of shapes(shells[code],code)){
       obj.visible=allow(tag)&&(tag!=='tool'||held(config));
       if(obj.visible)orient(obj,...basis[tag==='tool'?'forearm_r':tag]);
     }
   }
   renderer.render(world,camera);
   g.drawImage(canvas,0,0,w,h);
   return true;
 }};
 return rendererState;
}
let active;
globalThis.flightModel={
 render(args){
   if(active===undefined)active=scene();
   if(!active)return false;
   return active.draw(args);
 }
};
