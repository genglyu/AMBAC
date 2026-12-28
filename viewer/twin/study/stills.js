import {Studio} from './studio.js';
const s=new Studio();
window.setup=async data=>{
 for(const x of data)await s.add(x);
};
window.still=([id,options])=>{
 const canvas=s.draw(id,options);
 return {data:canvas.toDataURL('image/webp',.956).split(',')[1],fit:s.lastFit}
}
