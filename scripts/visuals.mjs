// Rebuild the static inspection page and the independent flight renderer.
import {build} from 'esbuild';
import {readFile,writeFile} from 'node:fs/promises';
import {fileURLToPath} from 'node:url';
const root=fileURLToPath(new URL('../',import.meta.url));
process.chdir(root);
const dir='results/origin/model/';
const get=path=>readFile(path,'utf8');
const license=await get('node_modules/three/LICENSE');
async function script(src){
 const data=await build({entryPoints:[src],minify:true,bundle:true,target:'es2020',format:'iife',write:false,legalComments:'inline'});
 return '/* '+license+' */\n'+data.outputFiles[0].text.replace(/<\/script/gi,'<\\/script');
}
if(!process.argv.includes('--motion')){
 const contents=await get('viewer/geometry/inspector.html');
 const js=await script('viewer/geometry/inspector.js');
 const mesh=await readFile(dir+'RX-78-02.glb'),light=await readFile(dir+'RX-78-02-middle.glb');
 await writeFile(dir+'index.html',contents.replace('%%LIB%%',()=>js).replace('%%EARLY%%',()=>mesh.toString('base64')).replace('%%MIDDLE%%',()=>light.toString('base64')));
 console.log('Static model inspector built.');
}
if(!process.argv.includes('--still')){
 await writeFile('viewer/origin/motion.min.js',await script('viewer/origin/armor.js'));
 console.log('Flight renderer built.');
}
