import { build } from 'esbuild';
import { readFile, writeFile } from 'node:fs/promises';
import { gzipSync } from 'node:zlib';

const get = path => readFile(path,'utf8');
const output = await build({
  entryPoints:['viewer/app.js'],bundle:true,write:false,minify:true,
  target:'es2020', format:'iife',legalComments:'inline',
});
const library=JSON.parse(await get('results/replay.json'));
const spatial=JSON.parse(await get('results/spatial/replay.json'));
library.cases.unshift(...spatial);
const data=Buffer.from(JSON.stringify(library));
const license=await get('node_modules/three/LICENSE');
const styles=await get('viewer/styles.css');
const html=(await get('viewer/template.html'))
   .replace('/*STYLES*/',()=>styles) // Styles and data are embedded for file:// playback.
   .replace('<!--THREE-->', ()=>'<!--\n'+license+'\n-->')
   .replace('REPLAY_DATA',()=>gzipSync(data,{level:9}).toString('base64'))
   .replace('/*APP*/',()=>output.outputFiles[0].text.replace(/<\/script/gi,'<\\/script'));
await writeFile('index.html',html);
console.log('Offline replay',Math.ceil(Buffer.byteLength(html)/1024),'KiB');
