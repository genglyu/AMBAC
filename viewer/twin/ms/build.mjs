import { build } from 'esbuild'
import { readFileSync as read, writeFileSync } from 'node:fs'
const file = n => read(new URL(n,import.meta.url),'utf8')
const [data, folder]=process.argv.slice(2)
const result = await build({entryPoints:['viewer/twin/ms/page.js'],bundle:true,format:'iife',target:'es2022',legalComments:'inline',minify:true,write:false})
const html = file('page.html').replace('/* CSS */',()=>file('page.css')).replace('<!-- DATA -->',()=>read(data,'utf8')).replace('/* BUNDLE */',()=>result.outputFiles[0].text.replaceAll('</script','<\\/script')).replace('<!-- THREE -->',()=>'<!--\n'+file('../../../node_modules/three/LICENSE')+'\n-->')
writeFileSync(folder, html)
