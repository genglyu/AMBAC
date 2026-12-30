// Bundle for file: URLs, with the supplied skins and dependency notices included.
import { readFile, writeFile, mkdir } from 'node:fs/promises'
import { createHash } from 'node:crypto'
import { fileURLToPath } from 'node:url'
import { dirname, join, resolve } from 'node:path'
import { build } from 'esbuild'

const here = dirname(fileURLToPath(import.meta.url)),
  root = resolve(here, '../..')
const [json, output, mode] = process.argv.slice(2)
if (!json || !output) throw Error('Expected calibration JSON path and offline HTML path')
const data = JSON.parse(await readFile(json, 'utf8'))
const adviser = await readFile(join(root, 'results/conference/data/flight_prior.json'), 'utf8')
const testing = mode === '--test'
const at = (name) => readFile(join(here, name), 'utf8')
const block = (id, text) =>
  '<script id="' + id + '" type="application/octet-stream">' + text + '</script>'
const probes = Object.fromEntries(
  Object.keys(data.vehicles).map((name) => [
    name,
    Array.from({ length: 26 }, (_, i) =>
      createHash('sha256')
        .update(JSON.stringify([20311112, name, i]))
        .digest()
        .readUInt32BE(0),
    ),
  ]),
)
const blobs = [block('pairedSeeds', JSON.stringify(probes))]
for (const src of Object.values(data.vehicles)) {
  delete src.fixtures
  const file = join(root, 'assets/test-MS-models', src.visual.member)
  const bytes = await readFile(file)
  blobs.push(block('mesh-' + src.name, bytes.toString('base64')))
}
blobs.unshift(block('reviewModel', adviser.replaceAll('<', '\\u003c')))
blobs.unshift(block('models', JSON.stringify(data).replaceAll('<', '\\u003c')))
const bundle = await build({
  entryPoints: [join(here, 'flight.js')],
  bundle: true,
  write: false,
  format: 'iife',
  target: 'es2022',
  legalComments: 'inline',
  minify: true,
  define: { __ORBIT_TEST__: String(testing) },
})
let html = await at('flight.html')
for (const match of html.matchAll(/@icon\(([a-z0-9-]+)\)/g)) {
  const svg = await readFile(
    join(root, 'node_modules/@tabler/icons/icons/outline', match[1] + '.svg'),
    'utf8',
  )
  html = html.replaceAll(match[0], () => svg.replace('<svg', '<svg aria-hidden="true"'))
}
const notices = await Promise.all(
  ['three', '@tabler/icons'].map((name) =>
    readFile(join(root, 'node_modules', name, 'LICENSE'), 'utf8'),
  ),
)
const style = (await at('theme.css')) + '\n' + (await at('monitor.css'))
html = html
  .replace('__STYLE__', () => style)
  .replace('__APP__', () => bundle.outputFiles[0].text.replace(/<\/script/gi, '<\\/script'))
  .replace('__DATA__', () => blobs.join('\n') + '\n<!--\n' + notices.join('\n') + '\n-->')
await mkdir(dirname(output), { recursive: true })
await writeFile(output, html)
console.log(output, Buffer.byteLength(html))
