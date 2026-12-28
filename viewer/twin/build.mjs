import { build } from 'esbuild';
import { readFileSync as get, writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
const base = dirname(fileURLToPath(import.meta.url)),
  [bundle, output, mode] = process.argv.slice(2);
const extra = ['equipment', 'mobility', 'operations', 'form_player', 'reference'].includes(mode)
  ? mode
  : null;
const read = (f) => get(join(base, f), 'utf8');
const license = (f) => read('../../node_modules/' + f + '/LICENSE');
const copyright = [license('three'), license('@tabler/icons')].join('\n\n');
const code = (
  await build({
    entryPoints: [join(base, (extra || 'app') + '.js')],
    bundle: true,
    format: 'iife',
    target: 'es2022',
    legalComments: 'inline',
    minify: true,
    write: false,
  })
).outputFiles[0].text;
const ui = read((extra || 'index') + '.html')
  .replace(/\[\[([a-z0-9-]+)\]\]/g, (_, name) => {
    const svg = read('../../node_modules/@tabler/icons/icons/outline/' + name + '.svg');
    return svg.replace('<svg', '<svg aria-hidden="true"').replace('stroke-width="2"', 'stroke-width="1.7"');
  })
  .replace(
    '/* STYLE */',
    () =>
      (['form_player', 'reference'].includes(extra) ? '' : read('style.css')) +
      (extra ? read(extra + '.css') : ''),
  )
  .replace('/* CODE */', () => code.replaceAll('</script', '<\\/script'))
  .replace('<!-- LICENSE -->', () => '<!--\n' + copyright + '\n-->')
  .replace('/* DATA */', () => get(bundle, 'utf8').replaceAll('<', '\\u003c'));
writeFileSync(output, ui);
console.log(output, (Buffer.byteLength(ui) / 1e6).toFixed(2), 'MB');
