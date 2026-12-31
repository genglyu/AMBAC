// Desktop sessions serve the original GLBs. Explicit portable exports supply
// exactly the same bytes inline so that a single file also works offline.
export async function modelBytes(id) {
  const node = document.getElementById(id)
  if (!node) throw Error('缺少模型 ' + id)
  if (node.dataset.src) {
    const response = await fetch(node.dataset.src)
    if (!response.ok) throw Error('无法读取模型 ' + id)
    return response.arrayBuffer()
  }
  return decode(node.textContent.trim())
}

// In-memory derived triangles, e.g. the symmetric saber socket.
export function decode(data) {
  const text = atob(data)
  const bytes = new Uint8Array(text.length)
  for (let i = 0; i < text.length; i++) bytes[i] = text.charCodeAt(i)
  return bytes.buffer
}
