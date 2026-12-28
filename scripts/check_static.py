"""Check the two packed GLBs and the local file:// inspector, entirely offline."""

import json
import struct
from pathlib import Path
from urllib.parse import unquote, urlsplit

import numpy as np
from playwright.sync_api import sync_playwright

MODEL = Path(__file__).resolve().parents[1] / "results" / "origin" / "model"
CONFIG = {"early": ("RX-78-02", "mesh"), "middle": ("RX-78-02-middle", "middle")}


def mesh(name, stats):
    raw = (MODEL / (name + ".glb")).read_bytes()
    expected = json.loads((MODEL / (stats + ".json")).read_text())
    magic, version, total, n, tag = struct.unpack_from("<4sIII4s", raw)
    assert (magic, version, total, tag) == (b"glTF", 2, len(raw), b"JSON")
    assert total == expected["bytes"] and not n % 4
    doc = json.loads(raw[20 : 20 + n])
    size, tag = struct.unpack_from("<I4s", raw, 20 + n)
    assert tag == b"BIN\0" and size == total - 28 - n and doc["buffers"] == [{"byteLength": size}]
    assert not any(k in doc for k in ("animations", "skins", "images"))
    assert doc["scenes"][doc["scene"]]["nodes"] == [0]
    assert len(doc["nodes"]) == len(doc["meshes"]) == 1 and doc["nodes"][0]["mesh"] == 0
    (prim,) = doc["meshes"][0]["primitives"]
    assert prim.get("mode", 4) == 4 and "targets" not in prim

    def read(field):
        index = field == "indices"
        accessor = doc["accessors"][prim["indices"] if index else prim["attributes"][field]]
        view = doc["bufferViews"][accessor["bufferView"]]
        assert accessor["componentType"] == (5125 if index else 5126)
        assert accessor["type"] == ("SCALAR" if index else "VEC3")
        count = accessor["count"] * (1 if index else 3)
        start = view["byteOffset"]
        assert view["byteLength"] == 4 * count and start + count * 4 <= size
        assert not start % 4 and not accessor.get("byteOffset") and not view.get("byteStride")
        data = np.frombuffer(raw, dtype="<u4" if index else "<f4", offset=28 + n + start, count=count)
        assert np.isfinite(data).all()
        return data.reshape(-1, 3)

    xyz, normal, colors, faces = map(read, ("POSITION", "NORMAL", "COLOR_0", "indices"))
    assert xyz.shape == normal.shape == colors.shape == (expected["vertices"], 3)
    assert len(faces) == expected["triangles"] and faces.max() < len(xyz)
    assert np.all(np.bincount(faces.ravel(), minlength=len(xyz)))
    assert colors.min() >= 0 and colors.max() <= 1
    assert np.allclose(np.linalg.norm(normal, axis=1), 1, atol=1e-6, rtol=0)
    bounds = expected["bounds_m"]
    assert np.array_equal(xyz.min(axis=0), bounds["min"]) and np.array_equal(
        xyz.max(axis=0), bounds["max"]
    )
    positions = doc["accessors"][prim["attributes"]["POSITION"]]
    for limit in ["min", "max"]:
        assert positions[limit] == bounds[limit]
    assert np.allclose(np.ptp(xyz, axis=0), expected["span_m"], atol=2e-6, rtol=0)
    assert abs(xyz[:, 1].min()) < 0.02 and 18 < xyz[:, 1].max() < 20
    a, b, c = xyz[faces].transpose(1, 0, 2)
    cross = np.cross(b - a, c - a)
    assert (np.einsum("ij,ikj->ik", cross, normal[faces]) > 0).all()
    print(name, len(xyz), "vertices,", len(faces), "triangles, normals and bounds OK")


def inspector(browser, fallback=False):
    page = browser.new_page(is_mobile=True, has_touch=True, accept_downloads=True)
    page.context.set_offline(True)
    requests, errors = [], []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.on("request", lambda r: requests.append(r.url) if r.url.startswith("http") else None)
    if fallback:
        page.add_init_script("HTMLCanvasElement.prototype.getContext=()=>null")
    page.goto((MODEL / "index.html").as_uri(), wait_until="domcontentloaded")
    assert page.locator("#fallback").is_visible() == fallback
    for width in [1280, 375, 320]:
        page.set_viewport_size({"width": width, "height": 760})
        assert page.evaluate("document.documentElement.scrollWidth<=window.innerWidth")
    for key, (name, _) in CONFIG.items():
        page.locator("#" + key).tap()
        if fallback:
            page.locator("#fallback").evaluate("img=>img.decode()")
        else:
            for option in ["front", "back", "side", "head", "pack", "feet", "sole", "hero"]:
                page.locator("#preset").select_option(option)
            for control in ["edges", "edges", "in", "out", "home", "ruler"]:
                page.locator("#" + control).tap()
            assert page.locator("#marks text").count() >= 6
            page.locator("#ruler").tap()
        local = page.locator("a").evaluate_all(
            "links=>links.map(n=>n.href).filter(x=>x.startsWith('file:'))"
        )
        assert len(local) == (8 if key == "early" else 5)
        for url in local:
            path = Path(unquote(urlsplit(url).path))
            assert path.is_file() and path.stat().st_size > 0, path
        with page.expect_download() as event:
            page.locator("#get").tap()
        assert event.value.suggested_filename == name + ".glb"
        assert event.value.path().read_bytes() == (MODEL / (name + ".glb")).read_bytes()
    assert not errors and not requests and not page.locator("iframe").count(), (errors, requests)
    page.close()
    print("Offline mobile layout, local links and GLB downloads OK", "(PNG)" if fallback else "(WebGL)")


if __name__ == "__main__":
    for args in CONFIG.values():
        mesh(*args)
    with sync_playwright() as p:
        chrome = p.chromium.launch(channel="chrome", args=["--no-sandbox"])
        inspector(chrome)
        inspector(chrome, fallback=True)
        chrome.close()
