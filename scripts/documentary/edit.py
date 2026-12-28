"""Conform the shots, transparent titles and narration to a portable Shotcut timeline."""

import argparse
import base64
import http.server
import json
import os
import subprocess
import threading
import wave
import xml.etree.ElementTree as ET

from playwright.sync_api import sync_playwright

from scripts.documentary.render import FPS, OUTPUT, WORK, Source, camera, setup

EDIT = OUTPUT / "edit"
FILM = "AMBAC"
CHAPTERS = (
    "原理与来源",
    "模型与解算器",
    "能耗与优化",
    "五机对照",
    "连续变向",
    "恢复与接触",
    "重力与支撑",
    "步态与平衡",
    "起跳与制动",
    "有线回收",
    "装备与任务",
    "结论与边界",
)
PROJECT = EDIT / (FILM + ".mlt")


def scheduled():
    shots = json.loads((OUTPUT / "chapters.json").read_text())
    end = 0
    for shot in shots:
        if shot["at"] != end or shot["frames"] <= 0:
            raise ValueError(shot)
        end += shot["frames"]
    return shots


def headers(shots):
    setup()
    dest = EDIT / "titles"
    dest.mkdir(exist_ok=True)
    with http.server.ThreadingHTTPServer(("127.0.0.1", 0), Source) as server, sync_playwright() as play:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        browser = camera(play)
        page = browser.new_page(viewport={"width": 1920, "height": 1080})
        page.goto(f"http://127.0.0.1:{server.server_port}/index.html")
        page.evaluate("() => document.fonts.ready.then(()=>null)")
        for j, shot in enumerate(shots):
            data = page.evaluate("([s,i,n])=>window.strap(s,i,n)", [shot, j, len(shots)])
            (dest / (shot["id"] + ".png")).write_bytes(base64.b64decode(data.split(",")[1]))
        browser.close()
        server.shutdown()


def streams(file):
    return json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-show_streams",
                "-of",
                "json",
                file,
            ]
        )
    )["streams"]


def check(shots):
    for shot in shots:
        name = shot["id"]
        (video,) = streams(EDIT / "media" / (name + ".mp4"))
        size = video["width"], video["height"]
        if (
            int(video["nb_frames"]) != shot["frames"]
            or video["avg_frame_rate"] != f"{FPS}/1"
            or size != (1920, 1080)
            or video["color_space"] != "bt709"
        ):
            raise ValueError((name, shot["frames"], video["nb_frames"], video["avg_frame_rate"], size))
        with wave.open(str(EDIT / "audio" / (name + ".wav")), "rb") as a:
            if a.getframerate() != 48000 or a.getnframes() != shot["frames"] * 1600:
                raise ValueError((name, a.getparams()))


def prop(obj, pairs):
    for key, value in pairs.items():
        ET.SubElement(obj, "property", name=key).text = str(value)


def track(root, k, name, folder, ext, shots):
    """Keep each cut independent and media links relative to the project."""
    audio, png = ext == "wav", ext == "png"
    source_list = []
    for j, s in enumerate(shots):
        ref = f"shot{k}_{j:02}"
        length = str(s["frames"])
        stop = str(s["frames"] - 1)
        src = ET.SubElement(root, "producer" if png else "chain", id=ref, out=stop, **{"in": "0"})
        link = f"{folder}/{s['id']}.{ext}"
        prop(
            src,
            {
                "length": length,
                "eof": "pause",
                "resource": link,
                "mlt_service": "qimage" if png else "avformat",
                "seekable": 1,
                "shotcut:caption": s["title"],
                "aspect_ratio": 1,
            },
        )
        if not png:
            prop(src, {"audio_index": 0 if audio else -1, "video_index": -1 if audio else 0})
        source_list.append((ref, stop))
    pl = ET.SubElement(root, "playlist", id=f"playlist{k}")
    prop(pl, {"shotcut:audio" if audio else "shotcut:video": 1, "shotcut:name": name})
    for ref, stop in source_list:
        ET.SubElement(pl, "entry", producer=ref, out=stop, **{"in": "0"})


def sections(shots):
    items = []
    for shot in shots:
        chapter = int(shot["chapter"])
        if chapter == len(items) + 1:
            items.append((shot["at"], CHAPTERS[chapter - 1]))
        elif chapter != len(items):
            raise ValueError(shot)
    return [
        (start, items[j + 1][0] if j + 1 < len(items) else shots[-1]["at"] + shots[-1]["frames"], title)
        for j, (start, title) in enumerate(items)
    ]


def xml(shots, file):
    n = sum(s["frames"] for s in shots)
    root = ET.Element("mlt", LC_NUMERIC="C", version="7.43.0", title="Shotcut", producer="main_bin")
    ET.SubElement(
        root,
        "profile",
        description="HD 1080p 30 fps",
        width="1920",
        height="1080",
        progressive="1",
        sample_aspect_num="1",
        sample_aspect_den="1",
        display_aspect_num="16",
        display_aspect_den="9",
        frame_rate_num=str(FPS),
        frame_rate_den="1",
        colorspace="709",
    )
    bin_ = ET.SubElement(root, "playlist", id="main_bin")
    prop(bin_, {"xml_retain": 1})
    black = ET.SubElement(root, "producer", id="black", out=str(n - 1), **{"in": "0"})
    prop(
        black,
        {
            "length": n,
            "eof": "pause",
            "resource": "0x000000ff",
            "aspect_ratio": 1,
            "mlt_service": "color",
        },
    )
    bg = ET.SubElement(root, "playlist", id="background")
    ET.SubElement(bg, "entry", producer="black", out=str(n - 1), **{"in": "0"})
    track(root, 0, "中文旁白", "audio", "wav", shots)
    track(root, 1, "仿真与分析", "media", "mp4", shots)
    track(root, 2, "章节标识", "titles", "png", shots)
    tr = ET.SubElement(root, "tractor", id="tractor0", out=str(n - 1), **{"in": "0"})
    prop(
        tr,
        {
            "shotcut": 1,
            "shotcut:projectAudioChannels": 2,
            "shotcut:projectFolder": 0,
            "shotcut:skipConvert": 1,
            "shotcut:scaleFactor": 0.03125,
            "shotcut:trackHeight": 72,
        },
    )
    ET.SubElement(tr, "track", producer="background")
    ET.SubElement(tr, "track", producer="playlist0", hide="video")
    ET.SubElement(tr, "track", producer="playlist1")
    ET.SubElement(tr, "track", producer="playlist2")
    for i in (1, 2, 3):
        prop(
            ET.SubElement(tr, "transition", id=f"mix{i}"),
            {"a_track": 0, "b_track": i, "mlt_service": "mix", "always_active": 1, "sum": 1},
        )
    for i in (2, 3):
        prop(
            ET.SubElement(tr, "transition", id=f"blend{i}"),
            {
                "a_track": 0 if i == 2 else 2,
                "b_track": i,
                "mlt_service": "qtblend",
                "always_active": 1,
                "disable": 1 if i == 2 else 0,
            },
        )
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(file, encoding="utf-8", xml_declaration=True)


def metadata(shots, file):
    lines = [
        ";FFMETADATA1",
        "title=AMBAC · 太空中，怎样转身？",
        "comment=五机多刚体仿真研究 · 中文合成旁白 · 附独立字幕",
    ]
    for i, (start, end, title) in enumerate(sections(shots), 1):
        lines.extend(
            ["[CHAPTER]", f"TIMEBASE=1/{FPS}", f"START={start}", f"END={end}", f"title={i:02}  {title}"]
        )
    file.write_text("\n".join(lines) + "\n")


def export(project, out, nvenc):
    melt = os.environ.get("AMBAC_MELT", str(WORK / "tools/Shotcut.app/melt"))
    codec = (
        [
            "vcodec=h264_nvenc",
            "preset=p7",
            "rc=vbr",
            "cq=16",
            "b=0",
            "bf=3",
            "spatial_aq=1",
            "aq-strength=7",
        ]
        if nvenc
        else ["vcodec=libx264", "preset=medium", "crf=16", "threads=12"]
    )
    args = [
        melt,
        "-profile",
        "atsc_1080p_30",
        "-progress",
        project.name,
        "-consumer",
        f"avformat:{out}",
        "f=matroska",
        "real_time=-3",
        "terminate_on_pause=1",
        "progressive=1",
        "acodec=pcm_s16le",
        "ar=48000",
        "channels=2",
        "pix_fmt=yuv420p",
        "colorspace=709",
        "color_trc=bt709",
        "color_primaries=bt709",
        "g=90",
        *codec,
    ]
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    subprocess.run(args, cwd=EDIT, env=env, check=True)
    if not out.exists() or out.stat().st_size < 100000:
        raise ValueError("MLT export failed")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview", type=int, help="Use just the first N shots for a disposable preview")
    p.add_argument("--export", action="store_true")
    p.add_argument("--nvenc", action="store_true")
    p.add_argument("--skip-headers", action="store_true")
    args = p.parse_args()
    shots = scheduled()
    if not args.skip_headers:
        headers(shots)
    if args.preview:
        shots = shots[: args.preview]
    check(shots)
    project = EDIT / "preview.mlt" if args.preview else PROJECT
    xml(shots, project)
    name = "preview" if args.preview else "master"
    metadata(shots, WORK / (name + ".ffmeta"))
    print(project, len(shots), sum(k["frames"] for k in shots), "frames", flush=True)
    if args.export:
        export(project, WORK / (name + ".mkv"), args.nvenc)


if __name__ == "__main__":
    main()
