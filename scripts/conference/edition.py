"""Frame-accurate edit lists, chapters, standalone timecodes and narration text."""

from scripts.conference.media import WORK, read
from scripts.conference.voice import FPS, SHEET, prepare, speech

BRIEF = "title problem pivot loop coast assisted joint best fair ledger saving costs survey mind blind regress crossmatch library trap selection finale".split()
LABELS = [
    "已有喷口和动量轮，肢体能做什么",
    "角动量与关节回程",
    "解算器与停稳判据",
    "五种机体的转姿速度",
    "同等时限下的推进剂与机械功",
    "织翎如何估计缺损和载荷",
    "从练习中学会选择动作",
    "单臂转姿与未练过的方向",
    "外力矩与高速机动",
    "低重力、跑跳和装备指向",
    "构型设计与学习的边界",
]
SHORT_LABELS = LABELS[:8] + ["协同转姿与自主学习"]


def select(brief=False):
    cuts = read(WORK / "cuts.json")
    if not brief:
        return cuts, LABELS
    variants = read(WORK / "brief.json")
    index = {r["id"]: r for r in cuts + variants}
    return [index[k] for k in BRIEF], SHORT_LABELS


def sequence(cuts, labels):
    """Bind each subtitle to a visible frame. The burned captions use [start,end)."""
    import math

    head = 0
    subs = []
    chapters = []
    order = []
    for cut in cuts:
        chapter = int(cut["chapter"])
        seconds = cut["frames"] / FPS
        if not 0 < chapter <= len(labels) or cut["id"] in order or seconds <= 0:
            raise ValueError("Invalid or duplicate shot")
        if chapter == len(chapters) + 1:
            chapters.append(dict(start=head, title=labels[chapter - 1]))
        if chapter != len(chapters):
            raise ValueError("Chapters must follow the edit")
        order.append(cut["id"])
        for a, b, txt in cut["captions"]:
            i, j = head + math.ceil(a * FPS - 1e-8), head + math.ceil(b * FPS - 1e-8)
            if not (0 <= a < b <= seconds and i < j and txt.strip()) or (subs and subs[-1]["stop"] > i):
                raise ValueError("Invalid or overlapping cue")
            subs.append(dict(start=i, stop=j, caption=txt, shot=cut["id"]))
        head += cut["frames"]
        chapters[-1]["stop"] = head
    if len(chapters) != len(labels) or not subs:
        raise ValueError("Incomplete chapter list")
    return dict(frames=head, fps=FPS, chapters=chapters, order=order, subtitles=subs)


def stamp(frame, mark="."):
    ms = round(frame * 1000 / FPS)
    return f"{ms // 3600000:02}:{ms // 60000 % 60:02}:{ms // 1000 % 60:02}{mark}{ms % 1000:03}"


def captions(layout, vtt=False):
    mark = "." if vtt else ","
    out = ["WEBVTT", ""] if vtt else []
    for j, x in enumerate(layout["subtitles"], 1):
        out.extend(
            [str(j), stamp(x["start"], mark) + " --> " + stamp(x["stop"], mark), x["caption"], ""]
        )
    return "\n".join(out) + "\n"


def metadata(layout, title):
    lines = [
        ";FFMETADATA1",
        "title=" + title,
        "album=AMBAC 多体动力学研究",
        "comment=中文仿真研究片。使用合成旁白。",
    ]
    for j, item in enumerate(layout["chapters"], 1):
        lines += [
            "[CHAPTER]",
            f"TIMEBASE=1/{FPS}",
            f"START={item['start']}",
            f"END={item['stop']}",
            f"title={j:02d}  {item['title']}",
        ]
    return "\n".join(lines) + "\n"


def sources():
    original = speech.TRANSCRIPT
    try:
        entries = prepare()
        speech.TRANSCRIPT = SHEET.with_name("brief.txt")
        entries += speech.parse()
    finally:
        speech.TRANSCRIPT = original
    index = {c["id"]: c for c in entries}
    if len(index) != len(entries):
        raise ValueError("Duplicate shot key across narration sheets")
    return index


def text_script(title, layout, cuts):
    index = sources()
    lines = ["# " + title, "", "时间标记按成片计。片中使用合成中文旁白，画面为数值仿真。", ""]
    head = 0
    for cut in cuts:
        chapter = layout["chapters"][int(cut["chapter"]) - 1]
        if head == chapter["start"]:
            lines += ["## " + cut["chapter"] + "　" + chapter["title"], ""]
        lines += ["### " + stamp(head)[:8] + "　" + cut["title"], ""]
        src = index[cut["id"]]
        spoken = [x["display"] for x in src["lines"]]
        captions = [v.strip().strip("，。") for x in spoken for v in x.split("|")]
        if (
            captions != [r[2] for r in cut["captions"]]
            or src["title"] != cut["title"]
            or src["chapter"] != cut["chapter"]
            or len(spoken) != len(cut["voice"])
        ):
            raise ValueError("Caption source out of date")
        lines += ["".join(spoken).replace("|", ""), ""]
        head += cut["frames"]
    return "\n".join(lines)
