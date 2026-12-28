"""Build a mesh-free dimensional workbook from the checked SI records.

Optional export dependency: openpyxl 3.1.5. The numerical runs do not read it.
"""

import csv
import json
from datetime import datetime
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from openpyxl import Workbook, load_workbook
from openpyxl.styles import Alignment, Font, PatternFill
from openpyxl.utils import get_column_letter as col
from openpyxl.worksheet.dimensions import ColumnDimension
from openpyxl.worksheet.hyperlink import Hyperlink

BASE = Path(__file__).resolve().parents[1] / "results/twin/profiles"
SOURCES = dict(bandai="万代刊载", compilation="规格汇编", proxy="经典型借值")
LABELS = dict(
    rx78="RX-78-02",
    zaku="MS-06S",
    ball="RB-79 铁球",
    zeong="MSN-02 吉翁号",
    oggo="MP-02A 收臂",
    oggo_deployed="MP-02A 展臂",
    ball_slanted="RB-79 斜喷",
)
VARIANTS = dict(
    nominal="基准",
    alternate="推力备选",
    slanted="背喷斜置",
    deployed="展臂",
    feed05="姿控 5%",
    feed15="姿控 15%",
)
NAVY = "16334A"
BLUE = "156295"
TEAL = "076F74"
GOLD = "94511D"
INK = "233D4C"
MINT = "E4F5F2"
PALE = "F1F6F9"
# Fixed date for this data release.
STAMP = datetime(2026, 12, 27)


def read(path):
    return json.loads((BASE / path).read_text())


def csv_rows(path):
    with (BASE / path).open() as f:
        return list(csv.DictReader(f))


def numbers(row, keys):
    return [float(row[k]) if row[k] else None for k in keys.split()]


def cellstyle(c, fill, color=INK, *, size=10, bold=False, link=False, wrap=False, align="left"):
    c.font = Font(
        name="Microsoft YaHei", size=size, bold=bold, color=color, underline="single" if link else None
    )
    c.fill = PatternFill("solid", fgColor=fill)
    c.alignment = Alignment(
        vertical="center", horizontal=align, indent=1 if align != "center" else 0, wrap_text=wrap
    )


def sheet(book, title, subtitle, cols, items, *, height=25, wrap=(), freeze=1):
    page = book.create_sheet(title)
    n = len(cols)
    page.sheet_view.showGridLines = False
    page.sheet_view.zoomScale = 85
    page.sheet_properties.pageSetUpPr.fitToPage = True
    page.sheet_properties.tabColor = TEAL if len(book.worksheets) < 5 else BLUE
    page.page_setup.orientation = "landscape"
    page.page_setup.paperSize = page.PAPERSIZE_A3
    page.page_setup.fitToHeight = 0
    page.page_setup.fitToWidth = 1
    page.print_title_rows = "1:4"
    page.oddFooter.center.text = "AMBAC    /    " + title + "    /    &P"
    end = min(n, 9)
    for i, text, bg, fg, sz, ht in (
        (1, "AMBAC     /     五机标定                        " + title, NAVY, "FFFFFF", 16, 35),
        (2, subtitle, PALE, INK, 10, 39),
    ):
        page.merge_cells(start_row=i, start_column=1, end_row=i, end_column=end)
        cell = page.cell(i, 1, text)
        cellstyle(cell, bg, fg, size=sz, bold=i == 1, wrap=True)
        page.row_dimensions[i].height = ht
    page.row_dimensions[3].height = 23
    page.row_dimensions[4].height = 31
    for j, (header, width, *_) in enumerate(cols, 1):
        page.column_dimensions[col(j)] = ColumnDimension(page, index=col(j), width=width)
        cellstyle(page.cell(4, j, header), TEAL if j != 1 else NAVY, "FFFFFF", bold=True, wrap=True)
    for i, row in enumerate(items, 5):
        if len(row) != n:
            raise ValueError((title, i, n, len(row)))
        page.row_dimensions[i].height = height
        for j, data in enumerate(row, 1):
            url = None
            if isinstance(data, tuple):
                data, url = data
            c = page.cell(i, j, data)
            is_number = isinstance(data, (int, float))
            if url:
                c.hyperlink = url
            fill = "FFFFFF" if i % 2 else PALE
            fg = BLUE if url else INK
            if data == "万代刊载":
                fill, fg = MINT, TEAL
            elif data in ("经典型借值", "规格汇编", "线稿估算", "未标姿势"):
                fill, fg = "FFF2DF", GOLD
            cellstyle(
                c,
                fill,
                fg,
                link=bool(url),
                bold=j == 1 or bool(url),
                align="right" if is_number else "left",
                wrap=j in wrap,
            )
            if is_number:
                c.number_format = cols[j - 1][2] if len(cols[j - 1]) > 2 else "#,##0.000"
    page.freeze_panes = col(freeze + 1) + "5"
    page.auto_filter.ref = f"A4:{col(n)}{page.max_row}"
    page.print_area = f"A1:{col(n)}{page.max_row}"
    return page


def generate():
    wb = Workbook()
    wb.remove(wb.active)
    wb.properties.title = "AMBAC 五机尺寸、构型与机动结果"
    wb.properties.creator = "AMBAC"
    wb.properties.created = wb.properties.modified = STAMP
    catalog = read("catalog.json")
    dimensions = csv_rows("dimensions.csv")
    primary = list(catalog) + ["oggo_deployed"]
    rigs = {k: read(("variants/" if k == "oggo_deployed" else "") + k + "/rig.json") for k in primary}
    d = [(s, 16, "0.0") for s in ["长 m", "宽 m", "高 m"]]
    sheet(
        wb,
        "机设标尺",
        "蓝色下划线可查原文。长或宽留空表示没有采用对应的官方尺寸。两台人形按头盔顶计。食人魔盒面没有注明姿势，采用收臂解释。",
        [
            ("研究对象", 23),
            ("选用版本", 29),
            ("尺寸口径", 17),
            *d,
            ("尺寸出处", 20),
            ("比例依据", 18),
            ("定标约定与限制", 63),
        ],
        [
            [
                v["title"],
                v["version"],
                v["datum"],
                v.get("length_m"),
                v.get("width_m"),
                v["height_m"],
                ("万代包装" if k == "oggo" else "万代说明书", v["height_source"]),
                ("对照图", v["drawing"]),
                v["note"],
            ]
            for k, v in catalog.items()
        ],
        height=51,
        wrap=(2, 9),
    )
    sheet(
        wb,
        "质量与推力",
        "不能直接把全备和本体的质量差算作燃料。质量拆分、保持力矩、喷口分配与供给占比均为假设。默认姿控总管占 10%。所有外部资料链接保留具体版本。",
        [
            ("机体", 23),
            ("本体 t", 15, "0.0"),
            ("全备 t", 15, "0.0"),
            ("质量口径", 18),
            ("质量出处", 17),
            ("总推力 kgf", 18, "#,##0"),
            ("推力口径", 18),
            ("推力出处", 17),
            ("基准总推 N", 20, "#,##0.0"),
            ("供给说明", 63),
        ],
        [
            [
                LABELS[k],
                v["dry_kg"] / 1e3,
                v["gross_kg"] / 1e3,
                SOURCES[v["mass_kind"]],
                ("查质量", v["mass_source"]),
                v["thrust_kgf"],
                SOURCES[v["thrust_kind"]],
                ("查推力", v["thrust_source"]),
                rigs[k]["budgets"]["total_N"],
                v["propulsion"],
            ]
            for k, v in catalog.items()
        ],
        wrap=(10,),
        height=55,
    )
    sheet(
        wb,
        "比例估读",
        "各图的像素坐标只适用于记录的图页与裁切。线稿中看不见的转轴按几何中心近似。不使用套件的限位或材质密度。",
        [("机体", 23), ("依据", 19), ("图中量取方法", 83), ("原版资料能确认什么", 60)],
        [
            [LABELS[k], ("线稿估算", v["drawing"]), v["estimate"], v["evidence"]]
            for k, v in catalog.items()
        ],
        height=82,
        wrap=(3, 4),
    )
    xyz = [(a + " m", 16) for a in "XYZ"]
    sheet(
        wb,
        "刚体包络",
        "包围盒只含简化的主体与肢段。与外观文件中的武器、天线、喷口标记分开。零位用于尺寸复核，准备姿势用于数值试飞。展臂构型独立计算。",
        [
            ("构型", 23),
            ("姿势", 16),
            ("包络长 m", 16),
            ("包络宽 m", 16),
            ("包络高 m", 16),
            ("最低 Z m", 16),
            ("质心 X m", 16),
            ("质心 Y m", 16),
            ("质心 Z m", 16),
            ("轴数", 12, "0"),
            ("喷口数", 13, "0"),
        ],
        [
            [
                LABELS[a["key"]],
                "零位" if a["pose"] == "datum" else "准备姿势",
                *numbers(
                    a,
                    "model_x_m model_y_m model_z_m bottom_z_m com_x_m com_y_m com_z_m joint_count nozzle_count",
                ),
            ]
            for a in dimensions
        ],
    )
    coord = csv_rows("coordinates.csv")
    for kind, title in (("joint", "关节中心"), ("force", "喷口坐标")):
        fields = [
            ("构型", 23),
            ("姿势", 16),
            ("标识", 29),
            ("所属构件", 31),
            *xyz,
            ("距底面 m", 17),
            *((a + " 分量", 14, "0.00000") for a in "XYZ"),
        ]
        info = "轴向和位置都在固定基座系下，+X 前、+Y 左、+Z 上。零位和准备姿势分列。"
        if kind == "joint":
            fields += [
                ("关节角 °", 16),
                ("下限 °", 15),
                ("上限 °", 15),
                ("最大力矩 N·m", 22, "#,##0"),
                ("速度 rad/s", 18),
            ]
            info += "关节轴为正旋转方向。所有限位和驱动能力为工程假设。"
        else:
            fields += [("分组", 16), ("单阀上限 N", 19, "#,##0.0")]
            info += "轴向表示反力，排气方向与其相反。单阀上限还受总管和遮挡限制。"
        data = []
        for a in coord:
            if a["kind"] != kind:
                continue
            row = [
                LABELS[a["key"]],
                "零位" if a["pose"] == "datum" else "准备姿势",
                a["name"],
                a["link"],
                *numbers(a, "x_m y_m z_m above_bottom_m axis_x axis_y axis_z"),
            ]
            if kind == "joint":
                j = next(t for t in rigs[a["key"]]["joints"] if t["name"] == a["name"])
                row.extend([float(a["angle_deg"]), *j["limits_deg"], j["effort_Nm"], j["speed_rad_s"]])
            else:
                row.extend([a["group"], float(a["limit_N"])])
            data.append(row)
        sheet(wb, title, info, fields, data, freeze=3)
    links, boxes = [], []
    for key, rig in rigs.items():
        for link, item in rig["links"].items():
            I = item["inertia"]
            links.append(
                [
                    LABELS[key],
                    link,
                    item["mass"],
                    *item["com"],
                    I[0][0],
                    I[1][1],
                    I[2][2],
                    I[0][1],
                    I[0][2],
                    I[1][2],
                ]
            )
            for i, b in enumerate(item["boxes"], 1):
                boxes.append([LABELS[key], link, i, b["mass"], *b["center"], *b["size"]])
        if abs(sum(t["mass"] for t in rig["links"].values()) - rig["spec"]["gross_kg"]) > 1e-5:
            raise ArithmeticError(key)
    sheet(
        wb,
        "质量与惯量",
        "各构件以自身参考系表示，位置为局部质心。惯量张量关于该构件的质心，单位 kg·m²。这里保留完整对称张量的六个独立元素。质量分配随构型设定。",
        [
            ("构型", 23),
            ("构件", 31),
            ("质量 kg", 19),
            *xyz,
            *[(x, 20) for x in ("Ixx", "Iyy", "Izz", "Ixy", "Ixz", "Iyz")],
        ],
        links,
        freeze=2,
    )
    sheet(
        wb,
        "几何分件",
        "近似长方体相对所属构件的中心与完整边长。忽略装饰。轴套等无实体盒的中间连杆保留在质量与惯量表中。手持装备单列于早期对照，不叠加在本组。",
        [
            ("构型", 23),
            ("构件", 30),
            ("件号", 12, "0"),
            ("质量 kg", 17),
            *xyz,
            ("X 长 m", 15),
            ("Y 宽 m", 15),
            ("Z 高 m", 15),
        ],
        boxes,
        freeze=2,
    )
    intensity = [
        ("最弱", 14),
        ("面积均值", 16),
        ("最强", 14),
        ("前", 14),
        ("左", 14),
        ("上", 14),
        ("后", 14),
        ("右", 14),
        ("下", 14),
    ]
    data = []
    for a in csv_rows("fields.csv"):
        label = LABELS["oggo_deployed"] if a["pose"] == "deployed" else LABELS[a["key"]]
        data.append(
            [
                label,
                VARIANTS[a["pose"]],
                float(a["feed_fraction"]),
                *numbers(
                    a,
                    "min_m_s2 mean_m_s2 max_m_s2 forward_m_s2 left_m_s2 up_m_s2 back_m_s2 right_m_s2 down_m_s2",
                ),
            ]
        )
    sheet(
        wb,
        "平移能力",
        "m/s²。锁定关节，允许大喷口预转 0.5 秒。每组 10,242 个方向，合力矩为零。额外对照仅更改所列假设。最强方向可能与机体正前方不同。",
        [("构型", 23), ("变化", 18), ("姿控额度", 17, "0%"), *intensity],
        data,
        freeze=2,
    )
    durations = read("attitude/summary.json")["rows"]
    names = dict(open="纯关节留姿", closed="纯关节复位", rcs="锁臂姿控")
    sheet(
        wb,
        "转向与停姿",
        "按最短旋转角计。时间包含必要的反馈修正，不含断控漂浮的 2 秒。角度误差与残余角速度取漂浮全过程的最大值。百分数为整段距最近关节限位的最小余量。",
        [
            ("构型", 23),
            ("目标", 20),
            ("控制", 19),
            ("合成角 °", 17),
            ("用时 s", 15),
            ("耗剂 kg", 17),
            ("正功 kJ", 17),
            ("闭环次数", 15, "0"),
            ("最小余量", 16, "0.0%"),
            ("终姿改变量 °", 20),
            ("最大误差 °", 19, "0.00E+00"),
            ("残速 °/s", 19, "0.00E+00"),
            ("最小净空 m", 18),
        ],
        [
            [
                LABELS[a["key"]],
                a["label"],
                names[a["mode"]],
                *[
                    a[k]
                    for k in (
                        "angle_deg",
                        "total_s",
                        "fuel_kg",
                        "work_kJ",
                        "cycles",
                        "reserve",
                        "endpoint_change_deg",
                        "target_error_deg",
                        "hold_rate_deg_s",
                        "clearance_m",
                    )
                ],
            ]
            for a in durations
        ],
        freeze=2,
    )
    sheet(
        wb,
        "连续变向",
        "同一时刻退至 60 m，速度均为向后 24 m/s。改变推力方向并滚转，最后 2 秒保持配平推力，25.2 s 关机。半径必须结合当时速度解读。等效耗剂按比冲 220 s 换算。",
        [
            ("构型", 23),
            ("用时 s", 15),
            ("末速 m/s", 18),
            ("最小半径 m", 17),
            ("当时速率 m/s", 20),
            ("耗剂 kg", 16),
            ("正功 kJ", 16),
            ("后仰角 °", 16),
            ("主推开度 %", 19),
            ("腿推开度 %", 19),
            ("末段 m/s²", 19),
        ],
        [
            [
                LABELS[a["id"]],
                *numbers(
                    a,
                    "total_s final_speed_m_s min_radius_m radius_speed_m_s fuel_kg work_kJ tilt_deg main_pct leg_pct axial_accel_m_s2",
                ),
            ]
            for a in csv_rows("departures/summary.csv")
            if a["resolution"] == "1"
        ],
    )
    for idx, page in enumerate(wb.worksheets):
        for j, (target, title) in enumerate(
            (
                (wb.worksheets[0], "机设标尺"),
                (wb.worksheets[idx - 1], "上一表"),
                (wb.worksheets[(idx + 1) % len(wb.worksheets)], "下一表"),
            ),
            1,
        ):
            c = page.cell(3, j, title)
            c.hyperlink = Hyperlink(ref=c.coordinate, location=f"'{target.title}'!A1", display=title)
            cellstyle(c, "FFFFFF", BLUE, size=9, link=True)
    return wb


def build():
    output = BASE / "AMBAC-five.xlsx"
    tmp = output.with_suffix(".tmp.xlsx")
    book = generate()
    book.save(tmp)
    # Re-exporting the same data should leave downstream checksums stable.
    with ZipFile(tmp) as src, ZipFile(output, "w") as dest:
        for part in src.namelist():
            data = src.read(part)
            if part == "docProps/core.xml":
                import re

                data = re.sub(
                    b"<dcterms:modified[^>]*>[^<]+",
                    lambda m: m[0].split(b">")[0] + b">" + STAMP.isoformat().encode() + b"Z",
                    data,
                )
            dest.writestr(ZipInfo(part, STAMP.timetuple()[:6]), data, compress_type=ZIP_DEFLATED)
    tmp.unlink()
    checked = load_workbook(output)
    counts = {}
    for src, dst in zip(book.worksheets, checked.worksheets, strict=True):
        assert (
            dst.title == src.title
            and dst.max_row == src.max_row
            and dst.auto_filter.ref == src.auto_filter.ref
        )
        for a, b in zip(src.iter_rows(min_row=5), dst.iter_rows(min_row=5), strict=True):
            for u, v in zip(a, b, strict=True):
                if isinstance(u.value, (int, float)):
                    assert abs(u.value - v.value) < 1.0e-12 * max(1, abs(u.value))
                else:
                    assert u.value == v.value
                if u.hyperlink:
                    assert u.hyperlink.target == v.hyperlink.target
        counts[src.title] = src.max_row - 4
    assert counts["关节中心"] + counts["喷口坐标"] == 490
    print(output, counts)


if __name__ == "__main__":
    build()
