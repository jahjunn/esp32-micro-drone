"""Read-only v9 interface checks for the current single-board JLCEDA Pro export."""
import argparse
import configparser
import json
import math
import re
import shlex
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from xml.etree.ElementTree import ParseError
from zipfile import ZipFile, BadZipFile

try:
    from openpyxl import load_workbook
except ImportError:
    print("缺少 openpyxl，请执行 python -m pip install openpyxl==3.1.5", file=sys.stderr)
    sys.exit(2)

ROOT = Path(__file__).resolve().parents[1]
SIGNALS = {
    **{f"M{i}_PWM": f"PIN_MOTOR_M{i}" for i in range(1, 5)},
    "I2C_SDA": "PIN_I2C_SDA", "I2C_SCL": "PIN_I2C_SCL", "VBAT_ADC": "PIN_VBAT_ADC",
}
RESERVED = {"ARM_SW": 10, "IMU_INT": 11}
FIELDS = ("Comment", "Footprint", "Value", "Manufacturer Part", "Manufacturer",
          "Supplier Part", "Supplier")


def single(items, name):
    items = list(items)
    if len(items) != 1:
        raise ValueError(f"{name} 需要唯一一项，找到 {len(items)} 项")
    return items[0]


def unique(mapping, key, value, label):
    if not key or key in mapping:
        raise ValueError(f"{label} 缺失或重复 {key!r}")
    mapping[key] = value


def read_bom(path):
    book = load_workbook(path, read_only=True, data_only=False)
    try:
        rows = single(book.worksheets, "BOM 工作表").values
        header = next(rows, ())
        for column in ("Designator", "Quantity", *FIELDS):
            if header.count(column) != 1:
                raise ValueError(f"BOM 表头缺失或重复 {column}")
        parts = {}
        count = 0
        for line, cells in enumerate(rows, 2):
            if not any(x not in (None, "") for x in cells):
                continue
            row = dict(zip(header, cells))
            refs = [s.strip() for s in str(row["Designator"] or "").split(",")]
            if str(row["Quantity"]) != str(len(refs)):
                raise ValueError(f"BOM L{line} {refs} 数量 {row['Quantity']} 与位号数不符")
            for ref in refs:
                unique(parts, ref, {k: "" if row[k] is None else row[k] for k in FIELDS},
                       f"BOM L{line} 位号")
            count += 1
        if not parts:
            raise ValueError("BOM 为空")
        return parts, count
    finally:
        book.close()


def documents(path):
    # Scope local IDs to DOCHEAD. A record ending in ||| has no live payload.
    docs = defaultdict(dict)
    with ZipFile(path) as archive:
        name = single((n for n in archive.namelist() if n.endswith(".epru")), "工程 .epru")
        current = None
        for line, raw in enumerate(archive.read(name).decode("utf-8-sig").splitlines(), 1):
            if not raw.strip():
                continue
            header, data = raw.split("||", 1)
            meta = json.loads(header)
            kind = meta["type"]
            if kind == "DOCHEAD":
                head = json.loads(data.removesuffix("|"))
                current = defaultdict(dict)
                unique(docs[head["docType"]], head["uuid"], current, "文档 UUID")
            elif kind in {"COMPONENT", "ATTR", "META", "PAD_NET", "PAD", "PIN", "LINE", "WIRE"} and data != "|":
                if current is None:
                    raise ValueError(f".epru L{line} 缺少 DOCHEAD")
                unique(current[kind], meta["id"], json.loads(data.removesuffix("|")), f".epru L{line}")
    return docs


def attributes(doc):
    grouped = defaultdict(dict)
    for attr in doc["ATTR"].values():
        if attr.get("parentId") and attr["value"] is not None:
            unique(grouped[attr["parentId"]], attr["key"], attr["value"], "器件属性")
    return grouped


def parts(doc, devices, pcb=False):
    attrs = attributes(doc)
    result = {}
    for uid, component in doc["COMPONENT"].items():
        fields = component.get("attrs", {}) | attrs[uid]
        defaults = devices[fields["Device"]]["META"]["META"]["attributes"]
        # Exclude schematic power symbols and the drawing frame.
        if not pcb and "Designator" not in fields and "Add into BOM" not in defaults:
            continue
        ref = fields["Designator"]
        unique(result, ref, defaults | fields | {"id": uid}, "工程位号")
    return result


def read_project(path):
    docs = documents(path)
    pcb = single(docs["PCB"].values(), "PCB")
    page = single(docs["SCH_PAGE"].values(), "原理图页")
    schematic = parts(page, docs["DEVICE"])
    board = parts(pcb, docs["DEVICE"], pcb=True)
    pads = {}
    for ref, component in board.items():
        footprint = docs["FOOTPRINT"][component["Footprint"]]
        for pad_id, pad in footprint["PAD"].items():
            unique(pads, (component["id"], pad_id), f"{ref}.{pad['num']}", "封装焊盘")
    nets = defaultdict(set)
    assigned = {}
    for key, row in pcb["PAD_NET"].items():
        _, owner, number, pad_id = json.loads(key)
        label = pads.pop((owner, pad_id))
        if label.split(".")[-1] != number:
            raise ValueError(f"PAD_NET {label} 与封装脚号 {number} 不符")
        unique(assigned, label, row["padNet"], "PCB 焊盘")
        nets[row["padNet"]].add(label)
    if pads:
        raise ValueError(f"缺少 PAD_NET {sorted(pads.values())}")
    pins = {}
    symbol = docs["SYMBOL"][schematic["U32"]["Symbol"]]
    for pin in attributes(symbol).values():
        if "Pin Number" in pin:
            unique(pins, "U32." + pin["Pin Number"], pin["Pin Name"], "U32 引脚")
    return docs, schematic, board, nets, pins


def compare_parts(docs, schematic, board, bom, errors):
    for ref in sorted(schematic.keys() | board.keys() | bom.keys()):
        missing = [label for label, table in (("原理图", schematic), ("PCB", board), ("BOM", bom))
                   if ref not in table]
        if missing:
            errors.append(f"{ref} 缺少 {'/'.join(missing)} 记录")
            continue
        sch, pcb = schematic[ref], board[ref]
        for key in ("Device", "Unique ID", "Footprint", "Symbol"):
            if sch[key] != pcb[key]:
                errors.append(f"{ref} 原理图与 PCB 的 {key} 不一致")
        if sch["Add into BOM"] != "yes" or sch["Convert to PCB"] != "yes":
            errors.append(f"{ref} 被排除在 BOM 或 PCB 之外")
        expected = dict(sch)
        expected["Footprint"] = docs["FOOTPRINT"][sch["Footprint"]]["META"]["META"]["title"]
        expected["Comment"] = re.sub(r"=\{([^}]+)\}", lambda m: sch[m[1]], sch["Name"])
        for key in FIELDS:
            value = expected.get(key, "")
            if bom[ref][key] != value:
                errors.append(f"{ref} {key} 工程={value!r} BOM={bom[ref][key]!r}")
            if key in ("Value", "Manufacturer Part", "Supplier Part") and pcb.get(key, "") != value:
                errors.append(f"{ref} {key} 原理图={value!r} PCB={pcb.get(key)!r}")


def compare_wires(docs, schematic, nets, errors):
    """Match explicit wire labels at pin endpoints, not arbitrary line crossings."""
    page = single(docs["SCH_PAGE"].values(), "原理图页")
    attrs = attributes(page)
    points = defaultdict(set)
    for line in page["LINE"].values():
        group = line.get("lineGroup")
        name = attrs[group].get("NET") if group in page["WIRE"] else None
        if name:
            for end in ("start", "end"):
                points[line[end + "X"], line[end + "Y"]].add(name)

    observed = defaultdict(set)
    for ref, part in schematic.items():
        placement = page["COMPONENT"][part["id"]]
        symbol = docs["SYMBOL"][part["Symbol"]]
        pin_attrs = attributes(symbol)
        angle = placement["rotation"]
        if placement["isMirror"] or angle % 90:
            raise ValueError(f"{ref} 不支持镜像或非直角原理图符号")
        for uid, pin in symbol["PIN"].items():
            if pin["partId"] != placement["partId"]:
                continue
            x, y = pin["x"], pin["y"]
            # In this export, positive rotation maps (x, y) to (y, -x).
            for _ in range(int(angle % 360 / 90)):
                x, y = y, -x
            point = (placement["x"] + x, placement["y"] + y)
            for name in points.get(point, ()):
                observed[name].add(f"{ref}.{pin_attrs[uid]['Pin Number']}")

    required = set(SIGNALS) | set(RESERVED) | {"VBAT", "RX0", "TX0"}
    required.update(f"M{i}_DRAIN" for i in range(1, 5))
    for name in sorted(required | observed.keys()):
        sch, pcb = observed[name], nets.get(name, set())
        if not sch or sch != pcb:
            errors.append(f"{name} 原理图与 PCB 端点不符，仅原理图 {sorted(sch - pcb)}，仅 PCB {sorted(pcb - sch)}")
    print(f"原理图显式命名网络 {len(observed)} 个")


def check_nets(nets, pins, errors):
    def exact(net, expected):
        actual = nets.get(net, set())
        if actual != expected:
            errors.append(f"{net} 缺少 {sorted(expected - actual)}，多出 {sorted(actual - expected)}")

    def joined(*labels):
        # Internal nets have generated names that can change between exports.
        if not any(name and pads == set(labels) for name, pads in nets.items()):
            errors.append(f"应独立同网 {' '.join(labels)}")

    def gpio(label):
        match = single(re.findall(r"\bGPIO(\d+)\b", pins[label]), f"{label} 的 GPIO")
        return int(match)

    u32 = {p for pads in nets.values() for p in pads if p.startswith("U32.")}
    if u32 != pins.keys():
        raise ValueError(f"U32 封装与符号脚号不一致 {sorted(u32 ^ pins.keys())}")
    endpoints = {"I2C_SDA": {"P1.4", "P2.4"}, "I2C_SCL": {"P1.3", "P2.3"},
                 "VBAT_ADC": {"R3.2", "R4.2", "C10.2", "D7.1"},
                 "ARM_SW": set(), "IMU_INT": {"P1.8"}}
    for i in range(1, 5):
        endpoints[f"M{i}_PWM"] = {f"R_G{i}.1"}
        joined(f"R_G{i}.2", f"R_PD{i}.2", f"Q{i}.1")
        exact(f"M{i}_DRAIN", {f"Q{i}.3", f"H{i}.2", f"D{i + 2}.2"})
    mapping = {}
    for net, loads in endpoints.items():
        sources = nets.get(net, set()) & u32
        if len(sources) != 1:
            errors.append(f"{net} 应连接一个 U32 焊盘，实际 {sorted(sources)}")
            continue
        exact(net, sources | loads)
        pin = next(iter(sources))
        number = gpio(pin)
        mapping[net] = (pin, number)
        if net in RESERVED and number != RESERVED[net]:
            errors.append(f"{net} {pin} GPIO{number} 与 v9 预留 GPIO{RESERVED[net]} 不符")
    if len({g for _, g in mapping.values()}) != len(mapping):
        errors.append("U32 多个信号使用相同 GPIO")
    rgb = single((gpio(p) for p in pins if "RGB LED" in pins[p]), "U32 RGB LED")
    if rgb in {g for _, g in mapping.values()}:
        errors.append(f"U32 RGB GPIO{rgb} 与接口冲突")
    for label in ("P1.5", "P1.6", "P2.5"):
        if label not in nets.get("", set()):
            errors.append(f"{label} 按 v9 应为空脚")

    # v9 power and sense connections, including the four motor stages.
    joined("R1.1", "R2.1", "U1.3")
    joined("U1.1", "L1.1", "D1.2")
    rails = {
        "VBAT": "J1.1 C1.1 C2.2 C3.1 L1.2 U1.4 U1.5 R3.1",
        "+5V": "D1.1 R1.2 C5.2 C6.2 P1.1",
        "3V3": "C8.2 C9.2 P2.1",
        "GND": "J1.2 C1.2 C2.1 C3.2 C5.1 C6.1 C8.1 C9.1 C10.1 D7.2 U1.2 R2.2 R4.1 P1.2 P1.7 P2.2",
    }
    for net, labels in rails.items():
        expected = set(labels.split())
        if net == "VBAT":
            expected.update(f"{part}.1" for part in ("H1", "H2", "H3", "H4", "D3", "D4", "D5", "D6"))
        if net == "GND":
            for i in range(1, 5):
                expected.update((f"Q{i}.2", f"R_PD{i}.1"))
        name = {"+5V": "5V", "GND": "G"}.get(net, net)
        expected.update(p for p in pins if pins[p] == name)
        exact(net, expected)
    return mapping, rgb


def ohms(value):
    match = re.fullmatch(r"(\d+(?:\.\d+)?)\s*([kKM]?)Ω", value)
    if not match or float(match[1]) <= 0:
        raise ValueError(f"不能识别分压阻值 {value!r}")
    return float(match[1]) * {"": 1, "k": 1000, "K": 1000, "M": 1000000}[match[2]]


def macros(firmware, flags):
    # Only forward the project's literal -D flags and C++ standard, never a shell command.
    args = shlex.split(flags)
    allowed = re.compile(r"-std=gnu\+\+\d+|-D\w+(?:=[\w.]+)?")
    if any(not allowed.fullmatch(s) for s in args):
        raise ValueError(f"未支持的 build_flags，请复核 {flags}")
    result = subprocess.run(["g++", "-E", "-dM", "-Werror", "-x", "c++", *args,
                             "-include", "config.h", "-"], cwd=firmware / "src",
                            input=b"", capture_output=True, timeout=15)
    if result.returncode:
        raise ValueError(result.stderr.decode("utf-8", "replace").strip())
    return dict(re.findall(r"^#define (\w+) ([^\r\n]+)", result.stdout.decode(), re.M))


def check_firmware(firmware, mapping, rgb, bom, errors):
    ini = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=(";",))
    with (firmware / "platformio.ini").open(encoding="utf-8-sig") as stream:
        ini.read_file(stream)
    default = ini["platformio"]["default_envs"]
    model = bom["U32"]["Manufacturer Part"]
    match = re.fullmatch(r"ESP32-S3-DEVKITC-1U?-(N8|N16R8)", model)
    if not match:
        raise ValueError(f"未支持的 U32 型号 {model}")
    target = "esp32-s3-devkitc-1" + ("-n8" if match[1] == "N8" else "")
    if default not in ("esp32-s3-devkitc-1", "esp32-s3-devkitc-1-n8"):
        errors.append(f"未知默认环境 {default}")
    print(f"U32 {model}，封装 {bom['U32']['Footprint']}，请核对实物排距与天线")
    if default != target:
        print(f"[提示] 默认环境 {default} 与 BOM 不同，本板请显式选择 -e {target}")
    ratio = 1 + ohms(bom["R3"]["Value"]) / ohms(bom["R4"]["Value"])
    for net, (pad, pin) in mapping.items():
        print(f"  {net:10} {pad:7} GPIO{pin:<2}  {SIGNALS.get(net, '预留')}")
    for name, size in (("esp32-s3-devkitc-1", 16), ("esp32-s3-devkitc-1-n8", 8)):
        env = ini[f"env:{name}"]
        flags = env["build_flags"].replace("${env.build_flags}", ini["env"]["build_flags"])
        defines = macros(firmware, re.sub(r"-D\s+", "-D", flags))
        expected_build = "N8" if size == 8 else "N16R8"
        if defines.get("UAV_BUILD_TARGET") != f'"{expected_build}"':
            errors.append(f"{name} UAV_BUILD_TARGET 应为 {expected_build}")
        if (env.get("board", ini["env"]["board"]) != "esp32-s3-devkitc-1" or
                env["board_upload.flash_size"] != f"{size}MB" or
                env["board_build.partitions"] != f"default_{size}MB.csv" or
                ("BOARD_HAS_PSRAM" in defines) != (size == 16)):
            errors.append(f"{name} 主控、Flash、分区或 PSRAM 配置与预期不符")
        for net, macro in SIGNALS.items():
            actual = int(defines[macro], 0)
            if net in mapping and actual != mapping[net][1]:
                pad, pin = mapping[net]
                errors.append(f"{name} {net} {pad} GPIO{pin}，固件 {macro}={actual}")
        led = int(defines["PIN_STATUS_LED"], 0)
        if name == target and led != rgb:
            errors.append(f"{name} PIN_STATUS_LED={led}，U32 符号 RGB LED 为 GPIO{rgb}")
        if led in {g for _, g in mapping.values()}:
            errors.append(f"{name} PIN_STATUS_LED={led} 与接口冲突")
        scale = float(defines["VBAT_DIVIDER_RATIO"].rstrip("fF"))
        message = f"{name} VBAT_DIVIDER_RATIO={scale}，R3/R4 标称倍率 {ratio:g}"
        # 与 [BOARD] 的三位小数一致。保留 1.900 负例，偏差达 5% 必须排查。
        if not math.isfinite(scale) or not ratio * 0.95 < round(scale, 3) < ratio * 1.05:
            errors.append(message)
        elif not math.isclose(scale, ratio, rel_tol=1e-6):
            print(f"[提示] {message}，请核对万用表校准记录")
        if int(defines["MPU6050_I2C_ADDR"], 0) != 0x68:
            errors.append(f"{name} P1.7 接地，v9 预期 MPU6050_I2C_ADDR=0x68")
        print(f"  {name} RGB={led} IMU_CW={defines['MPU6050_MOUNT_CW_DEG']} VBAT倍率={scale:g}")


def check(current, firmware):
    project = single(current.glob("*.epro2"), "当前工程")
    xlsx = single((p for p in current.glob("*.xlsx") if not p.name.startswith("~$")), "当前 BOM")
    print(f"读取 {project.name} / {xlsx.name}")
    docs, schematic, board, nets, pins = read_project(project)
    bom, rows = read_bom(xlsx)
    print(f"原理图 {len(schematic)} 个位号，PCB {len(board)} 个位号，"
          f"BOM {rows} 行 / {len(bom)} 个位号，焊盘 {sum(map(len, nets.values()))} 个")
    errors = []
    compare_parts(docs, schematic, board, bom, errors)
    compare_wires(docs, schematic, nets, errors)
    mapping, rgb = check_nets(nets, pins, errors)
    if {"R3", "R4", "U32"} <= bom.keys():
        check_firmware(firmware, mapping, rgb, bom, errors)
    else:
        errors.append("缺少关键 BOM 位号，未进行固件比对")
    return errors


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--current", type=Path, default=ROOT / "hardware/current", help="工程和 BOM 目录")
    cli.add_argument("--firmware", type=Path, default=ROOT / "firmware", help="含 platformio.ini 和 src 的目录")
    args = cli.parse_args()
    try:
        errors = check(args.current, args.firmware)
    except (OSError, ValueError, KeyError, TypeError, BadZipFile, ParseError, configparser.Error,
            subprocess.TimeoutExpired) as exc:
        print(f"[FAIL] 输入文件、格式或工具异常 {exc}", file=sys.stderr)
        return 2
    for error in errors:
        print(f"[差异] {error}")
    if errors:
        print(f"[FAIL] 共 {len(errors)} 项差异")
        return 1
    print("[PASS] v9 静态接口检查通过。实际板型、IMU 朝向、焊接与电气性能需另行核对。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
