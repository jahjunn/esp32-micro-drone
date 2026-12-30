"""Negative controls for check_interfaces.py. Mutate temporary copies only."""
import io
import json
import re
import shutil
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from zipfile import ZipFile

from check_interfaces import ROOT, check, load_workbook, read_project, single


class InterfaceTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)
        current = ROOT / "hardware/current"
        self.project = self.path / "test.epro2"
        self.bom = self.path / "test.xlsx"
        shutil.copyfile(single(current.glob("*.epro2"), "工程"), self.project)
        shutil.copyfile(single((p for p in current.glob("*.xlsx") if not p.name.startswith("~$")), "BOM"),
                        self.bom)
        (self.path / "src").mkdir()
        for name in ("platformio.ini", "src/config.h"):
            shutil.copyfile(ROOT / "firmware" / name, self.path / name)

    def differences(self):
        with redirect_stdout(io.StringIO()):
            return "\n".join(check(self.path, self.path))

    def edit_bom(self, ref, **changes):
        book = load_workbook(self.bom)
        rows = iter(book.active.rows)
        header = [cell.value for cell in next(rows)]
        for cells in rows:
            if ref in (cells[header.index("Designator")].value or "").split(","):
                for key, value in changes.items():
                    cells[header.index(key)].value = value
                book.save(self.bom)
                book.close()
                return
        self.fail(ref)

    def reroute(self, changes):
        _, _, board, _, _ = read_project(self.project)
        targets = {(board[ref]["id"], pin): net for (ref, pin), net in changes.items()}
        with ZipFile(self.project) as archive:
            name = single((n for n in archive.namelist() if n.endswith(".epru")), "epru")
            lines = archive.read(name).decode().splitlines()
        for i, line in enumerate(lines):
            header, data = line.split("||", 1)
            record = json.loads(header)
            if record["type"] == "PAD_NET" and data != "|":
                _, uid, number, _ = json.loads(record["id"])
                if (uid, number) in targets:
                    payload = json.loads(data.removesuffix("|"))
                    payload["padNet"] = targets.pop((uid, number))
                    lines[i] = header + "||" + json.dumps(payload) + "|"
        self.assertFalse(targets)
        with ZipFile(self.project, "w") as archive:
            archive.writestr(name, "\n".join(lines))

    def define(self, key, value):
        header = self.path / "src/config.h"
        text, count = re.subn(rf"(?m)^#define\s+{key}\s+\S+", f"#define {key} {value}",
                              header.read_text(encoding="utf-8"))
        self.assertEqual(count, 1)
        header.write_text(text, encoding="utf-8")

    def test_current_and_ignored_excel_lock(self):
        (self.path / "~$test.xlsx").touch()
        self.assertEqual(self.differences(), "")

    def test_ambiguous_input(self):
        (self.path / "old.epro2").touch()
        with self.assertRaisesRegex(ValueError, "唯一"):
            self.differences()

    def test_bom_quantity(self):
        self.edit_bom("Q1", Quantity=3)
        with self.assertRaisesRegex(ValueError, "数量"):
            self.differences()

    def test_duplicate_ref(self):
        self.edit_bom("Q1", Designator="Q1,Q2,Q3,Q3")
        with self.assertRaisesRegex(ValueError, "重复"):
            self.differences()

    def test_missing_ref_and_wrong_parts(self):
        self.edit_bom("Q1", Designator="Q1,Q2,Q3", Quantity=3)
        self.edit_bom("D7", Footprint="SMA", **{"Supplier Part": "C0"})
        errors = self.differences()
        for msg in ("Q4 缺少 BOM", "D7 Footprint", "D7 Supplier Part"):
            self.assertIn(msg, errors)

    def test_gpio_and_ratio(self):
        self.define("PIN_MOTOR_M3", "3")
        self.define("VBAT_DIVIDER_RATIO", "1.9f")
        errors = self.differences()
        self.assertIn("M3_PWM U32.6 GPIO6，固件 PIN_MOTOR_M3=3", errors)
        self.assertIn("VBAT_DIVIDER_RATIO=1.9", errors)

    def test_calibrated_divider(self):
        self.define("VBAT_DIVIDER_RATIO", "2.02f")
        log = io.StringIO()
        with redirect_stdout(log):
            self.assertEqual(check(self.path, self.path), [])
        self.assertRegex(log.getvalue(), r"\[提示\].*2\.02.*标称倍率 2")
        for scale in ("1.50f", "2.1f", "NAN"):
            with self.subTest(scale=scale):
                self.define("VBAT_DIVIDER_RATIO", scale)
                self.assertIn("VBAT_DIVIDER_RATIO", self.differences())

    def test_board_label(self):
        header = self.path / "src/config.h"
        header.write_text(header.read_text(encoding="utf-8").replace('"N8"', '"N16R8"'), encoding="utf-8")
        self.assertIn("-n8 UAV_BUILD_TARGET", self.differences())

    def test_divider_from_bom(self):
        self.edit_bom("R3", Designator="R4", Quantity=1)
        book = load_workbook(self.bom)
        book.active.append(["18", 1, "82kΩ", "R3", "R0805", "82kΩ", "-", "-", "-", "LCSC"])
        book.save(self.bom)
        book.close()
        errors = self.differences()
        self.assertIn("R3 Value", errors)
        self.assertIn("标称倍率 1.82", errors)

    def test_build_flags(self):
        ini = self.path / "platformio.ini"
        ini.write_text(ini.read_text(encoding="utf-8").replace("PIN_STATUS_LED=38", "PIN_STATUS_LED=48"),
                       encoding="utf-8")
        self.assertIn("-n8 PIN_STATUS_LED=48", self.differences())

    def test_pad_to_symbol_to_macro(self):
        self.reroute({("U32", "41"): "M2_PWM", ("U32", "40"): "M1_PWM"})
        errors = self.differences()
        self.assertIn("M1_PWM U32.40 GPIO2", errors)
        self.assertIn("M2_PWM U32.41 GPIO1", errors)
        # Firmware follows the new PCB. The stale schematic must still be reported.
        self.define("PIN_MOTOR_M1", "2")
        self.define("PIN_MOTOR_M2", "1")
        errors = self.differences()
        self.assertNotIn("PIN_MOTOR", errors)
        self.assertIn("M1_PWM 原理图与 PCB", errors)

    def test_schematic_only(self):
        with ZipFile(self.project) as archive:
            name = single((n for n in archive.namelist() if n.endswith(".epru")), "epru")
            lines = archive.read(name).decode().splitlines()
        for i, line in enumerate(lines):
            header, data = line.split("||", 1)
            if json.loads(header)["type"] == "ATTR" and data != "|":
                attr = json.loads(data.removesuffix("|"))
                if attr["key"] == "NET" and attr["value"] == "M3_PWM":
                    attr["value"] = "M3_OLD"
                    lines[i] = header + "||" + json.dumps(attr) + "|"
        with ZipFile(self.project, "w") as archive:
            archive.writestr(name, "\n".join(lines))
        errors = self.differences()
        self.assertIn("M3_PWM 原理图与 PCB", errors)
        self.assertIn("M3_OLD", errors)

    def test_broken_paths(self):
        self.reroute({("Q3", "1"): "", ("H2", "2"): "M4_DRAIN", ("P1", "1"): "3V3",
                      ("P2", "3"): "I2C_SDA", ("R4", "2"): "", ("P1", "8"): ""})
        errors = self.differences()
        for msg in ("Q3.1", "H2.2", "M4_DRAIN", "+5V", "P1.1", "I2C_SCL", "VBAT_ADC", "IMU_INT"):
            self.assertIn(msg, errors)


if __name__ == "__main__":
    unittest.main()
