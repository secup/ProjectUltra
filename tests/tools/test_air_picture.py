"""Two-station pictures from synthetic write_timeline.cpp rows."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from air_picture import picture  # noqa: E402


HEADER = "start,end,station,category,kind,rung,detail\n"
SVG = "{http://www.w3.org/2000/svg}"
PROGRAM = Path(__file__).with_name("air_picture.py")
MEMBER = "turn=1 epoch=0 slot=0 seq=0 bytes=0..50 accepted=1"


class AirPictureTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "timeline-0-1.csv"

    def draw(self, *rows):
        self.path.write_text(HEADER + "\n".join(rows) + "\n", encoding="utf-8")
        svg = ElementTree.fromstring(picture(self.path))
        self.assertEqual(svg.tag, SVG + "svg")
        return svg.findall(f".//{SVG}g[@data-start]")

    def test_physical_lanes_and_split_members_share_one_sample_scale(self):
        rows = ("0,1,,listen,,,-",
                "1,3,B,late,DATA,2,turn=1 epoch=0 delay_samples=2",
                "3,4,B,data_head,DATA,2,turn=1 epoch=0 deaf=B",
                f"4,8,B,useful,DATA,2,{MEMBER} deaf=B",
                f"8,10,B,useful,DATA,2,{MEMBER} deaf=B clipped=B",
                "10,11,,turnaround,,,-",
                "11,15,A,ack,ACK,,epoch=0 group=1 mask=0 command=0 valid=1 deaf=A",
                "15,16,AB,both_keyed,,,- deaf=AB")
        groups = self.draw(*rows)
        self.assertEqual(len(groups), len(rows))
        first = groups[0].find(f"{SVG}rect[@data-lane]")
        self.assertIsNotNone(first)
        origin, unit = float(first.attrib["x"]), float(first.attrib["width"])
        self.assertGreater(unit, 0)
        for group, row in zip(groups, rows):
            start, end, station, category, _, _, detail = row.split(",")
            self.assertEqual([group.get("data-" + key) for key in
                              ("start", "end", "station", "category")],
                             [start, end, station, category])
            self.assertIn(detail, group.findtext(f".//{SVG}title"))
            rects = group.findall(f"{SVG}rect[@data-lane]")
            self.assertCountEqual([r.get("data-lane") for r in rects], station or "AB")
            for rect in rects:
                self.assertAlmostEqual((float(rect.attrib["x"]) - origin) / unit, int(start))
                self.assertAlmostEqual(float(rect.attrib["width"]) / unit, int(end) - int(start))

    def test_flags_follow_the_radio_and_time_is_counted_once(self):
        groups = self.draw("0,8,,listen,,,-", "8,16,AB,keying,,,- deaf=AB",
                           "16,24,A,control,control,,call=1 deaf=B clipped=A",
                           "24,25,A,control,control,,call=1")
        for group, flags in zip(groups, [[], ["deafA", "deafB"], ["deafB", "clippedA"], []]):
            strips = group.findall(f"{SVG}rect[@data-flag]")
            self.assertCountEqual([r.get("data-flag") + r.get("data-radio") for r in strips],
                                  flags)
        drawing = ElementTree.fromstring(picture(self.path))
        titles = [tag.text for tag in drawing.iter(SVG + "title")]
        self.assertIn("listen · 8 air samples", titles)
        self.assertIn("keying · 8 air samples", titles)
        self.assertIn("control · 9 air samples", titles)

    def test_remaining_categories_and_key_types(self):
        slices = ["AB,keying,,,- deaf=AB", "A,control,control,,call=1",
                  "A,late,control,,call=1 delay_samples=1", "B,late,ACK,,close delay_samples=1",
                  "A,data_head,DATA,,unreported clipped=A", "A,data_head,DATA,31,turn=1 epoch=0",
                  ",dead,,,-", ",close,,,-", "A,open,,,-"]
        detail = MEMBER.replace("accepted=1", "accepted=0")
        for category in ("duplicate", "redundant", "refused", "deaf", "lost"):
            flags = " deaf=B" if category == "deaf" else ""
            slices.append(f"A,{category},DATA,1,{detail}{flags}")
        for row in slices:
            with self.subTest(row=row):
                self.assertEqual(len(self.draw("0,1," + row)), 1)

    def test_detail_is_literal_xml_text(self):
        detail = 'call=1 & "Écho", <script>alert(1)</script> clipped=A'
        with self.path.open("w", encoding="utf-8", newline="") as file:
            file.write(HEADER)
            csv.writer(file).writerow([0, 1, "A", "control", "control", "", detail])
        svg = ElementTree.fromstring(picture(self.path))
        self.assertFalse(any(e.tag.endswith("script") for e in svg.iter()))
        self.assertIn(detail, svg.findtext(f".//{SVG}g[@data-start]//{SVG}title"))

    def test_strict_sample_boundaries(self):
        limit = 2**63 - 1
        self.assertEqual(self.draw(f"0,{limit},,listen,,,-")[0].get("data-end"), str(limit))
        for edge in ("", "-1", "+1", " 1", "1 ", "1.0", "1e2", "1_0", "١", str(limit + 1)):
            with self.subTest(edge=edge), self.assertRaises(ValueError):
                self.draw(f"0,{edge},,listen,,,-")
        for start in ("", "0", "1", "3", "+2", "2.0"):
            with self.subTest(start=start), self.assertRaises(ValueError):
                self.draw("0,2,,listen,,,-", f"{start},4,,dead,,,-")
        for span in ("1,2", "0,0"):
            with self.subTest(span=span), self.assertRaises(ValueError):
                self.draw(span + ",,listen,,,-")
        with self.assertRaises(ValueError):
            self.draw("0,2,,listen,,,-", "2,1,,dead,,,-")

    def test_schema_and_slice_checks(self):
        self.path.write_text(HEADER.replace("kind,rung", "rung,kind") + "0,1,,listen,,,-\n",
                             encoding="utf-8")
        with self.assertRaises(ValueError):
            picture(self.path)
        bad = ["A,ack,ACK,", "A,ack,ACK,,close,extra", "C,ack,ACK,,close", ",unknown,,,-",
               ",ack,ACK,,close", "A,both_keyed,,,-", "AB,open,,,-", "B,listen,,,-",
               "AB,useful,DATA,1," + MEMBER, "A,ack,control,,call=1", "A,late,,,delay_samples=1",
               "A,useful,ACK,,close", "A,control,DATA,1,turn=1 epoch=0", "B,ack,ACK,1,close",
               ",dead,ACK,,close", "A,keying,,,-\x01", "A,open,,,", "A,useful,DATA,,unreported",
               "A,data_head,DATA,,turn=1 epoch=0"]
        bad.extend(f"A,useful,DATA,{rung},{MEMBER}" for rung in ("", "0", "32", "-1", "x", "1.5"))
        for row in bad:
            with self.subTest(row=row), self.assertRaises(ValueError):
                self.draw("0,1,,listen,,,-", "1,2," + row)

    def test_cli_creates_once_and_preserves_existing_output(self):
        out = self.path.with_suffix(".svg")
        command = [sys.executable, "-I", "-B", PROGRAM, self.path, out]
        self.path.write_text(HEADER + "0,0,,listen,,,-\n", encoding="utf-8")
        self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
        self.assertFalse(out.exists())
        self.path.write_text(HEADER + "0,1,,listen,,,-\n", encoding="utf-8")
        result = subprocess.run(command, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(ElementTree.parse(out).getroot().tag, SVG + "svg")
        out.write_bytes(b"keep me")
        self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
        self.assertEqual(out.read_bytes(), b"keep me")


if __name__ == "__main__":
    unittest.main()
