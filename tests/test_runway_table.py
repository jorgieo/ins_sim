"""Tests for tools/build_runway_table.py and the runway table it ships."""

import csv
import doctest
import gzip
import io
import math
import tomllib
from importlib import resources
from pathlib import Path

import pytest

import tools.build_runway_table as brt
from ins_sim.core.earth_model import wgs84_radii

ROOT = Path(__file__).resolve().parents[1]
HEADER = ("id,airport_ident,length_ft,closed,"
          "le_ident,le_latitude_deg,le_longitude_deg,le_elevation_ft,le_heading_degT,"
          "le_displaced_threshold_ft,"
          "he_ident,he_latitude_deg,he_longitude_deg,he_elevation_ft,he_heading_degT,"
          "he_displaced_threshold_ft\n")


def table_rows(table: bytes) -> tuple[list[str], list[dict[str, str]]]:
    """Splits a gzipped table into its comment lines and its rows."""
    lines = gzip.decompress(table).decode("utf-8").splitlines(keepends=True)
    comments = [line for line in lines if line.startswith("#")]
    return comments, list(csv.DictReader(io.StringIO("".join(lines[len(comments):]))))


def build(*rows: str) -> list[dict[str, str]]:
    return table_rows(brt.build_table(HEADER + "".join(rows), "2026-12-19"))[1]


def test_doctests():
    assert doctest.testmod(brt).failed == 0


def test_keeps_open_runway_ends_with_coordinates_and_a_heading():
    rows = build(
        "1,AAAA,5000,0,09,10,20,100,90,,27,10,20.01,110,270,\n",      # both kept
        "2,BBBB,5000,1,09,10,20,100,90,,27,10,20.01,110,270,\n",      # closed
        "3,CCCC,5000,0,09,,,100,90,,27,10,20.01,110,270,\n",          # 09 has no position
        "4,DDDD,5000,0,H1,10,20,100,,,,,,,,\n",                       # no heading, no other end
        "5,EEEE,,0,36,10,20,,360,,18,,,,,\n",                          # 360 becomes 0; blanks kept blank
        "6,FFFF,5000,0,36,10,20,,359.97,,18,,,,,\n",                 # rounds to 360, written as 0
        "7, ,5000,0,09,10,20,100,90,,27,10,20.01,110,270,\n",         # no airport ident
    )
    assert [(r["airport"], r["runway"]) for r in rows] == [
        ("AAAA", "09"), ("AAAA", "27"), ("CCCC", "27"), ("EEEE", "36"), ("FFFF", "36")]
    assert rows[0] == {"airport": "AAAA", "runway": "09", "lat_deg": "10.000000",
                       "lon_deg": "20.000000", "elevation_ft": "100",
                       "heading_deg": "90.0", "length_ft": "5000"}
    assert rows[3]["heading_deg"] == rows[4]["heading_deg"] == "0.0"
    assert rows[3]["elevation_ft"] == rows[3]["length_ft"] == ""


def test_heading_comes_from_the_two_ends_when_missing():
    # 1 km north and 1 km east of the 04 end: a 45 deg runway on the ellipsoid.
    L = math.radians(40.0)
    R_N, R_E = wgs84_radii(L)
    d_lat = math.degrees(1000.0 / float(R_N))
    d_lon = math.degrees(1000.0 / (float(R_E) * math.cos(L)))
    rows = build(f"1,AAAA,5000,0,04,40,-70,,,,22,{40 + d_lat},{-70 + d_lon},,,\n")
    assert [float(r["heading_deg"]) for r in rows] == pytest.approx([45.0, 225.0], abs=0.05)


def test_headings_close_to_a_pole_come_from_the_two_ends():
    # South Pole station: the source gives headings of 129 and 309 deg, but
    # the ends' own Norths point 73 deg apart.
    rows = build("1,NZSP,12013,0,02T,-89.965942,-150.059265,9301,129,,"
                 "20T,-89.99498,-77.069283,9301,309,\n")
    assert [r["heading_deg"] for r in rows] == ["171.6", "278.6"]
    # From the South Pole's side, grid north is along 0 deg E: runway 02 and 20
    assert [(float(r["heading_deg"]) + float(r["lon_deg"])) % 360.0 for r in rows] == (
        pytest.approx([20.0, 200.0], abs=2.0))
    packaged = {r["runway"]: r for r in table_rows(packaged_table())[1] if r["airport"] == "NZSP"}
    assert [packaged[r["runway"]] for r in rows] == rows


def test_displaced_threshold_moves_along_the_heading():
    rows = build("1,AAAA,9000,0,18,30,-90,0,180,2000,36,29.97,-90,0,0,\n")
    shift_m = (30.0 - float(rows[0]["lat_deg"])) * math.pi / 180 * float(wgs84_radii(math.radians(30))[0])
    assert shift_m == pytest.approx(2000 * 0.3048, abs=0.2)
    assert rows[0]["lon_deg"] == "-90.000000"
    assert rows[1]["lat_deg"] == "29.970000"        # no displaced threshold: unchanged


def test_output_is_deterministic_and_credits_the_source():
    source = HEADER + "1,AAAA,5000,0,09,10,20,100,90,,27,10,20.01,110,270,\n"
    table = brt.build_table(source, "2026-12-19")
    assert table == brt.build_table(source, "2026-12-19")
    comments, _ = table_rows(table)
    assert "OurAirports" in comments[0] and "public domain" in comments[0]
    assert comments[1] == "# Data date: 2026-12-19. Not for navigation.\n"


@pytest.mark.parametrize("source, message", [
    ("id,airport_ident\n1,AAAA\n", "no column"),
    (HEADER + "1,AAAA,5000,0,09,95,20,,90,,,,,,,\n", "out of range"),
    (HEADER + "1,AAAA,5000,0,09,10,20,,nan,,,,,,,\n", "out of range"),
    (HEADER + "1,AAAA,5000,0,09,10,20,,90,,,,,,,\n2,AAAA,5000,0,09,11,20,,90,,,,,,,\n", "twice"),
    (HEADER + "1,AAAA,5000,0,09L,10,20,,90,,,,,,,\n2,aaaa,5000,0,09l,11,20,,90,,,,,,,\n", "twice"),
    (HEADER + "1,AAAA,5000,0,36,89.95,0,,0,1000,,,,,,\n", "close to a pole"),
])
def test_rejects_bad_input(source, message):
    with pytest.raises(ValueError, match=message):
        brt.build_table(source, "2026-12-19")


def test_a_move_past_a_pole_is_rejected():
    # Unreachable from a table row (displaced thresholds stop at 20,000 ft),
    # so call the helper directly.
    with pytest.raises(ValueError, match="past a pole"):
        brt._move(89.89, 0.0, 0.0, 20_000.0, 0.0, "runway 36 at AAAA")


# The packaged table


def packaged_table() -> bytes:
    return resources.files("ins_sim.data").joinpath("runways.csv.gz").read_bytes()


def test_packaged_table_is_readable_and_in_range():
    comments, rows = table_rows(packaged_table())
    assert comments[1].startswith("# Data date: ") and "Not for navigation" in comments[1]
    assert len(rows) > 30_000
    assert list(rows[0]) == brt.COLUMNS
    for r in rows:
        assert -90 <= float(r["lat_deg"]) <= 90 and -180 <= float(r["lon_deg"]) <= 180
        assert 0 <= float(r["heading_deg"]) < 360
    tjbq = {r["runway"]: r for r in rows if r["airport"] == "TJBQ"}
    assert tjbq["08"]["heading_deg"] == "72.0" and tjbq["08"]["elevation_ft"] == "237"


def test_packaged_table_ships_in_the_wheel_and_the_bundle():
    package_data = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["tool"]["setuptools"]["package-data"]
    assert any(Path("data/runways.csv.gz").match(p) for p in package_data["ins_sim"])
    assert '"ins_sim" / "data" / "runways.csv.gz"' in (ROOT / "ins_sim.spec").read_text(encoding="utf-8")


def test_notices_credit_ourairports_with_the_data_date():
    notices = (ROOT / "THIRD-PARTY-NOTICES.txt").read_text(encoding="utf-8")
    date = table_rows(packaged_table())[0][1].split()[3].rstrip(".")
    assert "OurAirports" in notices and f"data date {date}" in notices
    assert "NOT FOR NAVIGATION" in notices
