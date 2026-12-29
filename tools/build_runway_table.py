"""Builds the packaged runway table from OurAirports' runways.csv.

OurAirports (https://ourairports.com/data/) publishes its data in the
public domain. This tool keeps one row per open runway end that has
coordinates and a known direction, and writes them to
``ins_sim/data/runways.csv.gz``:

- ``airport``, ``runway``: the airport ident (such as TJBQ) and the
  runway end's ident (such as 08).
- ``lat_deg``, ``lon_deg``: the landing threshold. Where the runway end
  has a displaced threshold, its position is moved that far along the
  runway, in the direction of the end's heading.
- ``elevation_ft``: the runway end's elevation, blank where OurAirports
  has none.
- ``heading_deg``: the true heading of the runway end, from
  ``*_heading_degT``, or worked out from the two ends' positions. Within
  0.1 deg of a pole it is always worked out: the meridians converge so
  fast there that the two ends' headings aren't opposite, as the source
  gives them.
- ``length_ft``: the runway's length, blank where OurAirports has none.

The first two lines are comments (``#``) that credit OurAirports and give
the data date. The output is gzipped without a timestamp, so the same
input always gives the same bytes.

The app reads only the packaged table and never goes online. To refresh
the table, re-run this tool and commit the new file.

Usage:
    python tools/build_runway_table.py                    # download, then build
    python tools/build_runway_table.py --input runways.csv --date 2026-12-19
"""

from __future__ import annotations

import argparse
import csv
import gzip
import io
import math
import sys
import urllib.request
from collections.abc import Iterable, Iterator
from email.utils import parsedate_to_datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ins_sim.core.earth_model import wgs84_radii  # noqa: E402
from ins_sim.trajectory.great_circle import great_circle  # noqa: E402

URL = "https://davidmegginson.github.io/ourairports-data/runways.csv"
OUTPUT = ROOT / "ins_sim" / "data" / "runways.csv.gz"
MAX_DOWNLOAD = 50_000_000  # bytes; the file is about 4 MB
FT = 0.3048
POLAR_LAT = 89.9  # closer to a pole than this, North turns too fast for flat offsets
COLUMNS = ["airport", "runway", "lat_deg", "lon_deg", "elevation_ft", "heading_deg", "length_ft"]
SOURCE_COLUMNS = {
    "airport_ident", "length_ft", "closed",
    *(f"{end}_{field}" for end in ("le", "he")
      for field in ("ident", "latitude_deg", "longitude_deg", "elevation_ft",
                    "heading_degT", "displaced_threshold_ft")),
}


def _number(row: dict[str, str], key: str, low: float, high: float) -> float | None:
    """Reads an optional number, and rejects one that is not finite or out of range."""
    text = row[key].strip()
    if not text:
        return None
    value = float(text)
    if not (math.isfinite(value) and low <= value <= high):
        raise ValueError(f"runway id {row.get('id', '?')}: {key} = {text!r} is out of range")
    return value


def _heading_between(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """True heading [deg] from one runway end to the other, on the WGS-84 ellipsoid.

    The ends are a few kilometres apart at most, so the north and east
    offsets use the radii of curvature at the mid latitude, except close to
    a pole.
    """
    if abs(lat1) > POLAR_LAT:
        return great_circle(lat1, lon1, lat2, lon2)[0]
    R_N, R_E = wgs84_radii(math.radians(0.5 * (lat1 + lat2)))
    d_lon = (lon2 - lon1 + 180.0) % 360.0 - 180.0
    d_N = math.radians(lat2 - lat1) * float(R_N)
    d_E = math.radians(d_lon) * float(R_E) * math.cos(math.radians(0.5 * (lat1 + lat2)))
    return math.degrees(math.atan2(d_E, d_N)) % 360.0


def _move(lat: float, lon: float, heading_deg: float, distance_m: float,
          height_m: float, label: str) -> tuple[float, float]:
    """Moves a point a short distance along a true heading on the WGS-84 ellipsoid.

    The east offset divides by cos(latitude), so a point within 0.1 deg of
    a pole, or one the move would take past it, is rejected.
    """
    if abs(lat) > POLAR_LAT:
        raise ValueError(f"{label}: a displaced threshold this close to a pole is not supported")
    L = math.radians(lat)
    R_N, R_E = wgs84_radii(L)
    psi = math.radians(heading_deg)
    d_lat = distance_m * math.cos(psi) / (float(R_N) + height_m)
    d_lon = distance_m * math.sin(psi) / ((float(R_E) + height_m) * math.cos(L))
    moved_lat = lat + math.degrees(d_lat)
    if abs(moved_lat) > 90.0:
        raise ValueError(f"{label}: the displaced threshold moves past a pole")
    return moved_lat, (lon + math.degrees(d_lon) + 180.0) % 360.0 - 180.0


def runway_ends(rows: Iterable[dict[str, str]]) -> Iterator[dict[str, object]]:
    """Yields one record per open runway end with coordinates and a known heading.

    Examples:
        A runway whose 08 end has a 1000 ft displaced threshold and no
        heading: the heading comes from the two ends, and the threshold
        moves 304.8 m east.

        >>> row = {"id": "1", "airport_ident": "XXXX", "length_ft": "6000",
        ...        "closed": "0", "le_ident": "08", "le_latitude_deg": "0",
        ...        "le_longitude_deg": "0", "le_elevation_ft": "10",
        ...        "le_heading_degT": "", "le_displaced_threshold_ft": "1000",
        ...        "he_ident": "26", "he_latitude_deg": "0",
        ...        "he_longitude_deg": "0.0164", "he_elevation_ft": "",
        ...        "he_heading_degT": "", "he_displaced_threshold_ft": ""}
        >>> le, he = runway_ends([row])
        >>> le["runway"], le["heading_deg"], round(le["lon_deg"], 5)
        ('08', 90.0, 0.00274)
        >>> he["runway"], he["heading_deg"], he["elevation_ft"]
        ('26', 270.0, None)
    """
    for row in rows:
        airport = row["airport_ident"].strip()
        if row["closed"].strip() != "0" or not airport:
            continue
        length_ft = _number(row, "length_ft", 0.0, 100_000.0)
        for end, other in (("le", "he"), ("he", "le")):
            ident = row[f"{end}_ident"].strip()
            lat = _number(row, f"{end}_latitude_deg", -90.0, 90.0)
            lon = _number(row, f"{end}_longitude_deg", -180.0, 180.0)
            if not ident or lat is None or lon is None:
                continue
            heading = _number(row, f"{end}_heading_degT", 0.0, 360.0)
            if heading is None or abs(lat) > POLAR_LAT:
                lat2 = _number(row, f"{other}_latitude_deg", -90.0, 90.0)
                lon2 = _number(row, f"{other}_longitude_deg", -180.0, 180.0)
                if lat2 is not None and lon2 is not None and (lat2, lon2) != (lat, lon):
                    heading = _heading_between(lat, lon, lat2, lon2)
                if heading is None:
                    continue
            heading %= 360.0
            elevation_ft = _number(row, f"{end}_elevation_ft", -2_000.0, 30_000.0)
            displaced_ft = _number(row, f"{end}_displaced_threshold_ft", 0.0, 20_000.0)
            if displaced_ft:
                lat, lon = _move(lat, lon, heading, displaced_ft * FT, (elevation_ft or 0.0) * FT,
                                 f"runway {ident} at {airport}")
            yield {"airport": airport, "runway": ident,
                   "lat_deg": lat, "lon_deg": lon, "elevation_ft": elevation_ft,
                   "heading_deg": heading, "length_ft": length_ft}


def _format(record: dict[str, object]) -> list[str]:
    """Formats a record's fields: 6 decimals of a degree is about 0.1 m.

    A heading is rounded before it wraps, so 359.97 deg is written as 0.0.
    """
    def opt(value, fmt):
        return "" if value is None else format(value, fmt)
    return [record["airport"], record["runway"],
            f"{record['lat_deg']:.6f}", f"{record['lon_deg']:.6f}",
            opt(record["elevation_ft"], ".0f"), f"{round(record['heading_deg'], 1) % 360.0:.1f}",
            opt(record["length_ft"], ".0f")]


def build_table(source_text: str, data_date: str) -> bytes:
    """Turns the text of OurAirports' runways.csv into the gzipped table."""
    reader = csv.DictReader(io.StringIO(source_text))
    missing = SOURCE_COLUMNS - set(reader.fieldnames or ())
    if missing:
        raise ValueError(f"runways.csv has no column {', '.join(sorted(missing))}")
    records = sorted(runway_ends(reader), key=lambda r: (r["airport"], r["runway"]))
    # find_runway ignores case, so idents that differ only in case clash.
    seen = set()
    for r in records:
        key = (r["airport"].upper(), r["runway"].upper())
        if key in seen:
            raise ValueError(f"runway {r['runway']} at {r['airport']} appears twice "
                             "(idents are compared without regard to case)")
        seen.add(key)
    out = io.StringIO(newline="")
    out.write("# Runway ends from OurAirports runways.csv (https://ourairports.com/data/), "
              "in the public domain.\n")
    out.write(f"# Data date: {data_date}. Not for navigation.\n")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(COLUMNS)
    writer.writerows(_format(r) for r in records)
    buffer = io.BytesIO()
    with gzip.GzipFile(filename="", mode="wb", fileobj=buffer, mtime=0, compresslevel=9) as gz:
        gz.write(out.getvalue().encode("utf-8"))
    return buffer.getvalue()


def download(url: str = URL) -> tuple[str, str | None]:
    """Downloads runways.csv, and returns its text and its date (Last-Modified, or None)."""
    with urllib.request.urlopen(url, timeout=60) as response:
        content_type = response.headers.get_content_type()
        if content_type != "text/csv":
            raise ValueError(f"{url} served {content_type!r}, not text/csv")
        data = response.read(MAX_DOWNLOAD + 1)
        modified = response.headers.get("Last-Modified")
    if len(data) > MAX_DOWNLOAD:
        raise ValueError(f"{url} is larger than {MAX_DOWNLOAD} bytes")
    date = parsedate_to_datetime(modified).date().isoformat() if modified else None
    return data.decode("utf-8"), date


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--input", type=Path, help="a downloaded runways.csv (default: download it)")
    parser.add_argument("--date", help="the data date, YYYY-MM-DD (needed with --input)")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args(argv)
    if args.input:
        if not args.date:
            parser.error("--input needs --date")
        text, date = args.input.read_text(encoding="utf-8"), args.date
    else:
        text, date = download()
        date = args.date or date
        if not date:
            parser.error("the download gave no Last-Modified date: pass --date")
    table = build_table(text, date)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(table)
    rows = gzip.decompress(table).decode("utf-8").count("\n") - 3
    print(f"wrote {rows} runway ends ({len(table) / 1e6:.2f} MB), data date {date}, to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
