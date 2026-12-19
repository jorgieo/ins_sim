"""Looks up runway ends in the packaged runway table.

The table, ``ins_sim/data/runways.csv.gz``, holds the open runway ends
from OurAirports (public domain), built by ``tools/build_runway_table.py``.
It is read once, on the first lookup, and the app never goes online for it.

The data are community-collected and may be wrong or out of date: use them
for simulation only, never for navigation.
"""

from __future__ import annotations

import csv
import difflib
import functools
import gzip
import io
from dataclasses import dataclass
from importlib import resources

__all__ = ["RunwayEnd", "RunwayNotFoundError", "find_runway"]


@dataclass(frozen=True, kw_only=True)
class RunwayEnd:
    """One runway end from the runway table.

    Attributes:
        airport: The airport ident, as the table gives it (such as TJBQ).
        runway: The runway end's ident, as the table gives it (such as 08).
        lat_deg: Latitude of the landing threshold [deg]. Where the table's
            source gives a displaced threshold, the position is past it.
        lon_deg: Longitude of the landing threshold [deg].
        elevation_ft: Elevation of the runway end [ft], or None where the
            table has none.
        heading_deg: True heading of the runway end, in [0, 360) [deg].
        length_ft: Length of the runway [ft], or None where the table has
            none.
    """

    airport: str
    runway: str
    lat_deg: float
    lon_deg: float
    elevation_ft: float | None
    heading_deg: float
    length_ft: float | None


class RunwayNotFoundError(LookupError):
    """An airport or runway that is not in the runway table.

    Attributes:
        suggestions: The closest airport or runway idents in the table,
            best first; empty if none is close.
    """

    def __init__(self, message: str, suggestions: list[str]):
        super().__init__(message)
        self.suggestions = suggestions


def _optional(text: str) -> float | None:
    return float(text) if text else None


@functools.cache
def _table() -> dict[str, dict[str, RunwayEnd]]:
    """Reads the packaged table into {AIRPORT: {RUNWAY: RunwayEnd}}, keyed in upper case.

    tools/build_runway_table.py rejects idents that differ only in case, so
    no row overwrites another here.
    """
    data = resources.files("ins_sim.data").joinpath("runways.csv.gz").read_bytes()
    text = gzip.decompress(data).decode("utf-8")
    rows = csv.DictReader(io.StringIO("".join(
        line for line in text.splitlines(keepends=True) if not line.startswith("#"))))
    table: dict[str, dict[str, RunwayEnd]] = {}
    for row in rows:
        end = RunwayEnd(airport=row["airport"], runway=row["runway"],
                        lat_deg=float(row["lat_deg"]), lon_deg=float(row["lon_deg"]),
                        elevation_ft=_optional(row["elevation_ft"]),
                        heading_deg=float(row["heading_deg"]),
                        length_ft=_optional(row["length_ft"]))
        table.setdefault(end.airport.upper(), {})[end.runway.upper()] = end
    return table


def find_runway(airport: str, runway: str) -> RunwayEnd:
    """Looks up a runway end by its airport and runway idents.

    The idents are matched without regard to case or surrounding spaces.
    Runway idents are matched as written, so ``8`` does not find ``08``;
    the error suggests it instead.

    Args:
        airport: The airport ident, as OurAirports gives it: usually the
            ICAO code (such as TJBQ), or a local code where there is none.
        runway: The runway end's ident (such as 08, 26 or 10L).

    Returns:
        RunwayEnd: The runway end.

    Raises:
        RunwayNotFoundError: The airport is not in the table (the error
            suggests close airport idents), or it has no such runway (the
            error lists its runways).

    Examples:
        >>> from ins_sim.config.runways import find_runway
        >>> end = find_runway("tjbq", "08")
        >>> end.airport, end.runway, end.heading_deg, end.elevation_ft
        ('TJBQ', '08', 72.0, 237.0)
        >>> find_runway("TJBQ", "8")
        Traceback (most recent call last):
            ...
        ins_sim.config.runways.RunwayNotFoundError: no runway "8" at TJBQ in the runway table (did you mean 08?); its runways are 08, 26
    """
    table = _table()
    airport_key, runway_key = str(airport).strip().upper(), str(runway).strip().upper()
    runways = table.get(airport_key)
    if runways is None:
        close = [next(iter(table[k].values())).airport
                 for k in difflib.get_close_matches(airport_key, table.keys(), n=3, cutoff=0.75)]
        hint = f" (did you mean {', '.join(close)}?)" if close else ""
        raise RunwayNotFoundError(f'no airport "{airport}" in the runway table{hint}', close)
    end = runways.get(runway_key)
    if end is None:
        close = difflib.get_close_matches(runway_key, runways.keys(), n=3, cutoff=0.6)
        hint = f" (did you mean {', '.join(runways[k].runway for k in close)}?)" if close else ""
        known = ", ".join(sorted(e.runway for e in runways.values()))
        airport_name = next(iter(runways.values())).airport
        raise RunwayNotFoundError(
            f'no runway "{runway}" at {airport_name} in the runway table{hint}; '
            f"its runways are {known}", [runways[k].runway for k in close])
    return end
