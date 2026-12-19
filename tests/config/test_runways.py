"""Tests for find_runway and the runway table it reads."""

import math
import time

import pytest

from ins_sim.config import runways
from ins_sim.config.runways import RunwayEnd, RunwayNotFoundError, find_runway
from ins_sim.core.earth_model import wgs84_radii

FT = 0.3048


def distance_m(lat1, lon1, lat2, lon2):
    """Distance between two nearby points on the WGS-84 ellipsoid [m]."""
    L = math.radians(0.5 * (lat1 + lat2))
    R_N, R_E = wgs84_radii(L)
    d_N = math.radians(lat2 - lat1) * float(R_N)
    d_E = math.radians(lon2 - lon1) * float(R_E) * math.cos(L)
    return math.hypot(d_N, d_E)


def test_tjbq_08_matches_the_published_values():
    """TJBQ 08 against the FAA's values (effective 26 November 2026).

    FAA: runway 08 end at 18-29.399010N 067-08.732288W, elevation
    237.6 ft, true alignment 072, length 11,702 ft. OurAirports rounds the
    latitude, and lists no displaced threshold for 08 (the FAA gives
    389 ft), so the table's threshold is the runway end: it is compared
    with the FAA's runway end.
    """
    end = find_runway("TJBQ", "08")
    faa_lat = 18 + 29.399010 / 60
    faa_lon = -(67 + 8.732288 / 60)
    assert distance_m(end.lat_deg, end.lon_deg, faa_lat, faa_lon) < 20.0
    assert end.elevation_ft == pytest.approx(237.6, abs=1.0)
    assert end.heading_deg == pytest.approx(72.0, abs=1.0)
    assert end.length_ft == 11702


def test_tjbq_26_is_the_reciprocal():
    end_08, end_26 = find_runway("TJBQ", "08"), find_runway("TJBQ", "26")
    assert (end_26.heading_deg - end_08.heading_deg) % 360 == pytest.approx(180.0, abs=1.0)
    # The two ends are a runway length apart.
    assert distance_m(end_08.lat_deg, end_08.lon_deg, end_26.lat_deg, end_26.lon_deg) == \
        pytest.approx(11702 * FT, rel=0.01)


@pytest.mark.parametrize("airport, runway", [
    ("tjbq", "08"), (" TJBQ ", " 08 "), ("TjBq", "08")])
def test_lookup_ignores_case_and_spaces(airport, runway):
    end = find_runway(airport, runway)
    assert isinstance(end, RunwayEnd)
    assert (end.airport, end.runway) == ("TJBQ", "08")


def test_runway_idents_with_letters():
    end = find_runway("KSFO", "28l")
    assert end.runway == "28L"
    assert end.heading_deg == pytest.approx(298.0, abs=1.0)


def test_blank_fields_come_back_as_none():
    end = find_runway("FR-0330", "15")         # no elevation, no length in OurAirports
    assert end.elevation_ft is None and end.length_ft is None
    assert end.heading_deg == pytest.approx(150.7)


def test_idents_come_back_as_the_table_stores_them():
    end = find_runway("us-0219", "LOWER")       # stored as "lower"
    assert (end.airport, end.runway) == ("US-0219", "lower")


def test_suggestions_keep_the_table_case(monkeypatch):
    end = RunwayEnd(airport="Xy12", runway="09", lat_deg=0.0, lon_deg=0.0,
                    elevation_ft=None, heading_deg=90.0, length_ft=None)
    monkeypatch.setattr(runways, "_table", lambda: {"XY12": {"09": end}})
    with pytest.raises(RunwayNotFoundError, match=r"did you mean Xy12\?") as e:
        find_runway("XY13", "09")
    assert e.value.suggestions == ["Xy12"]


def test_an_unknown_airport_suggests_close_idents():
    with pytest.raises(RunwayNotFoundError, match='no airport "TJBX" in the runway table') as e:
        find_runway("TJBX", "08")
    assert "TJBQ" in e.value.suggestions
    assert "did you mean" in str(e.value) and "TJBQ" in str(e.value)


def test_an_airport_with_nothing_close_has_no_suggestions():
    with pytest.raises(RunwayNotFoundError) as e:
        find_runway("QQQQQQQQ", "08")
    assert e.value.suggestions == []
    assert str(e.value) == 'no airport "QQQQQQQQ" in the runway table'


def test_an_unknown_runway_lists_the_airports_runways():
    with pytest.raises(RunwayNotFoundError) as e:
        find_runway("TJBQ", "8")
    assert e.value.suggestions == ["08"]
    assert str(e.value) == ('no runway "8" at TJBQ in the runway table (did you mean 08?); '
                            "its runways are 08, 26")


def test_an_unknown_runway_with_nothing_close():
    with pytest.raises(RunwayNotFoundError) as e:
        find_runway("TJBQ", "17")
    assert e.value.suggestions == []
    assert str(e.value).endswith("in the runway table; its runways are 08, 26")


def test_not_found_is_a_lookup_error():
    with pytest.raises(LookupError):
        find_runway("TJBQ", "99")


def test_a_miss_is_quick():
    find_runway("TJBQ", "08")                     # reads the table
    start = time.perf_counter()
    with pytest.raises(RunwayNotFoundError):
        find_runway("XXXX", "08")
    assert time.perf_counter() - start < 2.0
