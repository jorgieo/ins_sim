"""The About dialog finds the notices in both deployment layouts (#27)."""

from types import SimpleNamespace

from ins_sim.gui import about_info


def test_checkout_notices_are_readable():
    notices = about_info.third_party_notices()
    assert "PySide6" in notices
    assert "Qt" in notices


def test_frozen_notices_use_bundle_data_root(monkeypatch, tmp_path):
    notice = tmp_path / "THIRD-PARTY-NOTICES.txt"
    notice.write_text("Bundled notices", encoding="utf-8")
    monkeypatch.setattr(about_info, "sys", SimpleNamespace(frozen=True, _MEIPASS=str(tmp_path)))
    assert about_info.notices_path() == notice
    assert about_info.third_party_notices() == "Bundled notices"


def test_missing_notices_leave_the_dialog_usable(monkeypatch, tmp_path):
    monkeypatch.setattr(about_info, "notices_path", lambda: tmp_path / "missing.txt")
    assert about_info.third_party_notices().startswith("Third-party notices could not be loaded")


def test_versions_have_required_components():
    names = [name for name, _ in about_info.component_versions("6.8.0")]
    assert names == ["ins_sim", "Python", "PySide6", "Qt", "NumPy", "SciPy", "Plotly"]
