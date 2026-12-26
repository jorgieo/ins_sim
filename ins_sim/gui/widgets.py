"""Custom configuration widgets for the INS simulator GUI.

Each widget owns one piece of simulation configuration and emits a Qt
signal whenever its value changes, so the enclosing window can read the
full config state without polling.
"""

from pathlib import Path

from importlib import resources

import yaml
from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QPalette
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QStyle,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from ins_sim.gui import summary

DEFAULT_TRAJECTORY_NAME = "bqn_departure.yaml"
DEFAULT_IMU_SPEC_NAME = "imu_spec.yaml"

#: Stable config keys -> human-readable checkbox labels.
VISUALIZATION_CHOICES = {
    "trajectory_3d":    "3D Trajectory",
    "attitude_errors":  "Attitude Errors",
    "velocity_errors":  "Velocity Errors",
    "position_errors":  "Position Errors",
    "cep":              "Circular Error Probable",
    "error_budget":     "Error Budget",
    "landings":         "Landings",
    "map":              "Ground Track Map",
}


def packaged_config_files() -> list[Path]:
    """Lists the .yaml files bundled in ins_sim/config/, sorted by name.

    Returns:
        list[pathlib.Path]: Absolute paths to every packaged ``*.yaml``
            file.
    """
    config_dir = resources.files("ins_sim.config")
    return sorted(
        (Path(str(entry)) for entry in config_dir.iterdir()
         if entry.name.endswith(".yaml")),
        key=lambda p: p.name,
    )


def _yaml_top_keys(path) -> set:
    """Returns the top-level mapping keys of a YAML file (empty on any failure)."""
    try:
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f)
    except Exception:
        return set()
    return set(data) if isinstance(data, dict) else set()


def is_trajectory_yaml(path) -> bool:
    """True if the YAML looks like a mission/trajectory definition (has phases)."""
    return "phases" in _yaml_top_keys(path)


def is_imu_spec_yaml(path) -> bool:
    """True if the YAML looks like an IMU error spec (has gyro and accel)."""
    return {"gyro", "accel"} <= _yaml_top_keys(path)


class _RefreshingComboBox(QComboBox):
    """QComboBox that emits ``aboutToShowPopup`` just before its list opens.

    Lets the enclosing selector re-scan the user folder each time the
    dropdown is opened, so files created while the app is running appear
    without a restart.
    """

    aboutToShowPopup = Signal()

    def showPopup(self) -> None:
        self.aboutToShowPopup.emit()
        super().showPopup()


class YamlFileSelector(QWidget):
    """Combo box of YAML configs plus a Browse... button.

    When ``user_dir`` is given, the combo lists the ``.yaml``/``.yml``
    files in that folder that pass ``file_filter`` (the folder is seeded
    with the packaged default elsewhere), it is re-scanned each time the
    dropdown opens, and the Browse dialog opens there. With no
    ``user_dir`` the combo falls back to the packaged config files so the
    widget still works standalone. Browse lets the user add an arbitrary
    external file (also validated against the filter), which is appended
    to the combo and selected.

    Signals:
        fileSelected (str): Absolute path of the newly selected file.
    """

    fileSelected = Signal(str)

    def __init__(self, default_name: str, dialog_title: str = "Select YAML file",
                 file_filter=None, user_dir=None, parent=None):
        super().__init__(parent)
        self._default_name = default_name
        self._dialog_title = dialog_title
        self._file_filter = file_filter
        self._user_dir = Path(user_dir) if user_dir is not None else None

        self._combo = _RefreshingComboBox(self)
        self._populate()
        default_idx = self._combo.findText(default_name)
        if default_idx >= 0:
            self._combo.setCurrentIndex(default_idx)

        self._browse_btn = QPushButton("Browse...", self)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self._combo, stretch=1)
        layout.addWidget(self._browse_btn)

        self._combo.currentIndexChanged.connect(self._on_index_changed)
        self._combo.aboutToShowPopup.connect(self._populate)
        self._browse_btn.clicked.connect(self._on_browse)

    def current_path(self) -> str | None:
        """Returns the absolute path of the selected file, or None if empty."""
        return self._combo.currentData()

    def reset(self) -> None:
        """Selects the default file again, when it is listed."""
        idx = self._combo.findText(self._default_name)
        if idx >= 0:
            self._combo.setCurrentIndex(idx)

    def default_name(self) -> str:
        """The file name `reset` selects."""
        return self._default_name

    def select_path(self, path: str) -> bool:
        """Selects a file by its path, adding it to the list if needed.

        Used to restore the last session's file, which may have been added
        with Browse... from another folder.

        Returns:
            bool: False, leaving the selection as it is, when the file
                doesn't exist or fails the selector's check.
        """
        if not Path(path).is_file():
            return False
        path = str(Path(path).resolve())
        if self._file_filter is not None and not self._file_filter(path):
            return False
        self._select(path)
        return True

    def _select(self, path: str) -> None:
        """Selects a resolved path, appending it to the combo if missing."""
        idx = self._combo.findData(path)
        if idx < 0:
            self._combo.addItem(Path(path).name, userData=path)
            idx = self._combo.count() - 1
        # setCurrentIndex fires currentIndexChanged -> fileSelected, but
        # only if the index actually changes; re-picking the current file
        # is a no-op by design.
        self._combo.setCurrentIndex(idx)

    def _populate(self) -> None:
        """Adds any not-yet-listed config files, preserving the selection.

        Scans ``user_dir`` (or the packaged configs when it is unset),
        keeping existing items and the current selection untouched so a
        refresh on dropdown-open never disturbs the user's choice.
        """
        existing = {self._combo.itemData(i) for i in range(self._combo.count())}
        if self._user_dir is not None:
            candidates = sorted(self._user_dir.glob("*.y*ml"))
        else:
            candidates = packaged_config_files()
        for path in candidates:
            resolved = str(Path(path).resolve())
            if resolved in existing:
                continue
            if self._file_filter is None or self._file_filter(resolved):
                self._combo.addItem(Path(path).name, userData=resolved)

    def _on_index_changed(self, index: int) -> None:
        path = self._combo.itemData(index)
        if path is not None:
            self.fileSelected.emit(path)

    def _on_browse(self) -> None:
        start_dir = str(self._user_dir) if self._user_dir is not None else str(Path.home())
        path, _ = QFileDialog.getOpenFileName(
            self, self._dialog_title, start_dir,
            "YAML files (*.yaml *.yml);;All files (*)")
        if not path:
            return
        path = str(Path(path).resolve())
        if self._file_filter is not None and not self._file_filter(path):
            QMessageBox.warning(
                self, self._dialog_title,
                f"{Path(path).name} does not look like a valid file for "
                f"this selector (wrong top-level YAML structure).")
            return
        self._select(path)


class IterationsSpinBox(QSpinBox):
    """Spin box for the Monte Carlo trial count (1-1000, default 50).

    Emits the built-in ``valueChanged(int)`` signal.
    """

    DEFAULT = 50

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setRange(1, 1000)
        self.setValue(self.DEFAULT)
        self.setSuffix(" trials")

    def reset(self) -> None:
        """Sets the default trial count."""
        self.setValue(self.DEFAULT)


class DtSpinBox(QDoubleSpinBox):
    """Spin box for the simulation time step (0.01-10.0 s, default 0.1).

    Emits the built-in ``valueChanged(float)`` signal.
    """

    DEFAULT = 0.1

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setRange(0.01, 10.0)
        self.setDecimals(2)
        self.setSingleStep(0.05)
        self.setValue(self.DEFAULT)
        self.setSuffix(" s")

    def reset(self) -> None:
        """Sets the default time step."""
        self.setValue(self.DEFAULT)


class _WrappedLabel(QLabel):
    """A word-wrapped label that is always tall enough for its text.

    A form layout in a fixed-width panel doesn't pass a wrapped label's
    height-for-width up to its parents, so a plain label can be cut off.
    This one sets its minimum height from its width whenever it is resized.
    """

    def __init__(self, text: str, parent: QWidget | None = None) -> None:
        super().__init__(text, parent)
        self.setWordWrap(True)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        height = self.heightForWidth(self.width())
        if height > 0 and height != self.minimumHeight():
            self.setMinimumHeight(height)


class AdvancedOptions(QWidget):
    """Collapsible "Advanced" section: strapdown mechanization and truth oversampling.

    Collapsed by default; its arrow button shows and hides the controls.
    When the precision mechanization is selected with oversampling off, a
    warning below the section offers to turn oversampling on (#36). It stays
    visible when the section is collapsed.

    Signals:
        optionsChanged: Emitted when either control changes.
    """

    optionsChanged = Signal()

    #: Combo-box labels -> `strapdown_navgrade` mechanization values.
    MECHANIZATIONS = {"Basic": "basic", "Precision": "precision"}

    #: Oversampling that the warning's button selects for the precision
    #: mechanization.
    SUGGESTED_OVERSAMPLE = 10

    def __init__(self, parent=None):
        super().__init__(parent)
        self.toggle_button = QToolButton(self)
        self.toggle_button.setText("Advanced")
        self.toggle_button.setCheckable(True)
        self.toggle_button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.toggle_button.setArrowType(Qt.ArrowType.RightArrow)
        self.toggle_button.setAutoRaise(True)

        self.mechanization_combo = QComboBox(self)
        self.mechanization_combo.addItems(list(self.MECHANIZATIONS))
        self.mechanization_combo.setToolTip(
            "Basic: first-order strapdown update. With truth oversampling off\n"
            "it reproduces the truth exactly, so only the IMU errors remain.\n"
            "Precision: coning, rotation and sculling corrections for an\n"
            "integrating IMU. Use it with truth oversampling.")
        self.oversample_spinbox = QSpinBox(self)
        self.oversample_spinbox.setRange(1, 100)
        self.oversample_spinbox.setSpecialValueText("Off")
        self.oversample_spinbox.setSuffix("× per step")
        self.oversample_spinbox.setToolTip(
            "Off: the truth's IMU outputs are the exact inverse of the basic\n"
            "update, so the basic mechanization adds no error of its own.\n"
            "N: the truth is built N times per time step and the IMU outputs\n"
            "are averages over each step, as an integrating IMU reports them.\n"
            "The basic mechanization then shows its first-order error; the\n"
            "precision mechanization removes most of it. Larger N is more\n"
            "faithful and slower to build.")

        self.content = QWidget(self)
        form = QFormLayout(self.content)
        form.setContentsMargins(0, 0, 0, 0)
        form.addRow("Mechanization:", self.mechanization_combo)
        form.addRow("Truth oversampling:", self.oversample_spinbox)
        self.content.setVisible(False)

        self.pairing_warning = QWidget(self)
        icon = QLabel(self.pairing_warning)
        size = self.style().pixelMetric(QStyle.PixelMetric.PM_SmallIconSize)
        icon.setPixmap(self.style().standardIcon(
            QStyle.StandardPixmap.SP_MessageBoxWarning).pixmap(size, size))
        icon.setAlignment(Qt.AlignmentFlag.AlignTop)
        self.pairing_text = _WrappedLabel(
            "Precision expects truth oversampling. With it off, the precision "
            "corrections add an error of their own.", self.pairing_warning)
        self.use_oversampling_button = QPushButton(
            f"Use ×{self.SUGGESTED_OVERSAMPLE}", self.pairing_warning)
        self.use_oversampling_button.setToolTip(
            f"Set truth oversampling to {self.SUGGESTED_OVERSAMPLE}× per step.")
        message = QHBoxLayout()
        message.addWidget(icon)
        message.addWidget(self.pairing_text, stretch=1)
        warning_layout = QVBoxLayout(self.pairing_warning)
        warning_layout.setContentsMargins(0, 0, 0, 0)
        warning_layout.addLayout(message)
        warning_layout.addWidget(self.use_oversampling_button,
                                 alignment=Qt.AlignmentFlag.AlignRight)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.toggle_button)
        layout.addWidget(self.content)
        layout.addWidget(self.pairing_warning)

        self.toggle_button.toggled.connect(self._on_toggled)
        self.mechanization_combo.currentIndexChanged.connect(self._on_changed)
        self.oversample_spinbox.valueChanged.connect(self._on_changed)
        self.use_oversampling_button.clicked.connect(
            lambda: self.oversample_spinbox.setValue(self.SUGGESTED_OVERSAMPLE))
        self._update_pairing_warning()

    def mechanization(self) -> str:
        """Returns "basic" or "precision"."""
        return self.MECHANIZATIONS[self.mechanization_combo.currentText()]

    def oversample(self) -> int | None:
        """Returns the truth oversampling factor, or None when it is off."""
        value = self.oversample_spinbox.value()
        return None if value == self.oversample_spinbox.minimum() else value

    def set_mechanization(self, value: str) -> bool:
        """Selects "basic" or "precision"; returns False for any other value."""
        labels = {v: label for label, v in self.MECHANIZATIONS.items()}
        if value not in labels:
            return False
        self.mechanization_combo.setCurrentText(labels[value])
        return True

    def set_oversample(self, value: int | None) -> None:
        """Sets the truth oversampling factor; None turns it off."""
        self.oversample_spinbox.setValue(
            self.oversample_spinbox.minimum() if value is None else value)

    def reset(self) -> None:
        """Selects the Basic mechanization and turns oversampling off.

        Leaves the section expanded or collapsed as it is.
        """
        self.mechanization_combo.setCurrentIndex(0)
        self.oversample_spinbox.setValue(self.oversample_spinbox.minimum())

    def _on_toggled(self, expanded: bool) -> None:
        self.toggle_button.setArrowType(
            Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        self.content.setVisible(expanded)

    def _on_changed(self, *_args) -> None:
        self._update_pairing_warning()
        self.optionsChanged.emit()

    def _update_pairing_warning(self) -> None:
        self.pairing_warning.setVisible(
            self.mechanization() == "precision" and self.oversample() is None)


class VisualizationOptions(QGroupBox):
    """Check boxes selecting which output visualizations to produce.

    Signals:
        optionsChanged (dict): ``{key: bool}`` for every entry in
            VISUALIZATION_CHOICES, emitted on any toggle.
    """

    optionsChanged = Signal(dict)

    def __init__(self, parent=None):
        super().__init__("Output Visualizations", parent)

        self._checkboxes: dict[str, QCheckBox] = {}
        layout = QVBoxLayout(self)
        for key, label in VISUALIZATION_CHOICES.items():
            box = QCheckBox(label, self)
            box.setChecked(True)
            box.toggled.connect(self._on_toggled)
            layout.addWidget(box)
            self._checkboxes[key] = box

    def selected_options(self) -> dict[str, bool]:
        """Returns the checked state of every visualization option."""
        return {key: box.isChecked() for key, box in self._checkboxes.items()}

    def set_selected(self, options: dict[str, bool]) -> None:
        """Checks or unchecks the visualizations named in ``options``.

        Unknown keys are ignored; visualizations not named keep their state.
        """
        for key, checked in options.items():
            if key in self._checkboxes:
                self._checkboxes[key].setChecked(checked)

    def reset(self) -> None:
        """Checks every visualization, the default."""
        for box in self._checkboxes.values():
            box.setChecked(True)

    def _on_toggled(self, _checked: bool) -> None:
        self.optionsChanged.emit(self.selected_options())


class MessageBar(QFrame):
    """An inline error message above the results, with a close button.

    Hidden until `show_message` is called. The text can be selected and
    copied. A message can have a button of its own, `action_button`. The
    close button, or `clear`, hides the bar again.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("messageBar")
        self.setStyleSheet(
            "#messageBar { background: #fdecea; border: 1px solid #e8a19b;"
            " border-radius: 4px; }"
            " #messageBar QLabel { color: #5f1612; background: transparent; }")
        icon = QLabel(self)
        size = self.style().pixelMetric(QStyle.PixelMetric.PM_SmallIconSize)
        icon.setPixmap(self.style().standardIcon(
            QStyle.StandardPixmap.SP_MessageBoxCritical).pixmap(size, size))
        icon.setAlignment(Qt.AlignmentFlag.AlignTop)
        self.text = QLabel(self)
        self.text.setWordWrap(True)
        self.text.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.action_button = QPushButton(self)
        self._action = None
        self.close_button = QToolButton(self)
        self.close_button.setText("✕")
        self.close_button.setAutoRaise(True)
        self.close_button.setToolTip("Dismiss")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 6, 4, 6)
        layout.addWidget(icon)
        layout.addWidget(self.text, stretch=1)
        layout.addWidget(self.action_button)
        layout.addWidget(self.close_button, alignment=Qt.AlignmentFlag.AlignTop)
        self.action_button.clicked.connect(self._on_action)
        self.close_button.clicked.connect(self.clear)
        self.hide()

    def show_message(self, text: str, action_text: str = "", action=None) -> None:
        """Shows the bar with this message.

        Args:
            text: The message.
            action_text: The label of the message's own button.
            action: Called when that button is clicked. Without one, the
                message has no button.
        """
        self.text.setText(text)
        self.action_button.setText(action_text)
        self.action_button.setVisible(action is not None)
        self._action = action
        self.show()

    def _on_action(self) -> None:
        if self._action is not None:
            self._action()

    def clear(self) -> None:
        """Hides the bar."""
        self.text.clear()
        self._action = None
        self.hide()


class SummaryCards(QWidget):
    """Cards with a run's headline numbers, above the result tabs.

    Shows dashes until `show_cards` is called; `clear` brings them back.
    Each card has a small title, a large value and a line of detail. The
    cards every run has fill the first row; a mission's landings follow in
    rows of the same width.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self._layout = QGridLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        for column in range(len(summary.TITLES)):
            self._layout.setColumnStretch(column, 1)
        # Numbers in a large font; a long text value, such as an error
        # source's name, in bold at the normal size so it doesn't wrap.
        self._long_font = self.font()
        self._long_font.setBold(True)
        self._big_font = self.font()
        self._big_font.setBold(True)
        self._big_font.setPointSizeF(self._big_font.pointSizeF() * 1.5)
        self._frames = []            # grows to the most cards shown; extras are hidden
        self._cards = []             # the labels in each frame
        self._n_shown = 0
        self.clear()

    def _add_card(self) -> None:
        frame = QFrame(self)
        frame.setFrameShape(QFrame.Shape.StyledPanel)
        labels = [QLabel(frame) for _ in range(3)]
        title, _, detail = labels
        for label in (title, detail):
            label.setForegroundRole(QPalette.ColorRole.PlaceholderText)
        for label in labels:
            label.setTextFormat(Qt.TextFormat.PlainText)     # a landing's label is the user's
            label.setWordWrap(True)
            label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        box = QVBoxLayout(frame)
        box.setContentsMargins(8, 4, 8, 4)
        box.setSpacing(0)
        for label in labels:
            box.addWidget(label)
        box.addStretch(1)
        self._layout.addWidget(frame, *divmod(len(self._frames), len(summary.TITLES)))
        self._frames.append(frame)
        self._cards.append(labels)

    def show_cards(self, cards) -> None:
        """Shows these cards (a list of summary.Card), and no others."""
        while len(self._frames) < len(cards):
            self._add_card()
        self._n_shown = len(cards)
        for i, frame in enumerate(self._frames):
            frame.setVisible(i < len(cards))
        for (title, value, detail), card in zip(self._cards, cards):
            title.setText(card.title)
            value.setText(card.value)
            value.setFont(self._big_font if len(card.value) <= 12 else self._long_font)
            detail.setText(card.detail)

    def clear(self) -> None:
        """Shows the dashes again."""
        self.show_cards(summary.empty_cards())

    def values(self) -> list[list[str]]:
        """The [title, value, detail] text of every card shown, for tests."""
        return [[label.text() for label in labels] for labels in self._cards[:self._n_shown]]
