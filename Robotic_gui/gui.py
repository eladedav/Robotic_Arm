"""PySide6 GUI for controlling the ESP32 robotic arm.

Network calls run on a QThreadPool so the UI never blocks. /state polling
is driven by a QTimer and tolerates transient failures before declaring
the connection lost.
"""

from __future__ import annotations

from datetime import datetime
from typing import Callable

from PySide6.QtCore import (QObject, QRunnable, QSettings, Qt, QThreadPool,
                            QTimer, Signal, Slot)
from PySide6.QtGui import QFont, QKeySequence, QShortcut
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox,
                               QDoubleSpinBox, QFileDialog, QGridLayout,
                               QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                               QMainWindow, QPlainTextEdit, QPushButton,
                               QSpinBox, QVBoxLayout, QWidget)

from api_client import ApiResult, ArmClient, ValidationError, normalize_base_url

try:
    from envelope_scan import EnvelopeScanThread
    from sim_view import RobotSim, default_urdf_path
    SIM_AVAILABLE = True
except ImportError:
    SIM_AVAILABLE = False

POLL_INTERVAL_MS = 400
POLL_FAILURES_BEFORE_DISCONNECT = 3
NUM_AXES = 4


class _WorkerSignals(QObject):
    finished = Signal(str, object)  # tag, ApiResult


class _RequestWorker(QRunnable):
    """Runs one API call off the GUI thread and reports back via a signal."""

    def __init__(self, tag: str, fn: Callable[[], ApiResult]):
        super().__init__()
        self.tag = tag
        self.fn = fn
        self.signals = _WorkerSignals()

    @Slot()
    def run(self) -> None:
        try:
            result = self.fn()
        except ValidationError as exc:
            result = ApiResult(False, None, "", error=f"Invalid input: {exc}")
        except Exception as exc:  # never let a worker die silently
            result = ApiResult(False, None, "", error=f"Unexpected error: {exc}")
        self.signals.finished.emit(self.tag, result)


class MainWindow(QMainWindow):
    def __init__(self, enable_sim: bool = True):
        super().__init__()
        self.setWindowTitle("ESP32 Robotic Arm Control")
        self.setMinimumWidth(640)

        self.enable_sim = enable_sim

        self.settings = QSettings("RoboticArm", "ArmControlGUI")
        self.pool = QThreadPool(self)
        self.client: ArmClient | None = None
        self.connected = False
        self.sim_only = False
        self.poll_in_flight = False
        self.poll_failures = 0
        self.sim: RobotSim | None = None
        self.scan_thread: EnvelopeScanThread | None = None

        self._build_ui()
        self._build_shortcuts()
        self._update_control_enable()

        self.poll_timer = QTimer(self)
        self.poll_timer.setInterval(POLL_INTERVAL_MS)
        self.poll_timer.timeout.connect(self._poll_state)

        if SIM_AVAILABLE and self.sim_enable_chk.isChecked():
            self._start_sim()
        if (SIM_AVAILABLE and self.sim_only_chk.isChecked()
                and not self.sim_enable_chk.isChecked()):
            self.sim_enable_chk.setChecked(True)
        if SIM_AVAILABLE and self.sim_only_chk.isChecked():
            self._enter_sim_only(startup=True)

    # ------------------------------------------------------------------- UI

    def _build_ui(self) -> None:
        central = QWidget()
        root = QVBoxLayout(central)

        # --- connection row
        conn_row = QHBoxLayout()
        conn_row.addWidget(QLabel("Base URL:"))
        self.url_edit = QLineEdit(
            self.settings.value("base_url", "http://esp-arm.local"))
        self.url_edit.setPlaceholderText("http://esp-arm.local or http://192.168.x.x")
        self.url_edit.returnPressed.connect(self._on_connect)
        conn_row.addWidget(self.url_edit, stretch=1)
        self.connect_btn = QPushButton("Connect / Test")
        self.connect_btn.clicked.connect(self._on_connect)
        conn_row.addWidget(self.connect_btn)
        self.conn_label = QLabel("DISCONNECTED")
        self.conn_label.setStyleSheet("color: #b00; font-weight: bold;")
        conn_row.addWidget(self.conn_label)
        root.addLayout(conn_row)

        # --- PyBullet preview row
        sim_row = QHBoxLayout()
        sim_row.addWidget(QLabel("URDF:"))
        default_urdf = (default_urdf_path() if SIM_AVAILABLE
                        else "robot_models/.../main_assm.urdf")
        saved_urdf = self.settings.value("urdf_path", "")
        if not isinstance(saved_urdf, str) or not saved_urdf.strip():
            saved_urdf = default_urdf
        self.urdf_edit = QLineEdit(saved_urdf)
        self.urdf_edit.setPlaceholderText("Path to main_assm.urdf")
        self.urdf_edit.editingFinished.connect(self._on_urdf_path_edited)
        sim_row.addWidget(self.urdf_edit, stretch=1)
        self.urdf_browse_btn = QPushButton("Browse…")
        self.urdf_browse_btn.clicked.connect(self._browse_urdf)
        sim_row.addWidget(self.urdf_browse_btn)
        self.urdf_reload_btn = QPushButton("Load URDF")
        self.urdf_reload_btn.setToolTip(
            "Save this path and (re)start the PyBullet preview with it")
        self.urdf_reload_btn.clicked.connect(self._load_urdf)
        self.urdf_reload_btn.setEnabled(SIM_AVAILABLE)
        sim_row.addWidget(self.urdf_reload_btn)
        self.sim_enable_chk = QCheckBox("PyBullet 3D preview")
        self.sim_enable_chk.setChecked(
            self.enable_sim and SIM_AVAILABLE
            and self.settings.value("sim_enabled", True, type=bool))
        self.sim_enable_chk.setEnabled(SIM_AVAILABLE)
        if not SIM_AVAILABLE:
            self.sim_enable_chk.setToolTip("Install pybullet to enable preview")
        self.sim_enable_chk.toggled.connect(self._on_sim_toggled)
        sim_row.addWidget(self.sim_enable_chk)
        self.sim_only_chk = QCheckBox("Sim only (no robot)")
        self.sim_only_chk.setToolTip(
            "Drive PyBullet with the GUI buttons. No ESP32 connection needed.")
        self.sim_only_chk.setChecked(
            SIM_AVAILABLE
            and self.settings.value("sim_only", False, type=bool))
        self.sim_only_chk.setEnabled(SIM_AVAILABLE)
        self.sim_only_chk.toggled.connect(self._on_sim_only_toggled)
        sim_row.addWidget(self.sim_only_chk)
        root.addLayout(sim_row)

        # --- status group
        status_box = QGroupBox("Robot status")
        status_grid = QGridLayout(status_box)
        status_grid.addWidget(QLabel("State:"), 0, 0)
        self.state_label = QLabel("—")
        status_grid.addWidget(self.state_label, 0, 1)
        status_grid.addWidget(QLabel("Faults:"), 0, 2)
        self.faults_label = QLabel("—")
        status_grid.addWidget(self.faults_label, 0, 3)
        status_grid.addWidget(QLabel("Moving:"), 0, 4)
        self.moving_label = QLabel("—")
        status_grid.addWidget(self.moving_label, 0, 5)
        status_grid.addWidget(QLabel("Collision:"), 0, 6)
        self.collision_label = QLabel("—")
        self.collision_label.setMinimumWidth(80)
        status_grid.addWidget(self.collision_label, 0, 7)

        self.pos_labels: list[QLabel] = []
        for axis in range(NUM_AXES):
            status_grid.addWidget(QLabel(f"Axis {axis} deg:"), 1, axis * 2)
            lbl = QLabel("—")
            lbl.setMinimumWidth(60)
            status_grid.addWidget(lbl, 1, axis * 2 + 1)
            self.pos_labels.append(lbl)

        status_grid.addWidget(QLabel("Tool tip XYZ (m):"), 2, 0)
        self.tip_label = QLabel("—")
        self.tip_label.setMinimumWidth(220)
        status_grid.addWidget(self.tip_label, 2, 1, 1, 7)

        refresh_row = QHBoxLayout()
        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(
            lambda: self._send("state", lambda c: c.state()))
        refresh_row.addWidget(self.refresh_btn)
        self.auto_refresh_chk = QCheckBox(
            f"Auto-refresh /state every {POLL_INTERVAL_MS} ms")
        self.auto_refresh_chk.setChecked(True)
        self.auto_refresh_chk.toggled.connect(self._on_auto_refresh_toggled)
        refresh_row.addWidget(self.auto_refresh_chk)
        refresh_row.addStretch(1)
        status_grid.addLayout(refresh_row, 3, 0, 1, 8)
        root.addWidget(status_box)

        # --- control panels, row 1: Rotate / Jog / Home & SetPos
        panels_row = QHBoxLayout()

        rotate_box = QGroupBox("Rotate  (/rotate)")
        rotate_grid = QGridLayout(rotate_box)
        self.rotate_joint = self._joint_spin()
        self.rotate_dir = self._dir_combo()
        self.rotate_deg = self._deg_spin()
        self.rotate_rpm = self._rpm_spin()
        rotate_grid.addWidget(QLabel("Joint:"), 0, 0)
        rotate_grid.addWidget(self.rotate_joint, 0, 1)
        rotate_grid.addWidget(QLabel("Dir:"), 1, 0)
        rotate_grid.addWidget(self.rotate_dir, 1, 1)
        rotate_grid.addWidget(QLabel("Degrees:"), 2, 0)
        rotate_grid.addWidget(self.rotate_deg, 2, 1)
        rotate_grid.addWidget(QLabel("RPM:"), 3, 0)
        rotate_grid.addWidget(self.rotate_rpm, 3, 1)
        self.rotate_btn = QPushButton("Rotate")
        self.rotate_btn.clicked.connect(self._on_rotate)
        rotate_grid.addWidget(self.rotate_btn, 4, 0, 1, 2)
        panels_row.addWidget(rotate_box)

        jog_box = QGroupBox("Jog  (/jog_start, /jog_stop)")
        jog_grid = QGridLayout(jog_box)
        self.jog_joint = self._joint_spin()
        self.jog_dir = self._dir_combo()
        self.jog_rpm = self._rpm_spin()
        jog_grid.addWidget(QLabel("Joint:"), 0, 0)
        jog_grid.addWidget(self.jog_joint, 0, 1)
        jog_grid.addWidget(QLabel("Dir:"), 1, 0)
        jog_grid.addWidget(self.jog_dir, 1, 1)
        jog_grid.addWidget(QLabel("RPM:"), 2, 0)
        jog_grid.addWidget(self.jog_rpm, 2, 1)
        self.jog_start_btn = QPushButton("Jog Start")
        self.jog_start_btn.clicked.connect(self._on_jog_start)
        jog_grid.addWidget(self.jog_start_btn, 3, 0, 1, 2)
        self.jog_stop_btn = QPushButton("Jog Stop (joint)")
        self.jog_stop_btn.clicked.connect(self._on_jog_stop)
        jog_grid.addWidget(self.jog_stop_btn, 4, 0, 1, 2)
        self.jog_stop_all_btn = QPushButton("Jog Stop ALL")
        self.jog_stop_all_btn.clicked.connect(self._on_jog_stop_all)
        jog_grid.addWidget(self.jog_stop_all_btn, 5, 0, 1, 2)
        panels_row.addWidget(jog_box)

        home_box = QGroupBox("Home / Set position  (/home, /setpos)")
        home_grid = QGridLayout(home_box)
        self.home_joint = self._joint_spin()
        home_grid.addWidget(QLabel("Joint:"), 0, 0)
        home_grid.addWidget(self.home_joint, 0, 1)
        self.home_btn = QPushButton("Home (zero position)")
        self.home_btn.setToolTip(
            "Logical home: sets the joint's position counter to 0. "
            "Not physical limit-switch homing.")
        self.home_btn.clicked.connect(self._on_home)
        home_grid.addWidget(self.home_btn, 1, 0, 1, 2)
        self.setpos_unit = QComboBox()
        self.setpos_unit.addItems(["deg", "steps"])
        home_grid.addWidget(QLabel("Unit:"), 2, 0)
        home_grid.addWidget(self.setpos_unit, 2, 1)
        self.setpos_value = QDoubleSpinBox()
        self.setpos_value.setRange(-1_000_000.0, 1_000_000.0)
        self.setpos_value.setDecimals(1)
        home_grid.addWidget(QLabel("Value:"), 3, 0)
        home_grid.addWidget(self.setpos_value, 3, 1)
        self.setpos_btn = QPushButton("Set Position")
        self.setpos_btn.setToolTip(
            "Aligns the firmware's software position with the real robot pose.")
        self.setpos_btn.clicked.connect(self._on_setpos)
        home_grid.addWidget(self.setpos_btn, 4, 0, 1, 2)
        panels_row.addWidget(home_box)

        root.addLayout(panels_row)

        # --- control panels, row 2: MoveJ / absolute steps
        panels_row2 = QHBoxLayout()

        movej_box = QGroupBox("MoveJ — relative multi-joint  (/movej)")
        movej_grid = QGridLayout(movej_box)
        self.movej_deltas: list[QDoubleSpinBox] = []
        for i in range(NUM_AXES):
            movej_grid.addWidget(QLabel(f"j{i} delta (deg):"), i % 2, (i // 2) * 2)
            spin = QDoubleSpinBox()
            spin.setRange(-3600.0, 3600.0)
            spin.setDecimals(1)
            spin.setToolTip("Positive = R direction, negative = L direction")
            movej_grid.addWidget(spin, i % 2, (i // 2) * 2 + 1)
            self.movej_deltas.append(spin)
        movej_grid.addWidget(QLabel("RPM:"), 2, 0)
        self.movej_rpm = self._rpm_spin()
        movej_grid.addWidget(self.movej_rpm, 2, 1)
        self.movej_btn = QPushButton("MoveJ")
        self.movej_btn.clicked.connect(self._on_movej)
        movej_grid.addWidget(self.movej_btn, 2, 2, 1, 2)
        panels_row2.addWidget(movej_box, stretch=1)

        cmd_box = QGroupBox("Absolute steps  (/cmd)")
        cmd_grid = QGridLayout(cmd_box)
        self.cmd_axis = self._joint_spin()
        self.cmd_steps = QSpinBox()
        self.cmd_steps.setRange(-1_000_000, 1_000_000)
        self.cmd_rpm = self._rpm_spin()
        cmd_grid.addWidget(QLabel("Axis:"), 0, 0)
        cmd_grid.addWidget(self.cmd_axis, 0, 1)
        cmd_grid.addWidget(QLabel("Target steps:"), 1, 0)
        cmd_grid.addWidget(self.cmd_steps, 1, 1)
        cmd_grid.addWidget(QLabel("RPM:"), 2, 0)
        cmd_grid.addWidget(self.cmd_rpm, 2, 1)
        self.cmd_btn = QPushButton("Send")
        self.cmd_btn.clicked.connect(self._on_cmd)
        cmd_grid.addWidget(self.cmd_btn, 3, 0, 1, 2)
        panels_row2.addWidget(cmd_box)

        scan_box = QGroupBox("Envelope map  (simulation sweep)")
        scan_grid = QGridLayout(scan_box)
        scan_grid.addWidget(QLabel("Min (deg):"), 0, 0)
        self.scan_min = QDoubleSpinBox()
        self.scan_min.setRange(-360.0, 360.0)
        self.scan_min.setValue(-180.0)
        self.scan_min.setDecimals(1)
        scan_grid.addWidget(self.scan_min, 0, 1)
        scan_grid.addWidget(QLabel("Max (deg):"), 0, 2)
        self.scan_max = QDoubleSpinBox()
        self.scan_max.setRange(-360.0, 360.0)
        self.scan_max.setValue(180.0)
        self.scan_max.setDecimals(1)
        scan_grid.addWidget(self.scan_max, 0, 3)
        scan_grid.addWidget(QLabel("Step (deg):"), 1, 0)
        self.scan_step = QDoubleSpinBox()
        self.scan_step.setRange(1.0, 180.0)
        self.scan_step.setValue(30.0)
        self.scan_step.setDecimals(1)
        self.scan_step.setToolTip(
            "Sweep resolution per joint. Configurations grow as "
            "(range/step + 1)^4 — e.g. step 30 over ±180 = 28 561 poses.")
        scan_grid.addWidget(self.scan_step, 1, 1)
        self.scan_progress_label = QLabel("idle")
        scan_grid.addWidget(self.scan_progress_label, 1, 2, 1, 2)
        self.scan_btn = QPushButton("Map envelope")
        self.scan_btn.setToolTip(
            "Run a headless PyBullet sweep of all joint combinations and "
            "export envelope_map.json / envelope_map.csv")
        self.scan_btn.setEnabled(SIM_AVAILABLE)
        self.scan_btn.clicked.connect(self._on_scan_clicked)
        scan_grid.addWidget(self.scan_btn, 2, 0, 1, 4)
        panels_row2.addWidget(scan_box)

        root.addLayout(panels_row2)

        # --- safety buttons (always enabled)
        safety_row = QHBoxLayout()
        self.stop_btn = QPushButton("STOP  (Space)")
        self.stop_btn.setMinimumHeight(56)
        self.stop_btn.setStyleSheet(
            "background-color: #e6a700; color: black; font-size: 16pt; "
            "font-weight: bold;")
        self.stop_btn.clicked.connect(self._on_stop)
        safety_row.addWidget(self.stop_btn)
        self.estop_btn = QPushButton("E-STOP  (Esc)")
        self.estop_btn.setMinimumHeight(56)
        self.estop_btn.setStyleSheet(
            "background-color: #c40000; color: white; font-size: 16pt; "
            "font-weight: bold;")
        self.estop_btn.clicked.connect(self._on_estop)
        safety_row.addWidget(self.estop_btn)
        root.addLayout(safety_row)

        # --- log
        log_box = QGroupBox("Log")
        log_layout = QVBoxLayout(log_box)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(2000)
        self.log_view.setFont(QFont("Consolas", 9))
        log_layout.addWidget(self.log_view)
        root.addWidget(log_box, stretch=1)

        self.setCentralWidget(central)

    @staticmethod
    def _joint_spin() -> QSpinBox:
        spin = QSpinBox()
        spin.setRange(0, 3)
        return spin

    @staticmethod
    def _dir_combo() -> QComboBox:
        combo = QComboBox()
        combo.addItems(["R", "L"])
        return combo

    @staticmethod
    def _deg_spin() -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(0.1, 3600.0)
        spin.setValue(10.0)
        spin.setDecimals(1)
        return spin

    @staticmethod
    def _rpm_spin() -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(0.1, 1000.0)
        spin.setValue(10.0)
        spin.setDecimals(1)
        return spin

    def _build_shortcuts(self) -> None:
        stop_sc = QShortcut(QKeySequence(Qt.Key_Space), self)
        stop_sc.setContext(Qt.ApplicationShortcut)
        stop_sc.activated.connect(self._on_stop)
        estop_sc = QShortcut(QKeySequence(Qt.Key_Escape), self)
        estop_sc.setContext(Qt.ApplicationShortcut)
        estop_sc.activated.connect(self._on_estop)

    # ------------------------------------------------------------- plumbing

    def _log(self, line: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.log_view.appendPlainText(f"[{ts}] {line}")

    def _browse_urdf(self) -> None:
        start_dir = self.urdf_edit.text().strip()
        path, _ = QFileDialog.getOpenFileName(
            self, "Select robot URDF", start_dir,
            "URDF files (*.urdf);;All files (*.*)")
        if not path:
            return
        self.urdf_edit.setText(path)
        self._save_urdf_path(path)
        self._log(f"URDF path set: {path}")
        if self.sim_enable_chk.isChecked():
            self._restart_sim()

    def _on_urdf_path_edited(self) -> None:
        path = self.urdf_edit.text().strip()
        if path:
            self._save_urdf_path(path)

    def _save_urdf_path(self, path: str) -> None:
        self.settings.setValue("urdf_path", path)
        self.settings.sync()

    def _load_urdf(self) -> None:
        """Apply the current path: save it and (re)start the preview."""
        path = self.urdf_edit.text().strip()
        if not path:
            self._log("URDF path is empty")
            return
        self._save_urdf_path(path)
        self._log(f"URDF path saved: {path}")
        if not SIM_AVAILABLE:
            return
        # Ensure preview is on, then restart with the new file.
        if not self.sim_enable_chk.isChecked():
            self.sim_enable_chk.setChecked(True)  # triggers _on_sim_toggled
        else:
            self._restart_sim()

    def _restart_sim(self) -> None:
        was_on = self.sim is not None or self.sim_enable_chk.isChecked()
        self._stop_sim()
        if was_on:
            self._start_sim()

    def _start_sim(self) -> None:
        if not SIM_AVAILABLE:
            return
        if self.sim is not None:
            self._stop_sim()
        urdf = self.urdf_edit.text().strip()
        if not urdf:
            self._log("Cannot start preview: URDF path is empty")
            return
        self._save_urdf_path(urdf)
        self.settings.setValue("sim_enabled", True)
        self.settings.sync()
        self.sim = RobotSim(
            urdf,
            on_log=self._log,
            on_closed=self._on_sim_window_closed,
            on_collision=self._on_collision,
            on_pose=self._on_sim_pose,
            on_tip=self._on_tip_pose,
        )
        self.sim.start()
        self._log(f"Starting PyBullet 3D preview with: {urdf}")
        self.collision_label.setText("checking…")
        self.collision_label.setStyleSheet("")
        self._update_control_enable()

    def _stop_sim(self) -> None:
        if self.sim is None:
            return
        self.sim.stop()
        self.sim = None
        self.collision_label.setText("—")
        self.collision_label.setStyleSheet("")
        self.collision_label.setToolTip("")
        self.tip_label.setText("—")
        self.tip_label.setToolTip("")
        if self.sim_only:
            self.sim_only_chk.blockSignals(True)
            self.sim_only_chk.setChecked(False)
            self.sim_only_chk.blockSignals(False)
            self.sim_only = False
            self.settings.setValue("sim_only", False)
            self.settings.sync()
            self._log("Sim only ended (preview stopped)")
        self._update_control_enable()

    # ------------------------------------------------------- envelope scan

    def _on_scan_clicked(self) -> None:
        if self.scan_thread is not None:
            self.scan_thread.cancel()
            self.scan_btn.setEnabled(False)  # re-enabled on finish
            self.scan_progress_label.setText("cancelling…")
            return

        urdf = self.urdf_edit.text().strip()
        if not urdf:
            self._log("Cannot map envelope: URDF path is empty")
            return
        lo, hi = self.scan_min.value(), self.scan_max.value()
        if hi <= lo:
            self._log("Envelope scan: max must be greater than min")
            return

        self.scan_thread = EnvelopeScanThread(
            urdf, lo, hi, self.scan_step.value())
        self.scan_thread.log_message.connect(self._log)
        self.scan_thread.progress.connect(self._on_scan_progress)
        self.scan_thread.finished_scan.connect(self._on_scan_finished)
        self.scan_thread.start()
        self.scan_btn.setText("Cancel scan")
        self.scan_progress_label.setText("starting…")

    def _on_scan_progress(self, done: int, total: int) -> None:
        pct = 100.0 * done / total if total else 0.0
        self.scan_progress_label.setText(f"{done}/{total}  ({pct:.0f}%)")

    def _on_scan_finished(self, json_path: str, csv_path: str,
                          n_points: int, n_collisions: int) -> None:
        thread = self.scan_thread
        self.scan_thread = None
        if thread is not None:
            thread.wait(2000)
        self.scan_btn.setText("Map envelope")
        self.scan_btn.setEnabled(SIM_AVAILABLE)
        if json_path:
            self.scan_progress_label.setText(
                f"done — {n_points} poses, {n_collisions} collisions")
            self._log(f"Envelope map saved: {json_path}")
            self._log(f"Envelope map saved: {csv_path}")
        else:
            self.scan_progress_label.setText("failed / cancelled")

    def _on_collision(self, colliding: bool, summary: str) -> None:
        if colliding:
            self.collision_label.setText("COLLISION")
            self.collision_label.setStyleSheet(
                "color: #c40000; font-weight: bold;")
            self.collision_label.setToolTip(summary)
            self._log(f"COLLISION: {summary}")
        else:
            self.collision_label.setText("clear")
            self.collision_label.setStyleSheet("color: #080; font-weight: bold;")
            self.collision_label.setToolTip("")
            self._log("Collision cleared")

    def _on_sim_pose(self, pos_deg, moving: bool) -> None:
        """Live joint angles from PyBullet (used in Sim only, and as fallback)."""
        if self.connected and not self.sim_only:
            return  # real /state is authoritative when connected
        if not isinstance(pos_deg, (list, tuple)):
            return
        self.state_label.setText("SIM")
        self.faults_label.setText("0")
        self.moving_label.setText("YES" if moving else "no")
        self.moving_label.setStyleSheet("font-weight: bold;" if moving else "")
        for i, lbl in enumerate(self.pos_labels):
            if i < len(pos_deg):
                lbl.setText(f"{float(pos_deg[i]):.1f}")
            else:
                lbl.setText("?")

    def _on_tip_pose(self, tip_xyz) -> None:
        if not isinstance(tip_xyz, (list, tuple)) or len(tip_xyz) < 3:
            self.tip_label.setText("—")
            return
        self.tip_label.setText(
            f"x={float(tip_xyz[0]):.3f}  y={float(tip_xyz[1]):.3f}  "
            f"z={float(tip_xyz[2]):.3f}")
        self.tip_label.setToolTip("World position of URDF tool_tip frame")

    def _on_sim_window_closed(self) -> None:
        """PyBullet window was closed by the user / OpenGL died — keep Qt alive."""
        # Drop the dead facade. Block the checkbox signal so we don't call stop()
        # again (thread already finished).
        self.sim = None
        self.collision_label.setText("—")
        self.collision_label.setStyleSheet("")
        self.collision_label.setToolTip("")
        self.tip_label.setText("—")
        self.tip_label.setToolTip("")
        if self.sim_enable_chk.isChecked():
            self.sim_enable_chk.blockSignals(True)
            self.sim_enable_chk.setChecked(False)
            self.sim_enable_chk.blockSignals(False)
            self.settings.setValue("sim_enabled", False)
            self.settings.sync()
        if self.sim_only:
            self.sim_only_chk.blockSignals(True)
            self.sim_only_chk.setChecked(False)
            self.sim_only_chk.blockSignals(False)
            self.sim_only = False
            self.settings.setValue("sim_only", False)
            self.settings.sync()
            self._log("Sim only ended (PyBullet window closed)")
        self._update_control_enable()

    def _on_sim_toggled(self, checked: bool) -> None:
        self.settings.setValue("sim_enabled", checked)
        self.settings.sync()
        if checked:
            self._start_sim()
        else:
            self._stop_sim()

    def _on_sim_only_toggled(self, checked: bool) -> None:
        self.settings.setValue("sim_only", checked)
        self.settings.sync()
        if checked:
            self._enter_sim_only()
        else:
            self.sim_only = False
            if not self.connected:
                self.state_label.setText("—")
                self.faults_label.setText("—")
                self.moving_label.setText("—")
                for lbl in self.pos_labels:
                    lbl.setText("—")
            self._update_control_enable()
            self._log("Sim only off — reconnect to the robot to send HTTP commands")

    def _enter_sim_only(self, startup: bool = False) -> None:
        if not SIM_AVAILABLE:
            self.sim_only_chk.blockSignals(True)
            self.sim_only_chk.setChecked(False)
            self.sim_only_chk.blockSignals(False)
            return
        # Leave the real robot connection so we never mix live HTTP with sim-only.
        if self.connected:
            self.poll_timer.stop()
            self.connected = False
            self.client = None
        if not self.sim_enable_chk.isChecked():
            self.sim_enable_chk.setChecked(True)  # starts preview
        self.sim_only = True
        self._update_control_enable()
        if not startup:
            self._log("Sim only ON — GUI drives PyBullet only (no robot HTTP)")

    def _update_control_enable(self) -> None:
        """Enable motion buttons when connected to robot OR in Sim only mode."""
        live = self.connected and not self.sim_only
        offline_sim = self.sim_only
        can_move = live or offline_sim

        if self.sim_only:
            self.conn_label.setText("SIM ONLY")
            self.conn_label.setStyleSheet("color: #06c; font-weight: bold;")
        elif self.connected:
            self.conn_label.setText("CONNECTED")
            self.conn_label.setStyleSheet("color: #080; font-weight: bold;")
        else:
            self.conn_label.setText("DISCONNECTED")
            self.conn_label.setStyleSheet("color: #b00; font-weight: bold;")
            if not offline_sim:
                self.state_label.setText("—")
                self.faults_label.setText("—")
                self.moving_label.setText("—")
                for lbl in self.pos_labels:
                    lbl.setText("—")

        for widget in (self.rotate_btn, self.cmd_btn,
                       self.jog_start_btn, self.jog_stop_btn,
                       self.jog_stop_all_btn, self.home_btn, self.setpos_btn,
                       self.movej_btn):
            widget.setEnabled(can_move)
        # Refresh is HTTP /state only
        self.refresh_btn.setEnabled(live)
        self.connect_btn.setEnabled(not self.sim_only)
        self.url_edit.setEnabled(not self.sim_only)

    def _robot_live(self) -> bool:
        return self.connected and not self.sim_only and self.client is not None

    def _send(self, tag: str, call: Callable[[ArmClient], ApiResult],
              log_request: bool = True) -> None:
        """Dispatch an API call to the thread pool (skipped in Sim only)."""
        if self.sim_only:
            return
        if self.client is None:
            self._log(f"{tag}: not connected (press Connect first, or use Sim only)")
            return
        client = self.client
        worker = _RequestWorker(tag, lambda: call(client))
        worker.signals.finished.connect(self._on_result)
        if log_request and tag != "poll":
            self._log(f"-> {tag}")
        self.pool.start(worker)

    # -------------------------------------------------------------- actions

    def _on_connect(self) -> None:
        if self.sim_only:
            self._log("Leave Sim only mode before connecting to the robot")
            return
        try:
            url = normalize_base_url(self.url_edit.text())
        except ValidationError as exc:
            self._log(f"Invalid base URL: {exc}")
            return
        self.client = ArmClient(url)
        self.settings.setValue("base_url", url)
        self.url_edit.setText(url)
        self.poll_failures = 0
        self._log(f"Connecting to {url} ...")
        self._send("connect-uptime", lambda c: c.uptime(), log_request=False)

    def _on_rotate(self) -> None:
        j = self.rotate_joint.value()
        d = self.rotate_dir.currentText()
        deg = self.rotate_deg.value()
        rpm = self.rotate_rpm.value()
        if self.sim:
            self.sim.rotate(j, d, deg, rpm)
            if self.sim_only:
                self._log(f"sim rotate j{j} {d} {deg}deg @{rpm}rpm")
                return
        self._send("rotate", lambda c: c.rotate(j, d, deg, rpm))

    def _on_cmd(self) -> None:
        if self.sim_only:
            self._log("sim: /cmd (steps) has no degree mapping — use Rotate/MoveJ/SetPos deg")
            return
        self._send("cmd", lambda c, a=self.cmd_axis.value(),
                   s=self.cmd_steps.value(),
                   rpm=self.cmd_rpm.value(): c.cmd(a, s, rpm))

    def _on_jog_start(self) -> None:
        j = self.jog_joint.value()
        d = self.jog_dir.currentText()
        rpm = self.jog_rpm.value()
        if self.sim:
            self.sim.jog_start(j, d, rpm)
            if self.sim_only:
                self._log(f"sim jog_start j{j} {d} @{rpm}rpm")
                return
        self._send("jog_start", lambda c: c.jog_start(j, d, rpm))

    def _on_jog_stop(self) -> None:
        j = self.jog_joint.value()
        if self.sim:
            self.sim.jog_stop(j)
            if self.sim_only:
                self._log(f"sim jog_stop j{j}")
                return
        self._send("jog_stop", lambda c: c.jog_stop(j))

    def _on_jog_stop_all(self) -> None:
        if self.sim:
            self.sim.jog_stop()
            if self.sim_only:
                self._log("sim jog_stop ALL")
                return
        self._send("jog_stop ALL", lambda c: c.jog_stop())

    def _on_home(self) -> None:
        j = self.home_joint.value()
        if self.sim:
            self.sim.home(j)
            if self.sim_only:
                self._log(f"sim home j{j}")
                return
        self._send("home", lambda c: c.home(j))

    def _on_setpos(self) -> None:
        joint = self.home_joint.value()
        value = self.setpos_value.value()
        if self.setpos_unit.currentText() == "deg":
            if self.sim:
                self.sim.setpos_deg(joint, value)
                if self.sim_only:
                    self._log(f"sim setpos j{joint} {value}deg")
                    return
            self._send("setpos", lambda c: c.setpos(joint, deg=value))
        else:
            if self.sim_only:
                self._log("sim: setpos steps not supported — switch unit to deg")
                return
            self._send("setpos", lambda c: c.setpos(joint, steps=int(value)))

    def _on_movej(self) -> None:
        deltas = [spin.value() for spin in self.movej_deltas]
        if all(d == 0.0 for d in deltas):
            self._log("movej: enter at least one non-zero jN delta")
            return
        rpm = self.movej_rpm.value()
        if self.sim:
            self.sim.movej(rpm, *deltas)
            if self.sim_only:
                self._log(f"sim movej @{rpm}rpm deltas={deltas}")
                return
        self._send("movej", lambda c: c.movej(rpm, *deltas))

    def _on_stop(self) -> None:
        if self.sim:
            self.sim.stop_motion()
            if self.sim_only:
                self._log("sim STOP")
                return
        self._send("STOP", lambda c: c.stop())

    def _on_estop(self) -> None:
        if self.sim:
            self.sim.stop_motion()
            if self.sim_only:
                self._log("sim ESTOP")
                return
        self._send("ESTOP", lambda c: c.estop())

    def _on_auto_refresh_toggled(self, checked: bool) -> None:
        if checked and self._robot_live():
            self.poll_timer.start()
        else:
            self.poll_timer.stop()

    def _poll_state(self) -> None:
        if self.poll_in_flight or not self._robot_live():
            return
        self.poll_in_flight = True
        self._send("poll", lambda c: c.state(), log_request=False)

    # -------------------------------------------------------------- results

    @Slot(str, object)
    def _on_result(self, tag: str, result: ApiResult) -> None:
        if tag == "poll":
            self._handle_poll_result(result)
            return

        if tag == "connect-uptime":
            if result.ok:
                up = result.json or {}
                self._log(f"Connected. Uptime: {up.get('d', '?')}d "
                          f"{up.get('h', '?')}h {up.get('m', '?')}m "
                          f"{up.get('s', '?')}s")
                self.connected = True
                self._update_control_enable()
                self.poll_failures = 0
                self._send("state", lambda c: c.state(), log_request=False)
                if self.auto_refresh_chk.isChecked():
                    self.poll_timer.start()
            else:
                self._log(f"Connect failed: {result.message}")
                self.connected = False
                self._update_control_enable()
                self.poll_timer.stop()
            return

        if tag == "state":
            if result.ok:
                self._apply_state(result)
                self._log(f"state: {result.text.strip()}")
            else:
                self._log(f"state failed: {result.message}")
            return

        # motion / safety commands
        self._log(f"<- {tag}: {result.message}")

    def _handle_poll_result(self, result: ApiResult) -> None:
        self.poll_in_flight = False
        if result.ok:
            if self.poll_failures > 0:
                self._log("State polling recovered")
            self.poll_failures = 0
            self._apply_state(result)
            return
        self.poll_failures += 1
        if self.poll_failures == 1:
            self._log(f"Poll failed (retrying): {result.message}")
        if self.poll_failures >= POLL_FAILURES_BEFORE_DISCONNECT and self.connected:
            self._log(f"Lost connection after {self.poll_failures} failed polls")
            self.connected = False
            self._update_control_enable()
            self.poll_timer.stop()

    def _apply_state(self, result: ApiResult) -> None:
        data = result.json
        if not isinstance(data, dict):
            return
        if self.sim_only:
            return  # sim pose stream owns the status panel
        if not self.connected:
            self.connected = True
            self._update_control_enable()
        self.state_label.setText(str(data.get("state", "?")))
        faults = data.get("faults", 0)
        self.faults_label.setText(str(faults))
        self.faults_label.setStyleSheet(
            "color: #b00; font-weight: bold;" if faults else "")
        moving = data.get("moving", False)
        self.moving_label.setText("YES" if moving else "no")
        self.moving_label.setStyleSheet("font-weight: bold;" if moving else "")
        positions = data.get("pos_deg", [])
        for i, lbl in enumerate(self.pos_labels):
            lbl.setText(str(positions[i]) if i < len(positions) else "?")
        if self.sim and positions:
            self.sim.sync_state(positions, moving)

    # ------------------------------------------------------------ lifecycle

    def closeEvent(self, event) -> None:
        self.poll_timer.stop()
        if self.scan_thread is not None:
            self.scan_thread.cancel()
            self.scan_thread.wait(3000)
            self.scan_thread = None
        # Persist current URDF path even if preview was never restarted.
        path = self.urdf_edit.text().strip()
        if path:
            self._save_urdf_path(path)
        # Stop sim first so PyBullet disconnects before Qt tears down OpenGL/context.
        self._stop_sim()
        self.pool.waitForDone(1000)
        super().closeEvent(event)


def run(enable_sim: bool = True) -> int:
    app = QApplication([])
    window = MainWindow(enable_sim=enable_sim)
    window.show()
    return app.exec()
