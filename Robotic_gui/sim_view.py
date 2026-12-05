"""PyBullet 3D preview that mirrors GUI motion commands.

Runs in a background QThread with its own PyBullet GUI window. Firmware
joint indices 0..3 map to URDF joints j0_revolute, j1, j2, j3.

Closing the PyBullet window (or an OpenGL glitch) must not crash the Qt
app: the loop checks isConnected(), avoids getJointState(), and exits
cleanly on any pybullet.error.
"""

from __future__ import annotations

import math
import os
import queue
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from glob import glob
from typing import Callable, Optional

from PySide6.QtCore import QThread, Signal

from tool_tip import (ToolAxesDrawer, find_tool_tip_link, resolve_tip_anchor,
                      world_pose_from_anchor)

NUM_JOINTS = 4
FIRMWARE_JOINT_NAMES = ("j0_revolute", "j1", "j2", "j3")
# After MERGE_FIXED_LINKS, tool_tip is folded into this revolute child link.
TIP_ANCHOR_CANDIDATES = ("5mm_flange", "part_1_1", "part_1", "j3")
SIM_HZ = 120.0  # Lower rate is more stable with PyBullet GUI on Windows
MOTOR_FORCE = 500.0
COLLISION_CHECK_EVERY_N = 6  # ~20 Hz at 120 Hz sim
POSE_EMIT_EVERY_N = 6        # ~20 Hz pose telemetry to the GUI
AXIS_DRAW_EVERY_N = 3
COLLISION_LOG_COOLDOWN_S = 1.0

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))


def default_urdf_path() -> str:
    """Pick the first URDF path that exists on this machine."""
    candidates = [
        os.path.join(PROJECT_DIR, "URDF", "main_assm", "urdf", "main_assm.urdf"),
        os.path.join(
            PROJECT_DIR, "robot_models", "main_assm", "main_assm", "urdf",
            "main_assm.urdf"),
        os.path.expanduser(
            r"~\source\repos\PyBullet-Robo-Raybe\robot_models\main_assm"
            r"\main_assm\urdf\main_assm.urdf"),
    ]
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path)
    return os.path.abspath(candidates[0])


def resolve_urdf_path(urdf_path: str) -> str:
    if os.path.isabs(urdf_path):
        candidate = urdf_path
    else:
        candidate = os.path.join(PROJECT_DIR, urdf_path)
    candidate = os.path.abspath(candidate)
    if os.path.isfile(candidate):
        return candidate

    urdf_name = os.path.basename(urdf_path)
    search_roots = [
        os.path.join(PROJECT_DIR, "URDF"),
        os.path.join(PROJECT_DIR, "robot_models"),
        PROJECT_DIR,
    ]
    matches: list[str] = []
    for root in search_roots:
        matches.extend(
            glob(os.path.join(root, "**", urdf_name), recursive=True))
    files = [os.path.abspath(p) for p in matches if os.path.isfile(p)]
    # Prefer the real URDF over generated .collision.urdf
    files = [p for p in files if not p.endswith(".collision.urdf")]
    if len(files) == 1:
        return files[0]
    if files:
        return files[0]

    raise FileNotFoundError(f"URDF not found: {urdf_path}")


def rpm_to_rad_per_sec(rpm: float) -> float:
    return rpm * 2.0 * math.pi / 60.0


def deg_to_rad(deg: float) -> float:
    return math.radians(deg)


def dir_sign(direction: str) -> float:
    return 1.0 if direction.strip().upper() == "R" else -1.0


def check_collisions(p, model_id: int, plane_id: int
                     ) -> tuple[bool, str, set[int]]:
    """Return (colliding, summary, link indices involved).

    Mesh-vs-mesh rarely shows up in getContactPoints, so self-collision
    uses getClosestPoints between non-adjacent chain segments. Adjacent
    pairs (parent/child) are skipped — CAD assemblies usually
    interpenetrate at joint interfaces.
    """
    world_hits: list[str] = []
    self_hits: list[str] = []
    hot_links: set[int] = set()
    # Controllable chain after MERGE_FIXED_LINKS: base(-1) + joints 0..3
    chain = [-1] + list(range(NUM_JOINTS))

    try:
        for c in p.getContactPoints(bodyA=model_id, bodyB=plane_id):
            distance = float(c[8])
            force = float(c[9]) if len(c) > 9 else 0.0
            if distance > 1e-4 and force <= 0.0:
                continue
            link_a = int(c[3])
            # Mild base/floor touch is fine for a fixed-base arm.
            if link_a < 0 and distance > -2e-3:
                continue
            hot_links.add(link_a)
            world_hits.append(f"link{link_a}<->plane")
    except Exception:
        pass

    try:
        for i, la in enumerate(chain):
            for lb in chain[i + 2:]:  # skip self and immediate neighbor
                closest = p.getClosestPoints(
                    bodyA=model_id, bodyB=model_id,
                    distance=0.0,  # only report penetrating / touching
                    linkIndexA=la, linkIndexB=lb,
                )
                for c in closest:
                    dist = float(c[8])
                    if dist > -1e-4:
                        continue
                    hot_links.add(la)
                    hot_links.add(lb)
                    self_hits.append(f"link{la}<->link{lb}")
                    break
    except Exception:
        pass

    parts: list[str] = []
    if self_hits:
        uniq = sorted(set(self_hits))[:4]
        more = "" if len(set(self_hits)) <= 4 else "..."
        parts.append("SELF " + ", ".join(uniq) + more)
    if world_hits:
        uniq = sorted(set(world_hits))[:4]
        more = "" if len(set(world_hits)) <= 4 else "..."
        parts.append("WORLD " + ", ".join(uniq) + more)

    if not parts:
        return False, "clear", set()
    return True, " | ".join(parts), hot_links


def ensure_collision_urdf(src_path: str) -> tuple[str, bool]:
    """Return a URDF path that has collision geometry.

    This robot's OnShape export only has <visual> meshes. PyBullet needs
    <collision> shapes to detect contacts, so we write a sibling file that
    copies each visual mesh into a collision block when missing.
    """
    tree = ET.parse(src_path)
    root = tree.getroot()
    added = 0
    for link in root.findall("link"):
        if link.find("collision") is not None:
            continue
        visual = link.find("visual")
        if visual is None:
            continue
        geom = visual.find("geometry")
        if geom is None:
            continue
        collision = ET.SubElement(link, "collision")
        origin = visual.find("origin")
        if origin is not None:
            collision.append(ET.fromstring(ET.tostring(origin)))
        collision.append(ET.fromstring(ET.tostring(geom)))
        added += 1

    if added == 0:
        return src_path, False

    out_path = os.path.join(
        os.path.dirname(src_path),
        os.path.splitext(os.path.basename(src_path))[0] + ".collision.urdf",
    )
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return out_path, True


@dataclass(frozen=True)
class SyncState:
    pos_deg: tuple[float, ...]
    moving: bool


@dataclass(frozen=True)
class Rotate:
    joint: int
    direction: str
    deg: float
    rpm: float


@dataclass(frozen=True)
class MoveJ:
    rpm: float
    deltas: tuple[float, float, float, float]


@dataclass(frozen=True)
class Home:
    joint: int


@dataclass(frozen=True)
class SetPosDeg:
    joint: int
    deg: float


@dataclass(frozen=True)
class JogStart:
    joint: int
    direction: str
    rpm: float


@dataclass(frozen=True)
class JogStop:
    joint: Optional[int] = None  # None => all joints


@dataclass(frozen=True)
class StopMotion:
    pass


SimCommand = SyncState | Rotate | MoveJ | Home | SetPosDeg | JogStart | JogStop | StopMotion


class PyBulletSimThread(QThread):
    """Owns the PyBullet client and simulation loop."""

    log_message = Signal(str)
    ready = Signal(bool)
    closed = Signal()  # GUI window closed or connection lost
    # colliding, summary text ("clear" when not colliding)
    collision_alert = Signal(bool, str)
    # pos_deg tuple (4 floats), moving bool
    pose_update = Signal(object, bool)
    # tip XYZ in meters (or None if unknown)
    tip_pose = Signal(object)

    def __init__(self, urdf_path: str):
        super().__init__()
        self.urdf_path = urdf_path
        self._cmds: queue.Queue[Optional[SimCommand]] = queue.Queue()
        self._running = True
        self._client_id = -1
        self._highlighted_links: set[int] = set()

    def enqueue(self, cmd: SimCommand) -> None:
        if self._running:
            self._cmds.put(cmd)

    def stop_sim(self) -> None:
        self._running = False
        try:
            self._cmds.put_nowait(None)
        except queue.Full:
            pass

    def run(self) -> None:
        try:
            import pybullet as p
            import pybullet_data
        except ImportError:
            self.log_message.emit("PyBullet not installed — 3D preview disabled.")
            self.ready.emit(False)
            return

        pb_error = getattr(p, "error", Exception)
        try:
            resolved = resolve_urdf_path(self.urdf_path)
            tip_link = find_tool_tip_link(resolved)
            tip_local = None  # (anchor_name, local_pos, local_rot)
            tip_joint_idx = None
            if tip_link:
                tip_local = resolve_tip_anchor(
                    resolved, tip_link, TIP_ANCHOR_CANDIDATES)
            collision_urdf, injected = ensure_collision_urdf(resolved)
            if injected:
                self.log_message.emit(
                    "URDF had no collision meshes — generated "
                    f"{os.path.basename(collision_urdf)} from visuals.")

            # Restrict window size a bit; huge default viewports are flaky on some GPUs.
            self._client_id = p.connect(
                p.GUI, options="--width=960 --height=720 --window_title=Arm Preview")
            if self._client_id < 0:
                raise RuntimeError("Failed to open PyBullet GUI.")

            # Prefer less GUI chrome — fewer OpenGL resources to tip over.
            try:
                p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
                p.configureDebugVisualizer(p.COV_ENABLE_TINY_RENDERER, 0)
                p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 0)
            except pb_error:
                pass

            p.setAdditionalSearchPath(pybullet_data.getDataPath())
            p.setGravity(0, 0, -9.81)
            p.setRealTimeSimulation(0)
            plane_id = p.loadURDF("plane.urdf")

            urdf_dir = os.path.dirname(resolved)
            p.setAdditionalSearchPath(os.path.dirname(urdf_dir))
            load_flags = (
                p.URDF_USE_SELF_COLLISION
                | p.URDF_USE_SELF_COLLISION_EXCLUDE_ALL_PARENTS
                | p.URDF_MERGE_FIXED_LINKS
            )
            model_id = p.loadURDF(
                collision_urdf, [0, 0, 1], useFixedBase=True, flags=load_flags)
            if model_id < 0:
                raise RuntimeError(f"Failed to load URDF: {collision_urdf}")

            joint_indices = self._map_joints(p, model_id)
            # After merge, tip is on j3's child (5mm_flange).
            tip_joint_idx = joint_indices[3]

            axes = ToolAxesDrawer()
            if tip_link and tip_local is not None:
                self.log_message.emit(
                    f"Recognized tool frame '{tip_link}' "
                    f"(anchor={tip_local[0]}, axes XYZ shown).")
            elif tip_link:
                self.log_message.emit(
                    f"Found '{tip_link}' in URDF but could not attach to "
                    "merged arm — axes disabled.")
            else:
                self.log_message.emit(
                    "No tool_tip link in URDF — add a Mate Connector named "
                    "tool_tip and re-export.")

            p.resetDebugVisualizerCamera(
                cameraDistance=1.5, cameraYaw=45, cameraPitch=-30,
                cameraTargetPosition=[0, 0, 0.5],
            )

            pos_deg = [0.0] * NUM_JOINTS
            target_deg = [0.0] * NUM_JOINTS
            move_rpm = [10.0] * NUM_JOINTS
            jogging = [False] * NUM_JOINTS
            jog_rpm = [10.0] * NUM_JOINTS
            jog_sign = [1.0] * NUM_JOINTS
            animating = [False] * NUM_JOINTS  # local motion in progress

            self._apply_all_positions(p, model_id, joint_indices, pos_deg)
            self.log_message.emit(f"PyBullet preview: {resolved}")
            self.log_message.emit("Collision detection enabled (self + world).")
            self.ready.emit(True)

            dt = 1.0 / SIM_HZ
            tick = 0
            was_colliding = False
            last_log_t = 0.0
            last_summary = "clear"

            while self._running:
                if not self._still_connected(p):
                    self.log_message.emit(
                        "PyBullet window closed — preview stopped "
                        "(control GUI is still fine).")
                    break

                try:
                    self._drain_commands(
                        p, model_id, joint_indices,
                        pos_deg, target_deg, move_rpm,
                        jogging, jog_rpm, jog_sign, animating,
                    )
                    self._sim_step(
                        p, model_id, joint_indices,
                        pos_deg, target_deg, move_rpm,
                        jogging, jog_rpm, jog_sign, animating, dt,
                    )
                    p.stepSimulation()

                    tick += 1
                    if tick % POSE_EMIT_EVERY_N == 0:
                        moving_now = any(jogging) or any(animating)
                        self.pose_update.emit(tuple(pos_deg), moving_now)

                    if (tip_local is not None and tip_joint_idx is not None
                            and tick % AXIS_DRAW_EVERY_N == 0):
                        try:
                            st = p.getLinkState(
                                model_id, tip_joint_idx,
                                computeForwardKinematics=True)
                            tip_pos, tip_orn = world_pose_from_anchor(
                                st[4], st[5], tip_local[1], tip_local[2])
                            axes.draw(p, tip_pos, tip_orn)
                            if tick % POSE_EMIT_EVERY_N == 0:
                                self.tip_pose.emit(tuple(
                                    round(v, 4) for v in tip_pos))
                        except pb_error:
                            pass

                    if tick % COLLISION_CHECK_EVERY_N == 0:
                        colliding, summary, links = self._check_collisions(
                            p, model_id, plane_id)
                        self._update_highlights(p, model_id, links)
                        if colliding != was_colliding or (
                                colliding and summary != last_summary
                                and (time.monotonic() - last_log_t)
                                >= COLLISION_LOG_COOLDOWN_S):
                            self.collision_alert.emit(colliding, summary)
                            if colliding:
                                last_log_t = time.monotonic()
                                last_summary = summary
                            else:
                                last_summary = "clear"
                            was_colliding = colliding
                except pb_error as exc:
                    # Typical after the GUI/browser dies: "request actual state failed"
                    self.log_message.emit(
                        f"PyBullet disconnected ({exc}) — preview stopped.")
                    break

                time.sleep(dt)

        except Exception as exc:
            self.log_message.emit(f"PyBullet preview failed: {exc}")
            self.ready.emit(False)
        finally:
            self._running = False
            self._safe_disconnect()
            self.closed.emit()
            self.ready.emit(False)

    def _safe_disconnect(self) -> None:
        if self._client_id < 0:
            return
        try:
            import pybullet as p
            if p.isConnected(self._client_id):
                try:
                    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
                except Exception:
                    pass
                p.disconnect(self._client_id)
        except Exception:
            pass
        self._client_id = -1

    @staticmethod
    def _still_connected(p) -> bool:
        try:
            return bool(p.isConnected())
        except Exception:
            return False

    @staticmethod
    def _map_joints(p, model_id: int) -> list[int]:
        name_to_idx: dict[str, int] = {}
        for idx in range(p.getNumJoints(model_id)):
            name = p.getJointInfo(model_id, idx)[1].decode("utf-8")
            name_to_idx[name] = idx
        missing = [n for n in FIRMWARE_JOINT_NAMES if n not in name_to_idx]
        if missing:
            raise RuntimeError(f"URDF missing joints: {', '.join(missing)}")
        return [name_to_idx[n] for n in FIRMWARE_JOINT_NAMES]

    def _check_collisions(self, p, model_id: int, plane_id: int
                          ) -> tuple[bool, str, set[int]]:
        """Return (colliding, summary, link indices to highlight).

        Mesh-vs-mesh rarely shows up in getContactPoints, so self-collision
        uses getClosestPoints between non-adjacent chain segments. Adjacent
        pairs (parent/child) are skipped — CAD assemblies usually
        interpenetrate at joint interfaces.
        """
        return check_collisions(p, model_id, plane_id)

    def _update_highlights(self, p, model_id: int, hot_links: set[int]) -> None:
        """Tint colliding links red; restore previously highlighted ones."""
        try:
            to_clear = self._highlighted_links - hot_links
            to_set = hot_links - self._highlighted_links
            for link in to_clear:
                p.changeVisualShape(
                    model_id, link, rgbaColor=[0.75, 0.75, 0.8, 1.0])
            for link in to_set:
                p.changeVisualShape(
                    model_id, link, rgbaColor=[1.0, 0.15, 0.1, 1.0])
            self._highlighted_links = set(hot_links)
        except Exception:
            pass

    def _drain_commands(
        self, p, model_id, joint_indices,
        pos_deg, target_deg, move_rpm,
        jogging, jog_rpm, jog_sign, animating,
    ) -> None:
        while True:
            try:
                cmd = self._cmds.get_nowait()
            except queue.Empty:
                break
            if cmd is None:
                self._running = False
                break
            self._handle_command(
                cmd, p, model_id, joint_indices,
                pos_deg, target_deg, move_rpm,
                jogging, jog_rpm, jog_sign, animating,
            )

    def _handle_command(
        self, cmd: SimCommand, p, model_id, joint_indices,
        pos_deg, target_deg, move_rpm,
        jogging, jog_rpm, jog_sign, animating,
    ) -> None:
        if isinstance(cmd, SyncState):
            # Don't yank joints that are mid local motion unless the robot
            # reports it is idle (moving=False) — then snap to truth.
            for i in range(min(NUM_JOINTS, len(cmd.pos_deg))):
                if (jogging[i] or animating[i]) and cmd.moving:
                    continue
                pos_deg[i] = float(cmd.pos_deg[i])
                target_deg[i] = pos_deg[i]
                jogging[i] = False
                animating[i] = False
                self._hold_joint(p, model_id, joint_indices[i], pos_deg[i])
            return

        if isinstance(cmd, Rotate):
            j = cmd.joint
            if not 0 <= j < NUM_JOINTS:
                return
            delta = dir_sign(cmd.direction) * cmd.deg
            target_deg[j] = pos_deg[j] + delta
            move_rpm[j] = max(0.1, cmd.rpm)
            jogging[j] = False
            animating[j] = True
            return

        if isinstance(cmd, MoveJ):
            for i in range(NUM_JOINTS):
                if cmd.deltas[i] != 0.0:
                    target_deg[i] = pos_deg[i] + cmd.deltas[i]
                    move_rpm[i] = max(0.1, cmd.rpm)
                    jogging[i] = False
                    animating[i] = True
            return

        if isinstance(cmd, Home):
            j = cmd.joint
            if not 0 <= j < NUM_JOINTS:
                return
            target_deg[j] = 0.0
            move_rpm[j] = 10.0
            jogging[j] = False
            animating[j] = True
            return

        if isinstance(cmd, SetPosDeg):
            j = cmd.joint
            if not 0 <= j < NUM_JOINTS:
                return
            target_deg[j] = cmd.deg
            pos_deg[j] = cmd.deg
            jogging[j] = False
            animating[j] = False
            self._hold_joint(p, model_id, joint_indices[j], cmd.deg)
            return

        if isinstance(cmd, JogStart):
            j = cmd.joint
            if not 0 <= j < NUM_JOINTS:
                return
            jogging[j] = True
            animating[j] = True
            jog_rpm[j] = max(0.1, cmd.rpm)
            jog_sign[j] = dir_sign(cmd.direction)
            return

        if isinstance(cmd, JogStop):
            joints = range(NUM_JOINTS) if cmd.joint is None else (cmd.joint,)
            for j in joints:
                if not 0 <= j < NUM_JOINTS:
                    continue
                jogging[j] = False
                animating[j] = False
                target_deg[j] = pos_deg[j]
                self._hold_joint(p, model_id, joint_indices[j], pos_deg[j])
            return

        if isinstance(cmd, StopMotion):
            for j in range(NUM_JOINTS):
                jogging[j] = False
                animating[j] = False
                target_deg[j] = pos_deg[j]
                self._hold_joint(p, model_id, joint_indices[j], pos_deg[j])

    def _sim_step(
        self, p, model_id, joint_indices,
        pos_deg, target_deg, move_rpm,
        jogging, jog_rpm, jog_sign, animating, dt,
    ) -> None:
        for j in range(NUM_JOINTS):
            pb_idx = joint_indices[j]
            if jogging[j]:
                # Integrate locally — never call getJointState (that request
                # is what usually prints "request actual state failed").
                step_deg = math.degrees(
                    jog_sign[j] * rpm_to_rad_per_sec(jog_rpm[j]) * dt)
                pos_deg[j] += step_deg
                target_deg[j] = pos_deg[j]
                self._hold_joint(p, model_id, pb_idx, pos_deg[j])
                continue

            if abs(pos_deg[j] - target_deg[j]) < 0.05:
                pos_deg[j] = target_deg[j]
                animating[j] = False
                self._hold_joint(p, model_id, pb_idx, pos_deg[j])
                continue

            max_step = rpm_to_rad_per_sec(move_rpm[j]) * dt
            max_step_deg = math.degrees(max_step)
            diff = target_deg[j] - pos_deg[j]
            step = max(-max_step_deg, min(max_step_deg, diff))
            pos_deg[j] += step
            animating[j] = True
            self._hold_joint(p, model_id, pb_idx, pos_deg[j])

    @staticmethod
    def _hold_joint(p, model_id: int, joint_idx: int, deg: float) -> None:
        p.setJointMotorControl2(
            model_id, joint_idx, p.POSITION_CONTROL,
            targetPosition=deg_to_rad(deg), force=MOTOR_FORCE,
        )

    @staticmethod
    def _apply_all_positions(p, model_id: int, joint_indices: list[int],
                             pos_deg: list[float]) -> None:
        for j, pb_idx in enumerate(joint_indices):
            PyBulletSimThread._hold_joint(p, model_id, pb_idx, pos_deg[j])


class RobotSim:
    """GUI-thread facade for the PyBullet worker."""

    def __init__(self, urdf_path: str,
                 on_log: Optional[Callable[[str], None]] = None,
                 on_closed: Optional[Callable[[], None]] = None,
                 on_collision: Optional[Callable[[bool, str], None]] = None,
                 on_pose: Optional[Callable[[object, bool], None]] = None,
                 on_tip: Optional[Callable[[object], None]] = None):
        self.urdf_path = urdf_path
        self._on_log = on_log
        self._on_closed = on_closed
        self._on_collision = on_collision
        self._on_pose = on_pose
        self._on_tip = on_tip
        self._thread: Optional[PyBulletSimThread] = None
        self.active = False
        self._stopping = False

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stopping = False
        self._thread = PyBulletSimThread(self.urdf_path)
        if self._on_log:
            self._thread.log_message.connect(self._on_log)
        if self._on_collision:
            self._thread.collision_alert.connect(self._on_collision)
        if self._on_pose:
            self._thread.pose_update.connect(self._on_pose)
        if self._on_tip:
            self._thread.tip_pose.connect(self._on_tip)
        self._thread.ready.connect(self._on_ready)
        self._thread.closed.connect(self._handle_closed)
        self._thread.start()

    def stop(self) -> None:
        if self._thread is None:
            return
        self._stopping = True
        self.active = False
        self._thread.stop_sim()
        if not self._thread.wait(5000):
            # Last resort — don't hang the Qt UI forever on a stuck OpenGL loop.
            self._thread.terminate()
            self._thread.wait(1000)
        self._thread = None

    def _on_ready(self, ok: bool) -> None:
        self.active = ok and not self._stopping

    def _handle_closed(self) -> None:
        self.active = False
        # If the user closed the PyBullet window themselves, clean up facade
        # so a new preview can be started from the checkbox.
        if not self._stopping and self._on_closed:
            self._on_closed()

    def _send(self, cmd: SimCommand) -> None:
        if self._thread is not None and self.active:
            self._thread.enqueue(cmd)

    def sync_state(self, pos_deg: list, moving: bool = False) -> None:
        if not pos_deg or not self.active:
            return
        padded = tuple(float(pos_deg[i]) if i < len(pos_deg) else 0.0
                       for i in range(NUM_JOINTS))
        self._send(SyncState(padded, moving))

    def rotate(self, joint: int, direction: str, deg: float, rpm: float) -> None:
        self._send(Rotate(joint, direction, deg, rpm))

    def movej(self, rpm: float, j0: float, j1: float, j2: float, j3: float) -> None:
        self._send(MoveJ(rpm, (j0, j1, j2, j3)))

    def home(self, joint: int) -> None:
        self._send(Home(joint))

    def setpos_deg(self, joint: int, deg: float) -> None:
        self._send(SetPosDeg(joint, deg))

    def jog_start(self, joint: int, direction: str, rpm: float) -> None:
        self._send(JogStart(joint, direction, rpm))

    def jog_stop(self, joint: Optional[int] = None) -> None:
        self._send(JogStop(joint))

    def stop_motion(self) -> None:
        self._send(StopMotion())
