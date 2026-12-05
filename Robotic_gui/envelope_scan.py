"""Envelope mapping: sweep every joint combination, record tip + collisions.

Runs headless (PyBullet DIRECT) in its own QThread so it never disturbs the
live preview window. For each joint configuration it resets the joints,
computes the tool-tip position by forward kinematics and checks self/world
collisions. Results are exported to JSON and CSV so the map can later be
fed back into the robot's envelope limits.
"""

from __future__ import annotations

import csv
import itertools
import json
import os
import time
from datetime import datetime, timezone

from PySide6.QtCore import QThread, Signal

from sim_view import (FIRMWARE_JOINT_NAMES, NUM_JOINTS, PROJECT_DIR,
                      TIP_ANCHOR_CANDIDATES, check_collisions,
                      ensure_collision_urdf, resolve_urdf_path)
from tool_tip import find_tool_tip_link, resolve_tip_anchor, world_pose_from_anchor

BASE_POSITION = (0.0, 0.0, 1.0)  # must match the preview's loadURDF base
PROGRESS_EVERY_N = 200


def scan_values(min_deg: float, max_deg: float, step_deg: float) -> list[float]:
    """Inclusive range of joint angles, e.g. -180..180 step 45."""
    if step_deg <= 0:
        step_deg = 45.0
    values: list[float] = []
    v = min_deg
    while v <= max_deg + 1e-9:
        values.append(round(v, 6))
        v += step_deg
    return values


class EnvelopeScanThread(QThread):
    """Sweeps the full joint space in a DIRECT PyBullet client."""

    progress = Signal(int, int)          # configs done, total
    log_message = Signal(str)
    # json_path, csv_path, total points, collision count ("" paths on failure)
    finished_scan = Signal(str, str, int, int)

    def __init__(self, urdf_path: str, min_deg: float, max_deg: float,
                 step_deg: float, out_dir: str = PROJECT_DIR):
        super().__init__()
        self.urdf_path = urdf_path
        self.min_deg = float(min_deg)
        self.max_deg = float(max_deg)
        self.step_deg = float(step_deg)
        self.out_dir = out_dir
        self._cancel = False

    def cancel(self) -> None:
        self._cancel = True

    def run(self) -> None:
        try:
            import pybullet as p
            import pybullet_data
        except ImportError:
            self.log_message.emit("PyBullet not installed — cannot scan envelope.")
            self.finished_scan.emit("", "", 0, 0)
            return

        client = -1
        try:
            resolved = resolve_urdf_path(self.urdf_path)
            collision_urdf, _ = ensure_collision_urdf(resolved)

            tip_link = find_tool_tip_link(resolved)
            tip_local = None
            if tip_link:
                tip_local = resolve_tip_anchor(
                    resolved, tip_link, TIP_ANCHOR_CANDIDATES)

            client = p.connect(p.DIRECT)
            p.setAdditionalSearchPath(pybullet_data.getDataPath())
            plane_id = p.loadURDF("plane.urdf")

            load_flags = (
                p.URDF_USE_SELF_COLLISION
                | p.URDF_USE_SELF_COLLISION_EXCLUDE_ALL_PARENTS
                | p.URDF_MERGE_FIXED_LINKS
            )
            model_id = p.loadURDF(
                collision_urdf, list(BASE_POSITION),
                useFixedBase=True, flags=load_flags)
            if model_id < 0:
                raise RuntimeError(f"Failed to load URDF: {collision_urdf}")

            joint_indices = self._map_joints(p, model_id)
            tip_joint_idx = joint_indices[3]  # tool_tip merges into j3's child

            values = scan_values(self.min_deg, self.max_deg, self.step_deg)
            total = len(values) ** NUM_JOINTS
            self.log_message.emit(
                f"Envelope scan started: {len(values)} steps/joint "
                f"({self.min_deg:g}..{self.max_deg:g} deg, step "
                f"{self.step_deg:g}) = {total} configurations.")
            self.progress.emit(0, total)

            points: list[dict] = []
            n_collisions = 0
            t0 = time.monotonic()
            done = 0

            for combo in itertools.product(values, repeat=NUM_JOINTS):
                if self._cancel:
                    self.log_message.emit(
                        f"Envelope scan cancelled after {done}/{total} configs.")
                    break

                for j in range(NUM_JOINTS):
                    p.resetJointState(
                        model_id, joint_indices[j],
                        targetValue=combo[j] * 3.141592653589793 / 180.0)
                p.performCollisionDetection()

                colliding, summary, _ = check_collisions(p, model_id, plane_id)
                if colliding:
                    n_collisions += 1

                ls = p.getLinkState(
                    model_id, tip_joint_idx, computeForwardKinematics=1)
                anchor_pos, anchor_orn = ls[4], ls[5]
                if tip_local is not None:
                    _, local_pos, local_rot = tip_local
                    tip_pos, _ = world_pose_from_anchor(
                        anchor_pos, anchor_orn, local_pos, local_rot)
                else:
                    tip_pos = anchor_pos

                # Store tip relative to the robot base mount so the map is
                # robot-centric (independent of where the sim places it).
                rel = [round(tip_pos[i] - BASE_POSITION[i], 5) for i in range(3)]
                points.append({
                    "deg": list(combo),
                    "tip_xyz": rel,
                    "collision": colliding,
                    "info": summary if colliding else "",
                })

                done += 1
                if done % PROGRESS_EVERY_N == 0:
                    self.progress.emit(done, total)

            self.progress.emit(done, total)
            elapsed = time.monotonic() - t0

            json_path, csv_path = self._write_outputs(
                resolved, values, points, n_collisions)
            self.log_message.emit(
                f"Envelope scan done: {done} configs in {elapsed:.1f}s, "
                f"{n_collisions} collisions. Saved "
                f"{os.path.basename(json_path)} and {os.path.basename(csv_path)}.")
            self.finished_scan.emit(json_path, csv_path, done, n_collisions)
        except Exception as exc:  # noqa: BLE001 - report any scan failure to GUI
            self.log_message.emit(f"Envelope scan failed: {exc}")
            self.finished_scan.emit("", "", 0, 0)
        finally:
            if client >= 0:
                try:
                    p.disconnect(client)
                except Exception:
                    pass

    def _map_joints(self, p, model_id: int) -> list[int]:
        name_to_idx: dict[str, int] = {}
        for idx in range(p.getNumJoints(model_id)):
            name = p.getJointInfo(model_id, idx)[1].decode("utf-8")
            name_to_idx[name] = idx
        missing = [n for n in FIRMWARE_JOINT_NAMES if n not in name_to_idx]
        if missing:
            raise RuntimeError(f"URDF missing joints: {', '.join(missing)}")
        return [name_to_idx[n] for n in FIRMWARE_JOINT_NAMES]

    def _write_outputs(self, urdf_path: str, values: list[float],
                       points: list[dict], n_collisions: int
                       ) -> tuple[str, str]:
        os.makedirs(self.out_dir, exist_ok=True)
        json_path = os.path.join(self.out_dir, "envelope_map.json")
        csv_path = os.path.join(self.out_dir, "envelope_map.csv")

        payload = {
            "meta": {
                "urdf": urdf_path,
                "generated": datetime.now(timezone.utc).isoformat(),
                "joint_names": list(FIRMWARE_JOINT_NAMES),
                "min_deg": self.min_deg,
                "max_deg": self.max_deg,
                "step_deg": self.step_deg,
                "values_per_joint": values,
                "tip_frame": "relative to robot base mount, meters",
                "num_points": len(points),
                "num_collisions": n_collisions,
            },
            "points": points,
        }
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, separators=(",", ":"))

        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [f"{n}_deg" for n in FIRMWARE_JOINT_NAMES]
                + ["tip_x_m", "tip_y_m", "tip_z_m", "collision", "info"])
            for pt in points:
                writer.writerow(
                    pt["deg"] + pt["tip_xyz"]
                    + [1 if pt["collision"] else 0, pt["info"]])
        return json_path, csv_path
