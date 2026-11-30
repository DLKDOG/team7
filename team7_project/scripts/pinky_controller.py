"""Isaac Sim Precision Controller for 1-2 Pinky Pro Mobile Robots.

Modeled after the Team 9 PrecisionE0509Controller architecture:
1. Purges ghost/stale objects from World.scene registry and prevents duplicate event loops.
2. Automatically repairs URDF import Fix-Base-Link issue (disables fixed root_joint and moves
   ArticulationRootAPI onto base_footprint) and tunes wheel/caster angular drive gains.
3. Provides continuous velocity sliders (v, w), timed step moves (0.5s short push + auto brake),
   and active zero-velocity braking.
4. Auto-discovers 1 or 2 Pinky Pro robots (/World/pinky, /World/pinky1, /World/pinky2), includes
   a 1-click Robot 2 clone/align button, 2-player keyboard teleop (WASD / IJKL), and Arena Reset.

Usage in Isaac Sim:
  1. Open [Window -> Script Editor]
  2. Click [File -> Open] and select this script (pinky_controller.py)
  3. Click [Run] (or press Ctrl + Enter)
"""

import carb.input
import omni.appwindow
import omni.kit.app
import omni.kit.commands
import omni.timeline
import omni.ui as ui
import omni.usd
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

try:
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation as Articulation
    from isaacsim.core.utils.types import ArticulationAction
except ImportError:
    from omni.isaac.core import World
    from omni.isaac.core.articulations import Articulation
    from omni.isaac.core.utils.types import ArticulationAction


# =====================================================================
# 1. Pinky Pro Physical Constants & Joint Drive Gains (from URDF/Xacro)
# =====================================================================
WHEEL_RADIUS = 0.028          # [m] Main drive wheel radius (28 mm)
WHEEL_SEPARATION = 0.0961     # [m] Left-to-right wheel track width (96.1 mm)
MAX_LIN_SPEED = 0.40          # [m/s] Max linear velocity on slider
MAX_ANG_SPEED_DEG = 180.0     # [deg/s] Max angular velocity on slider

# Format: "joint_name": (stiffness, damping, max_force)
DRIVE_GAINS = {
    # Main drive wheels: stiffness MUST be 0.0 for pure velocity control
    "l_wheel_joint": (0.0, 1000.0, 20.0),
    "r_wheel_joint": (0.0, 1000.0, 20.0),
    # Rear passive caster joints: stiffness=0.0, damping=0.0 for free rotation
    "caster_rotate_joint": (0.0, 0.0, 0.0),
    "caster_wheel_joint": (0.0, 0.0, 0.0),
}

# Default ground arena (Z = 0.0) positions for goals and 40mm cubes
INITIAL_GOALS = {
    "/World/yellow_goal_1": (-0.05, 0.30, 0.0),
    "/World/yellow_goal_2": (0.05, 0.30, 0.0),
    "/World/red_goal_1": (-0.25, 0.10, 0.0),
    "/World/red_goal_2": (-0.25, 0.20, 0.0),
    "/World/blue_goal_1": (0.25, 0.10, 0.0),
    "/World/blue_goal_2": (0.25, 0.20, 0.0),
}

INITIAL_CUBES = {
    "/World/red_cube_1": (0.10, 0.15, 0.02),
    "/World/red_cube_2": (-0.10, 0.15, 0.02),
    "/World/blue_cube_1": (0.10, 0.05, 0.02),
    "/World/blue_cube_2": (0.00, 0.15, 0.02),
    "/World/yellow_cube_1": (0.00, 0.10, 0.02),
    "/World/yellow_cube_2": (0.20, 0.15, 0.02),
}


def yaw_to_quat_wxyz(yaw_deg: float) -> np.ndarray:
    """Convert Z-axis yaw angle (deg) to Isaac Sim quaternion [w, x, y, z]."""
    half = np.deg2rad(yaw_deg) * 0.5
    return np.array([np.cos(half), 0.0, 0.0, np.sin(half)], dtype=np.float32)


def quat_wxyz_to_yaw_deg(q) -> float:
    """Extract Z-axis yaw angle (deg) from quaternion [w, x, y, z]."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return float(np.rad2deg(np.arctan2(siny_cosp, cosy_cosp)))


def _set_usd_pose(prim: Usd.Prim, pos_xyz, yaw_deg: float = 0.0):
    """Safely set USD prim translation, orientation, and zero velocities."""
    if not prim or not prim.IsValid():
        return
    t_attr = prim.GetAttribute("xformOp:translate")
    if t_attr and t_attr.IsValid():
        t_attr.Set(Gf.Vec3d(*pos_xyz))
    else:
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*pos_xyz))

    o_attr = prim.GetAttribute("xformOp:orient")
    if o_attr and o_attr.IsValid():
        w, x, y, z = yaw_to_quat_wxyz(yaw_deg)
        if str(o_attr.GetTypeName()) == "quatd":
            o_attr.Set(Gf.Quatd(float(w), float(x), float(y), float(z)))
        else:
            o_attr.Set(Gf.Quatf(float(w), float(x), float(y), float(z)))

    for vel_name in ("physics:velocity", "physics:angularVelocity"):
        v_attr = prim.GetAttribute(vel_name)
        if v_attr and v_attr.IsValid():
            v_attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))


def purge_ghost_objects_from_scene():
    """Remove stale or invalid prim entries from World.scene._scene_registry."""
    world = World.instance()
    if not world or not hasattr(world.scene, "_scene_registry"):
        return

    registry = world.scene._scene_registry
    stage = omni.usd.get_context().get_stage()

    for attr_name in dir(registry):
        attr = getattr(registry, attr_name)
        if isinstance(attr, dict):
            dead_keys = []
            for k, obj in list(attr.items()):
                prim_path = getattr(obj, "prim_path", None)
                if k.startswith("pinky_") or k == "e0509_robot":
                    dead_keys.append(k)
                elif prim_path and (not stage or not stage.GetPrimAtPath(str(prim_path)).IsValid()):
                    dead_keys.append(k)
                elif prim_path and ("/World/Bottom" in str(prim_path) or "/World/e0509" in str(prim_path)):
                    dead_keys.append(k)

            for k in dead_keys:
                attr.pop(k, None)
                print(f"[CleanUp] Removed stale scene registry object: {k}")


def discover_pinky_prims(stage: Usd.Stage) -> list:
    """Find all Pinky Pro robot root prims directly under /World."""
    world_prim = stage.GetPrimAtPath("/World")
    if not world_prim.IsValid():
        return []
    found = []
    for child in world_prim.GetChildren():
        name = child.GetName()
        if "pinky" in name.lower() and child.GetPrimAtPath("base_footprint").IsValid():
            found.append(child.GetPath().pathString)
    return sorted(found)


# =====================================================================
# 2. Main Controller Class
# =====================================================================
class PrecisionPinkyController:
    def __init__(self):
        # Clean up any previous controller instance to avoid duplicate update subscriptions
        prev = globals().get("precision_pinky_app")
        if prev is not None and hasattr(prev, "shutdown"):
            try:
                prev.shutdown()
            except Exception:
                pass

        purge_ghost_objects_from_scene()

        self.timeline = omni.timeline.get_timeline_interface()
        self.world = World.instance() or World()

        self.robot_paths = []
        self.articulations = {}       # {bot_key: Articulation}
        self.wheel_indices = {}       # {bot_key: [l_idx, r_idx]}
        self.target_vw = {}           # {bot_key: [v_mps, w_degps]}
        self.motion_states = {}       # {bot_key: dict | None} for timed step moves
        self.ui_models = {}           # {bot_key: {"v": model, "w": model, "pose_lbl": Label}}
        self._is_ready = False

        self._keyboard_enabled = True
        self._pressed_keys = set()
        self._update_sub = None
        self._kbd_sub = None
        self.window = None

        self._setup_robots_in_stage()
        self._build_ui()
        self._bind_events()

    # ---------- Initialization & Physics Repair ----------
    def _setup_robots_in_stage(self):
        stage = omni.usd.get_context().get_stage()
        if not stage:
            raise RuntimeError("No active USD Stage found.")

        self.robot_paths = discover_pinky_prims(stage)
        if not self.robot_paths:
            print("[Warning] No Pinky robot found under /World. Please import pinky_pro.urdf first.")
            return

        # Stop timeline temporarily if root_joint Fix-Base repair is required
        was_playing = self.timeline.is_playing()
        need_root_fix = any(
            stage.GetPrimAtPath(f"{p}/root_joint").IsValid()
            and stage.GetPrimAtPath(f"{p}/root_joint").HasAPI(UsdPhysics.ArticulationRootAPI)
            for p in self.robot_paths
        )
        if need_root_fix and was_playing:
            self.timeline.stop()

        for r_path in self.robot_paths:
            self._repair_mobile_base_and_gains(stage, r_path)

        purge_ghost_objects_from_scene()
        self.articulations.clear()
        self.wheel_indices.clear()

        for r_path in self.robot_paths:
            bot_key = r_path.split("/")[-1]
            art_path = f"{r_path}/base_footprint"
            scene_name = f"pinky_art_{bot_key}"
            self.articulations[bot_key] = self.world.scene.add(
                Articulation(prim_path=art_path, name=scene_name)
            )
            self.target_vw.setdefault(bot_key, [0.0, 0.0])
            self.motion_states[bot_key] = None

        self._is_ready = False
        if not self.timeline.is_playing():
            self.timeline.play()

    def _repair_mobile_base_and_gains(self, stage: Usd.Stage, robot_path: str):
        """1) Unfix root_joint if Fix Base Link was enabled during URDF import, and move
              ArticulationRootAPI to base_footprint so the robot can drive freely.
           2) Configure velocity drive gains on main wheels and free rotation on casters.
        """
        root_joint = stage.GetPrimAtPath(f"{robot_path}/root_joint")
        base_fp = stage.GetPrimAtPath(f"{robot_path}/base_footprint")

        if root_joint.IsValid():
            if root_joint.HasAPI(UsdPhysics.ArticulationRootAPI):
                root_joint.RemoveAPI(UsdPhysics.ArticulationRootAPI)
                print(f"[FixBase Repair] Removed fixed ArticulationRoot from {robot_path}/root_joint")
            j_api = UsdPhysics.Joint(root_joint)
            j_api.CreateJointEnabledAttr(False)
            j_api.CreateExcludeFromArticulationAttr(True)

        if base_fp.IsValid():
            if not base_fp.HasAPI(UsdPhysics.ArticulationRootAPI):
                UsdPhysics.ArticulationRootAPI.Apply(base_fp)
                print(f"[MobileRoot] Applied ArticulationRootAPI to {robot_path}/base_footprint")
            mass_api = UsdPhysics.MassAPI(base_fp)
            mass_api.CreateMassAttr(0.01)
            mass_api.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))

        for prim in stage.Traverse():
            if not prim.IsValid():
                continue
            p_str = prim.GetPath().pathString
            p_name = prim.GetName()
            if p_str.startswith(robot_path) and p_name in DRIVE_GAINS:
                stiffness, damping, max_force = DRIVE_GAINS[p_name]
                drive_api = UsdPhysics.DriveAPI.Get(prim, "angular")
                if not drive_api:
                    drive_api = UsdPhysics.DriveAPI.Apply(prim, "angular")
                drive_api.CreateStiffnessAttr(float(stiffness))
                drive_api.CreateDampingAttr(float(damping))
                if max_force > 0.0:
                    drive_api.CreateMaxForceAttr(float(max_force))

    def _ensure_initialized(self) -> bool:
        if not self.timeline.is_playing() or not self.articulations:
            self._is_ready = False
            return False

        if not self._is_ready:
            try:
                for bot_key, art in self.articulations.items():
                    art.initialize()
                    if art.get_joint_positions() is None:
                        return False
                    dofs = list(art.dof_names)
                    l_candidates = [i for i, n in enumerate(dofs) if "l_wheel_joint" in n]
                    r_candidates = [i for i, n in enumerate(dofs) if "r_wheel_joint" in n]
                    if not l_candidates or not r_candidates:
                        print(f"[Error] Wheel joints not found for {bot_key}. DOFs={dofs}")
                        return False
                    self.wheel_indices[bot_key] = [l_candidates[0], r_candidates[0]]
                self._is_ready = True
                print(f"[Success] Pinky Pro physics tensors connected! Wheel Indices = {self.wheel_indices}")
            except Exception:
                self._is_ready = False

        return self._is_ready

    # ---------- Differential Drive Kinematics & Commands ----------
    def _apply_vw(self, bot_key: str, lin_v: float, ang_w_deg: float):
        """Convert linear vel v [m/s] and angular vel w [deg/s] to wheel velocities [rad/s]."""
        art = self.articulations.get(bot_key)
        idx = self.wheel_indices.get(bot_key)
        if art is None or idx is None:
            return
        w_rad = np.deg2rad(ang_w_deg)
        wl = (lin_v - 0.5 * w_rad * WHEEL_SEPARATION) / WHEEL_RADIUS
        wr = (lin_v + 0.5 * w_rad * WHEEL_SEPARATION) / WHEEL_RADIUS
        action = ArticulationAction(
            joint_velocities=np.array([wl, wr], dtype=np.float32),
            joint_indices=idx,
        )
        art.apply_action(action)

    def _stop_bot(self, bot_key: str):
        """Apply immediate zero-velocity active braking to stop without coasting."""
        self.motion_states[bot_key] = None
        self.target_vw[bot_key] = [0.0, 0.0]
        if bot_key in self.ui_models:
            self.ui_models[bot_key]["v"].as_float = 0.0
            self.ui_models[bot_key]["w"].as_float = 0.0
        if self._is_ready:
            self._apply_vw(bot_key, 0.0, 0.0)

    def _stop_all(self):
        for k in list(self.articulations.keys()):
            self._stop_bot(k)

    def _start_step_move(self, bot_key: str, lin_v: float, ang_w_deg: float, duration: float):
        """Execute a timed step move (for short push-and-observe loops) then auto-brake."""
        if not self._ensure_initialized():
            return
        self.motion_states[bot_key] = {
            "v": float(lin_v),
            "w_deg": float(ang_w_deg),
            "duration": max(0.05, float(duration)),
            "elapsed": 0.0,
        }

    def _on_slider_changed(self, bot_key: str):
        if bot_key not in self.ui_models:
            return
        self.motion_states[bot_key] = None
        v = self.ui_models[bot_key]["v"].as_float
        w = self.ui_models[bot_key]["w"].as_float
        self.target_vw[bot_key] = [v, w]

    # ---------- Arena Utilities: Clone Robot 2 & Reset Arena ----------
    def _spawn_second_pinky_and_align(self):
        """Duplicate Robot 1 into /World/pinky2 if only 1 robot exists, and align both at start."""
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        self.timeline.stop()
        prims = discover_pinky_prims(stage)
        if not prims:
            print("[Error] No source Pinky robot found to clone.")
            return

        bot1_path = prims[0]
        if len(prims) < 2:
            bot2_path = "/World/pinky2" if bot1_path != "/World/pinky2" else "/World/pinky1"
            omni.kit.commands.execute("CopyPrimCommand", path_from=bot1_path, path_to=bot2_path)
            print(f"[Spawn] Cloned Robot 2: {bot1_path} -> {bot2_path}")
            prims = discover_pinky_prims(stage)

        # Align Bot 1 at (-0.18, -0.25) and Bot 2 at (+0.18, -0.25), facing +Y (Yaw = 90 deg)
        starts = [(-0.18, -0.25, 0.005, 90.0), (0.18, -0.25, 0.005, 90.0)]
        for i, p_str in enumerate(prims[:2]):
            x, y, z, yaw = starts[i]
            _set_usd_pose(stage.GetPrimAtPath(p_str), (x, y, z), yaw)
            _set_usd_pose(stage.GetPrimAtPath(f"{p_str}/base_footprint"), (0.0, 0.0, 0.0), 0.0)

        self._setup_robots_in_stage()
        self._rebuild_ui()

    def _reset_arena_objects(self):
        """Reset all 6 cubes, 6 goalposts, and robots to their initial ground positions."""
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        self._stop_all()
        was_playing = self.timeline.is_playing()
        if was_playing:
            self.timeline.stop()

        for path, xyz in INITIAL_GOALS.items():
            _set_usd_pose(stage.GetPrimAtPath(path), xyz, 0.0)
        for path, xyz in INITIAL_CUBES.items():
            _set_usd_pose(stage.GetPrimAtPath(path), xyz, 0.0)

        starts = [(-0.18, -0.25, 0.005, 90.0), (0.18, -0.25, 0.005, 90.0)]
        for i, p_str in enumerate(discover_pinky_prims(stage)[:2]):
            x, y, z, yaw = starts[i]
            _set_usd_pose(stage.GetPrimAtPath(p_str), (x, y, z), yaw)
            _set_usd_pose(stage.GetPrimAtPath(f"{p_str}/base_footprint"), (0.0, 0.0, 0.0), 0.0)

        self._is_ready = False
        if was_playing:
            self.timeline.play()
        print("[Reset] Cubes, goals, and robots restored to initial positions.")

    # ---------- Frame Update & Keyboard Teleop ----------
    def _bind_events(self):
        app = omni.kit.app.get_app()
        self._update_sub = app.get_update_event_stream().create_subscription_to_pop(
            self._on_sim_update, name="pinky_precision_loop"
        )
        appwindow = omni.appwindow.get_default_app_window()
        if appwindow:
            input_iface = carb.input.acquire_input_interface()
            keyboard = appwindow.get_keyboard()
            if keyboard:
                self._kbd_sub = input_iface.subscribe_to_keyboard_events(keyboard, self._on_keyboard_event)

    def _on_keyboard_event(self, event, *args, **kwargs) -> bool:
        if not self._keyboard_enabled:
            return True
        if event.type in (carb.input.KeyboardEventType.KEY_PRESS, carb.input.KeyboardEventType.KEY_REPEAT):
            self._pressed_keys.add(event.input)
            if event.input == carb.input.KeyboardInput.SPACE:
                self._stop_all()
        elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
            self._pressed_keys.discard(event.input)
        return True

    def _compute_kbd_vw(self, bot_idx: int):
        """Bot 0 uses W/A/S/D; Bot 1 uses I/J/K/L."""
        K = carb.input.KeyboardInput
        v, w = 0.0, 0.0
        used = False
        if bot_idx == 0:
            if K.W in self._pressed_keys:
                v += 0.22; used = True
            if K.S in self._pressed_keys:
                v -= 0.18; used = True
            if K.A in self._pressed_keys:
                w += 110.0; used = True
            if K.D in self._pressed_keys:
                w -= 110.0; used = True
        elif bot_idx == 1:
            if K.I in self._pressed_keys:
                v += 0.22; used = True
            if K.K in self._pressed_keys:
                v -= 0.18; used = True
            if K.J in self._pressed_keys:
                w += 110.0; used = True
            if K.L in self._pressed_keys:
                w -= 110.0; used = True
        return used, v, w

    def _on_sim_update(self, event):
        if not self._ensure_initialized():
            return

        dt = event.payload.get("dt", 1.0 / 60.0)
        bot_keys = list(self.articulations.keys())

        for idx, bot_key in enumerate(bot_keys):
            kbd_used, kv, kw = self._compute_kbd_vw(idx)
            m_state = self.motion_states.get(bot_key)

            if kbd_used:
                self.motion_states[bot_key] = None
                cmd_v, cmd_w = kv, kw
            elif m_state is not None:
                m_state["elapsed"] += dt
                if m_state["elapsed"] >= m_state["duration"]:
                    self._stop_bot(bot_key)
                    cmd_v, cmd_w = 0.0, 0.0
                else:
                    cmd_v, cmd_w = m_state["v"], m_state["w_deg"]
            else:
                cmd_v, cmd_w = self.target_vw.get(bot_key, [0.0, 0.0])

            self._apply_vw(bot_key, cmd_v, cmd_w)

            if bot_key in self.ui_models:
                try:
                    pos, quat = self.articulations[bot_key].get_world_pose()
                    yaw = quat_wxyz_to_yaw_deg(quat)
                    self.ui_models[bot_key]["pose_lbl"].text = (
                        f"Pose: X={pos[0]:+.2f}m, Y={pos[1]:+.2f}m | Yaw={yaw:+.1f} deg"
                    )
                except Exception:
                    pass

    # ---------- Pure ASCII UI Layout ----------
    def _rebuild_ui(self):
        if self.window is not None:
            self.window.visible = False
            self.window.destroy()
            self.window = None
        self._build_ui()

    def _build_ui(self):
        bot_keys = list(self.articulations.keys())
        win_h = 340 if len(bot_keys) <= 1 else 560
        self.window = ui.Window("Pinky Pro Precision Controller (Team 7)", width=460, height=win_h)
        self.ui_models.clear()

        with self.window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=6, height=0):
                    # Top Arena Management Bar
                    ui.Label("Arena & Multi-Robot Setup (Ground Z=0)", height=22, style={"font_size": 15, "color": 0xFFFFAA00})
                    with ui.HStack(height=30, spacing=6):
                        ui.Button(
                            "+ Clone Bot 2 & Align",
                            clicked_fn=self._spawn_second_pinky_and_align,
                        )
                        ui.Button(
                            "Reset Arena & Bots",
                            clicked_fn=self._reset_arena_objects,
                        )
                        ui.Button(
                            "STOP ALL (Space)",
                            clicked_fn=self._stop_all,
                            style={"background_color": 0xFF3333AA},
                        )

                    with ui.HStack(height=22, spacing=6):
                        chk = ui.SimpleBoolModel(self._keyboard_enabled)
                        chk.add_value_changed_fn(lambda m: setattr(self, "_keyboard_enabled", m.as_bool))
                        ui.CheckBox(chk, width=20)
                        ui.Label("Enable Keyboard  [Bot 1: W/A/S/D | Bot 2: I/J/K/L | Stop: Space]", height=20)

                    ui.Line(height=2)

                    if not bot_keys:
                        ui.Label("[!] No pinky prim found under /World. Import pinky_pro.urdf first.", height=30)
                        return

                    # Per-Robot Control Panels
                    for idx, bot_key in enumerate(bot_keys):
                        kbd_hint = "WASD" if idx == 0 else ("IJKL" if idx == 1 else "-")
                        header_color = 0xFF00AAFF if idx == 0 else 0xFF55FF55
                        with ui.HStack(height=24):
                            ui.Label(
                                f"[Bot {idx + 1}: /World/{bot_key}] ({kbd_hint})",
                                style={"font_size": 16, "color": header_color},
                            )
                            pose_lbl = ui.Label("Pose: X=+0.00m, Y=+0.00m | Yaw=+0.0 deg", style={"color": 0xFFCCCCCC})

                        # 1) Continuous Velocity Sliders (v, w)
                        with ui.HStack(height=24, spacing=6):
                            ui.Label("Linear v (m/s):", width=115)
                            v_model = ui.SimpleFloatModel(0.0)
                            v_model.add_value_changed_fn(lambda m, k=bot_key: self._on_slider_changed(k))
                            ui.FloatSlider(v_model, min=-MAX_LIN_SPEED, max=MAX_LIN_SPEED, step=0.01)
                            ui.FloatField(v_model, width=60, precision=2)

                        with ui.HStack(height=24, spacing=6):
                            ui.Label("Angular w (deg/s):", width=115)
                            w_model = ui.SimpleFloatModel(0.0)
                            w_model.add_value_changed_fn(lambda m, k=bot_key: self._on_slider_changed(k))
                            ui.FloatSlider(w_model, min=-MAX_ANG_SPEED_DEG, max=MAX_ANG_SPEED_DEG, step=1.0)
                            ui.FloatField(w_model, width=60, precision=1)

                        self.ui_models[bot_key] = {"v": v_model, "w": w_model, "pose_lbl": pose_lbl}

                        # 2) Timed Step Move Buttons (Push-and-Observe)
                        with ui.HStack(height=30, spacing=5):
                            ui.Button(
                                "Short Push (0.5s)",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, 0.14, 0.0, 0.5),
                            )
                            ui.Button(
                                "Forward (1.0s)",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, 0.22, 0.0, 1.0),
                            )
                            ui.Button(
                                "Reverse (0.5s)",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, -0.16, 0.0, 0.5),
                            )

                        with ui.HStack(height=30, spacing=5):
                            ui.Button(
                                "Left 90",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, 0.0, 90.0, 1.0),
                            )
                            ui.Button(
                                "Left 15",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, 0.0, 30.0, 0.5),
                            )
                            ui.Button(
                                "STOP (Brake)",
                                clicked_fn=lambda k=bot_key: self._stop_bot(k),
                            )
                            ui.Button(
                                "Right 15",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, 0.0, -30.0, 0.5),
                            )
                            ui.Button(
                                "Right 90",
                                clicked_fn=lambda k=bot_key: self._start_step_move(k, 0.0, -90.0, 1.0),
                            )

                        ui.Line(height=2)

    def shutdown(self):
        self._stop_all()
        self._update_sub = None
        if self._kbd_sub is not None:
            try:
                appwindow = omni.appwindow.get_default_app_window()
                if appwindow and appwindow.get_keyboard():
                    carb.input.acquire_input_interface().unsubscribe_to_keyboard_events(
                        appwindow.get_keyboard(), self._kbd_sub
                    )
            except Exception:
                pass
            self._kbd_sub = None
        if self.window is not None:
            self.window.visible = False
            self.window.destroy()
            self.window = None


precision_pinky_app = PrecisionPinkyController()
