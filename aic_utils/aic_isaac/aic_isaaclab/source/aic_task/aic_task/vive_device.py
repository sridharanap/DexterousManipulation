"""HTC Vive controller for SE(3) commands via OpenXR."""

from __future__ import annotations

import contextlib
from collections.abc import Callable
from dataclasses import dataclass

import carb
import numpy as np
import torch
from pxr import Gf
from isaacsim.core.prims import SingleXFormPrim

from isaaclab.devices.device_base import DeviceBase, DeviceCfg
from isaaclab.devices.openxr import XrCfg

# For testing purposes, we need to mock the XRCore class
xr_core = None

with contextlib.suppress(ModuleNotFoundError):
    import omni.kit.xr.core as xr_core


class Se3ViveController(DeviceBase):
    """HTC Vive controller for sending SE(3) commands as absolute poses and optional binary gripper command.

    This class provides an interface to HTC Vive motion controllers via OpenXR for robotic
    arm teleoperation. It reads controller pose and hand tracking data for input.

    The command comprises two parts:
    - Absolute pose: 7D vector of (x, y, z, qw, qx, qy, qz) for IK-Abs mode
    - Optional gripper: binary command to open (-1.0) or close (+1.0) the gripper

    Controller bindings (when motion controller buttons are available):
        - Trigger (analog): Clutch - only move robot when trigger is pressed beyond threshold
        - Grip/Squeeze button (digital): Toggle gripper open/close state
        - Menu button: Start teleoperation
        - System button: Reset environment

    Hand tracking mode (when only hand tracking is available):
        - Pinch gesture (thumb + index): Clutch for movement
        - Fist gesture: Toggle gripper
        - The robot workspace is mapped from controller/hand position

    Note:
        Requires Isaac Sim to be running with VR Toolkit plugin enabled and SteamVR active.
        The OpenXR runtime must be set to SteamVR on Linux systems.

    Args:
        cfg: Configuration instance for the Vive controller device.
    """

    TELEOP_COMMAND_EVENT_TYPE = "teleop_command"

    def __init__(self, cfg: Se3ViveControllerCfg):
        """Initialize the Vive controller interface.

        Args:
            cfg: Configuration object for Vive controller settings.

        Raises:
            RuntimeError: If OpenXR is not initialized or controller cannot be accessed.
        """
        # Initialize base class
        super().__init__(retargeters=cfg.retargeters)

        # Store configuration
        self.cfg = cfg

        # Store callbacks for teleop commands
        self._additional_callbacks = dict()

        # Initialize OpenXR interface
        if xr_core is None:
            self._xr_core = None
        else:
            self._xr_core = xr_core.XRCore.get_singleton()

        # Button event subscriptions (for controller buttons via event bus)
        self._button_subscriptions = {}

        # Subscribe to teleop command events (for AR UI panel)
        self._vc_subscription = None
        if self._xr_core is not None:
            try:
                import carb.events

                self._vc_subscription = (
                    self._xr_core.get_message_bus().create_subscription_to_pop_by_type(
                        carb.events.type_from_string(self.TELEOP_COMMAND_EVENT_TYPE),
                        self._on_teleop_command,
                    )
                )
                carb.log_info("Vive controller subscribed to teleop command events")
            except Exception as e:
                carb.log_warn(f"Failed to subscribe to teleop commands: {e}")

        if self._xr_core is None:
            carb.log_warn(
                "OpenXR not initialized. Please enable the VR Toolkit plugin in Isaac Sim.\n"
                "Go to Window > Extensions, search for 'VR Toolkit', and enable it."
            )
            self._controller = None
        else:
            # Don't look up controller yet, do it in advance() when AR might be started
            self._controller = None

        # Apply XR anchor config (if provided) so Vive teleop scripts don't need separate anchor setup code.
        self._xr_cfg = cfg.xr_cfg
        if self._xr_cfg is not None:
            self._apply_xr_anchor_settings(self._xr_cfg)

        # Internal state for clutch mechanism
        self._clutch_engaged = False
        self._clutch_reference_pose: Gf.Matrix4d | None = (
            None  # Controller pose when clutch was first engaged
        )
        self._clutch_reference_robot_pos: np.ndarray | None = (
            None  # Robot EE position when clutch engaged
        )
        self._clutch_reference_robot_quat: np.ndarray | None = (
            None  # Robot EE orientation when clutch engaged
        )
        self._clutch_reference_ctrl_quat: np.ndarray | None = (
            None  # Controller orientation when clutch engaged
        )

        # Robot workspace parameters (for mapping controller to robot workspace)
        # These define the robot's reachable workspace
        self._robot_workspace_center = np.array(cfg.robot_workspace_center)
        self._robot_workspace_size = np.array(cfg.robot_workspace_size)
        self._robot_workspace_orientation = np.array(cfg.robot_workspace_orientation)

        # Internal state for gripper toggle
        self.gripper_term = cfg.gripper_term
        self._gripper_closed = False  # Start with gripper open
        self._last_grip_button_state = False

        # Device for tensor operations
        self._device = cfg.sim_device

        # Controller path for logging
        self._controller_path = None

        # Flag to track if we've auto-started teleoperation
        self._auto_started = False

        # Button state tracking
        self._last_menu_state = False
        self._last_trackpad_state = False
        self._last_system_state = False

        # Frame counter for logging
        self._frame_count = 0

        # Last button states for edge detection
        self._last_button_a_state = False
        self._last_button_b_state = False
        self._teleoperation_stopped = False

        # Track if gestures were logged
        self._logged_gestures = False

        # Print controller info
        carb.log_info(f"Vive Controller initialized for {cfg.hand} hand")
        carb.log_info(f"  Position sensitivity: {cfg.pos_sensitivity}")
        carb.log_info(f"  Rotation sensitivity: {cfg.rot_sensitivity}")
        carb.log_info(f"  Clutch threshold: {cfg.clutch_threshold}")
        carb.log_info(f"  Robot workspace center: {cfg.robot_workspace_center}")
        carb.log_info(f"  Robot workspace size: {cfg.robot_workspace_size}")
        carb.log_info(f"  Rotation control enabled: {cfg.enable_rotation}")
        carb.log_info("  Button mappings (if controller available):")
        carb.log_info("    - Trigger: Clutch (hold to move robot)")
        carb.log_info("    - Grip/Squeeze: Toggle gripper open/close")
        carb.log_info("    - Menu button: Start teleoperation")
        carb.log_info("    - Trackpad click: Reset environment")

    def _apply_xr_anchor_settings(self, xr_cfg: XrCfg) -> None:
        """Apply XR custom anchor settings for Vive teleoperation."""
        try:
            anchor_pos = tuple(getattr(xr_cfg, "anchor_pos", (0.0, 0.0, 0.0)))
            anchor_rot = tuple(getattr(xr_cfg, "anchor_rot", (1.0, 0.0, 0.0, 0.0)))
            anchor_path = "/World/XRAnchor"

            _ = SingleXFormPrim(
                anchor_path, position=anchor_pos, orientation=anchor_rot
            )

            settings = carb.settings.get_settings()
            if hasattr(xr_cfg, "near_plane"):
                near_plane = float(xr_cfg.near_plane)
                settings.set_float(
                    "/persistent/xr/profile/ar/render/nearPlane", near_plane
                )
                settings.set_float("/xrstage/profile/ar/render/nearPlane", near_plane)

            settings.set_string("/persistent/xr/profile/ar/anchorMode", "custom anchor")
            settings.set_string("/xrstage/profile/ar/anchorMode", "custom anchor")
            settings.set_string("/persistent/xr/profile/ar/customAnchor", anchor_path)
            settings.set_string("/xrstage/profile/ar/customAnchor", anchor_path)

            carb.log_info(
                f"[VIVE] XR custom anchor applied: path={anchor_path}, pos={anchor_pos}, rot={anchor_rot}"
            )
        except Exception as e:
            carb.log_warn(f"[VIVE] Failed to apply XR anchor settings: {e}")

    def reset(self):
        """Reset the Vive controller internal state.

        This clears the clutch state, reference poses, and gripper state,
        effectively starting fresh for a new teleoperation session.
        """
        self._clutch_engaged = False
        self._clutch_reference_pose = None
        self._clutch_reference_robot_pos = None
        self._clutch_reference_robot_quat = None
        self._clutch_reference_ctrl_quat = None
        self._gripper_closed = False
        self._last_grip_button_state = False
        self._last_menu_state = False
        self._last_trackpad_state = False
        self._last_system_state = False
        carb.log_info("Vive controller state reset")

    def add_callback(self, key: str, func: Callable):
        """Add callback functions for controller events.

        These callbacks can be triggered by the AR UI panel (START, STOP, RESET)
        or by controller button presses.

        Args:
            key: The event key identifier ("START", "STOP", "RESET", etc.).
            func: The callback function to execute when the event occurs.
        """
        self._additional_callbacks[key] = func
        carb.log_info(f"Vive controller: Added callback for '{key}'")

        # Set up button bindings if XR core is available
        self._setup_button_bindings()

    def _setup_button_bindings(self):
        """Set up button event bindings for controller buttons via the event bus."""
        if self._xr_core is None:
            return

        # Only set up once
        if hasattr(self, "_buttons_bound") and self._buttons_bound:
            return
        self._buttons_bound = True

        try:
            message_bus = self._xr_core.get_message_bus()
            device_path = f"/user/hand/{self.cfg.hand}"
            event_suffix = device_path.strip("/").replace("/", "_")

            # Subscribe to button press events
            # Menu button -> START
            def on_menu_press(event):
                carb.log_info("[VIVE] Menu button pressed - START")
                if "START" in self._additional_callbacks:
                    self._additional_callbacks["START"]()

            # Trackpad click -> RESET
            def on_trackpad_press(event):
                carb.log_info("[VIVE] Trackpad clicked - RESET")
                if "RESET" in self._additional_callbacks:
                    self._additional_callbacks["RESET"]()

            # Try to subscribe to button events (these may not be available on all devices)
            try:
                sub = message_bus.create_subscription_to_pop_by_type(
                    carb.events.type_from_string(f"xr_input.{event_suffix}.menu.press"),
                    on_menu_press,
                )
                self._button_subscriptions["menu"] = sub
                carb.log_info(f"[VIVE] Subscribed to menu button events")
            except Exception as e:
                carb.log_info(f"[VIVE] Could not subscribe to menu button: {e}")

            try:
                sub = message_bus.create_subscription_to_pop_by_type(
                    carb.events.type_from_string(
                        f"xr_input.{event_suffix}.trackpad.press"
                    ),
                    on_trackpad_press,
                )
                self._button_subscriptions["trackpad"] = sub
                carb.log_info(f"[VIVE] Subscribed to trackpad button events")
            except Exception as e:
                carb.log_info(f"[VIVE] Could not subscribe to trackpad button: {e}")

        except Exception as e:
            carb.log_warn(f"[VIVE] Failed to set up button bindings: {e}")

    def advance(self) -> torch.Tensor:
        """Process controller state and return SE(3) command.

        This method reads the current state of the Vive controller including:
        - Trigger value for clutch engagement (or pinch gesture for hand tracking)
        - Grip button for gripper toggle (or fist gesture for hand tracking)
        - Controller pose for absolute position/rotation mapping

        Returns:
            A tensor containing:
                - Elements [0:3]: Target position [x, y, z] in meters (absolute in robot frame)
                - Elements [3:7]: Target rotation [qw, qx, qy, qz] as quaternion
                - Optional element [7]: Gripper command (+1.0 for close, -1.0 for open)

            When clutch is not engaged, returns the last commanded pose (no movement).
        """
        self._frame_count += 1

        # Periodic debug logging
        if self._frame_count % 300 == 1:
            print(
                f"[VIVE DEBUG] Frame {self._frame_count}, controller status: {self._controller is not None}"
            )

        # Try to find controller if not yet available
        if self._controller is None:
            self._controller = self._find_controller()

        # Check if controller is available
        if self._controller is None:
            return self._get_default_command()

        # Auto-start teleoperation when controller is first detected
        if not self._auto_started:
            self._auto_started = True
            carb.log_info("[VIVE] Controller detected! Auto-starting teleoperation...")
            if "START" in self._additional_callbacks:
                self._additional_callbacks["START"]()

        # ============================================
        # 1. READ INPUTS (buttons or hand gestures)
        # ============================================
        trigger_value, grip_pressed = self._read_inputs()

        # Update clutch state based on threshold
        clutch_now_engaged = trigger_value > self.cfg.clutch_threshold

        # Detect clutch state change
        if clutch_now_engaged and not self._clutch_engaged:
            # Clutch just engaged - store reference pose
            carb.log_info(f"[VIVE] Clutch ENGAGED (trigger={trigger_value:.2f})")
        elif not clutch_now_engaged and self._clutch_engaged:
            # Clutch just released
            carb.log_info("[VIVE] Clutch RELEASED")
            self._clutch_reference_pose = None
            self._clutch_reference_robot_pos = None
            self._clutch_reference_robot_quat = None
            self._clutch_reference_ctrl_quat = None

        self._clutch_engaged = clutch_now_engaged

        # Handle gripper toggle on rising edge
        if grip_pressed and not self._last_grip_button_state:
            self._gripper_closed = not self._gripper_closed
            state = "CLOSED" if self._gripper_closed else "OPEN"
            carb.log_info(f"[VIVE] Gripper toggled: {state}")
        self._last_grip_button_state = grip_pressed

        # ============================================
        # 2. READ CONTROLLER POSE
        # ============================================
        try:
            current_pose = self._controller.get_virtual_world_pose("grip")
        except Exception:
            try:
                current_pose = self._controller.get_virtual_world_pose()
            except Exception as e:
                if self._frame_count % 300 == 1:
                    carb.log_warn(f"[VIVE] Failed to read controller pose: {e}")
                return self._get_default_command()

        # ============================================
        # 3. CALCULATE TARGET POSE
        # ============================================
        target_pos, target_quat = self._calculate_target_pose(current_pose)

        # ============================================
        # 4. PACKAGE OUTPUT COMMAND
        # ============================================
        gripper_cmd = 1.0 if self._gripper_closed else -1.0

        # Create command tensor: [x, y, z, qw, qx, qy, qz, (optional gripper)]
        command = [
            target_pos[0],
            target_pos[1],
            target_pos[2],
            target_quat[0],
            target_quat[1],
            target_quat[2],
            target_quat[3],
        ]
        if self.gripper_term:
            command.append(gripper_cmd)
        command = torch.tensor(command, dtype=torch.float32, device=self._device)

        # Periodic logging
        if self._frame_count % 300 == 0:
            print(
                f"[VIVE] Target: pos=({target_pos[0]:.3f}, {target_pos[1]:.3f}, {target_pos[2]:.3f}), "
                f"clutch={self._clutch_engaged}, gripper={'closed' if self._gripper_closed else 'open'}"
            )

        return command

    def _find_controller(self):
        """Find and return the Vive controller device."""
        if xr_core is None:
            return None

        self._xr_core = xr_core.XRCore.get_singleton()
        if self._xr_core is None:
            return None

        # Try primary path
        controller_path = f"/user/hand/{self.cfg.hand}"
        controller = self._xr_core.get_input_device(controller_path)

        if controller is not None:
            self._controller_path = controller_path
            carb.log_info(f"[VIVE] Controller found at {controller_path}")

            # Check if this is a motion controller with buttons
            self._check_controller_capabilities(controller)

            return controller

        return None

    def _check_controller_capabilities(self, controller):
        """Log available controller gestures for debugging."""
        if not self._logged_gestures:
            self._logged_gestures = True

            gestures_found = []
            for gesture_name in [
                "trigger",
                "squeeze",
                "grip",
                "menu",
                "trackpad",
                "thumbstick",
                "a",
                "b",
                "x",
                "y",
                "system",
            ]:
                for gesture_type in ["click", "value", "touch", "x", "y"]:
                    try:
                        if controller.has_input_gesture(gesture_name, gesture_type):
                            gestures_found.append(f"{gesture_name}/{gesture_type}")
                    except Exception:
                        pass

            if gestures_found:
                carb.log_info(f"[VIVE] Controller gestures available: {gestures_found}")
            else:
                carb.log_info(
                    "[VIVE] No gestures detected at startup - will poll buttons directly"
                )
                carb.log_info(
                    "[VIVE] Button inputs may become available after XR session starts"
                )

    def _read_inputs(self) -> tuple[float, bool]:
        """Read trigger/clutch value and grip button state from Vive controller.

        Always attempts to read button inputs directly from the controller.

        Returns:
            Tuple of (trigger_value, grip_pressed)
        """
        trigger_value = 0.0
        grip_pressed = False
        grip_value = 0.0

        # Try to read trigger value
        try:
            if self._controller.has_input_gesture("trigger", "value"):
                trigger_value = float(
                    self._controller.get_input_gesture_value("trigger", "value")
                )
        except Exception:
            pass

        # Try to read grip/squeeze button
        try:
            if self._controller.has_input_gesture("squeeze", "value"):
                grip_value = float(
                    self._controller.get_input_gesture_value("squeeze", "value")
                )
                grip_pressed = grip_value > 0.5
            elif self._controller.has_input_gesture("squeeze", "click"):
                grip_value = float(
                    self._controller.get_input_gesture_value("squeeze", "click")
                )
                grip_pressed = grip_value > 0.5
            elif self._controller.has_input_gesture("grip", "click"):
                grip_value = float(
                    self._controller.get_input_gesture_value("grip", "click")
                )
                grip_pressed = grip_value > 0.5
            elif self._controller.has_input_gesture("grip", "value"):
                grip_value = float(
                    self._controller.get_input_gesture_value("grip", "value")
                )
                grip_pressed = grip_value > 0.5
        except Exception:
            pass

        # Periodic debug logging for inputs
        if self._frame_count % 300 == 1:
            print(f"[VIVE] Inputs: trigger={trigger_value:.2f}, grip={grip_value:.2f}")

        # Also check for menu/trackpad buttons for START/RESET
        self._check_controller_buttons()

        return trigger_value, grip_pressed

    def _check_controller_buttons(self):
        """Check controller buttons for START/RESET actions."""
        try:
            # Menu button -> START
            menu_pressed = False
            if self._controller.has_input_gesture("menu", "click"):
                menu_value = float(
                    self._controller.get_input_gesture_value("menu", "click")
                )
                menu_pressed = menu_value > 0.5

            if menu_pressed and not self._last_menu_state:
                carb.log_info("[VIVE] Menu button pressed - START")
                if "START" in self._additional_callbacks:
                    self._additional_callbacks["START"]()
            self._last_menu_state = menu_pressed
        except Exception:
            pass

        try:
            # Trackpad click -> RESET
            trackpad_pressed = False
            if self._controller.has_input_gesture("trackpad", "click"):
                trackpad_value = float(
                    self._controller.get_input_gesture_value("trackpad", "click")
                )
                trackpad_pressed = trackpad_value > 0.5
            elif self._controller.has_input_gesture("thumbstick", "click"):
                thumbstick_value = float(
                    self._controller.get_input_gesture_value("thumbstick", "click")
                )
                trackpad_pressed = thumbstick_value > 0.5

            if trackpad_pressed and not self._last_trackpad_state:
                carb.log_info("[VIVE] Trackpad/Thumbstick clicked - RESET")
                if "RESET" in self._additional_callbacks:
                    self._additional_callbacks["RESET"]()
            self._last_trackpad_state = trackpad_pressed
        except Exception:
            pass

        try:
            # System button -> also RESET
            system_pressed = False
            if self._controller.has_input_gesture("system", "click"):
                system_value = float(
                    self._controller.get_input_gesture_value("system", "click")
                )
                system_pressed = system_value > 0.5

            if system_pressed and not self._last_system_state:
                carb.log_info("[VIVE] System button pressed - RESET")
                if "RESET" in self._additional_callbacks:
                    self._additional_callbacks["RESET"]()
            self._last_system_state = system_pressed
        except Exception:
            pass

    def _calculate_target_pose(
        self, current_pose: Gf.Matrix4d
    ) -> tuple[np.ndarray, np.ndarray]:
        """Calculate target robot pose from controller pose.

        Uses relative clutch-based control: when clutch is engaged, controller movement
        is mapped to robot end-effector movement relative to where the clutch was first pressed.

        Args:
            current_pose: Current controller pose in world frame.

        Returns:
            Tuple of (target_position, target_quaternion) in robot frame.
        """
        # Get current controller position and rotation
        ctrl_pos = np.array(current_pose.ExtractTranslation())
        ctrl_quat_gf = current_pose.ExtractRotationQuat()
        ctrl_quat = np.array(
            [
                ctrl_quat_gf.GetReal(),
                ctrl_quat_gf.GetImaginary()[0],
                ctrl_quat_gf.GetImaginary()[1],
                ctrl_quat_gf.GetImaginary()[2],
            ]
        )

        # Default end-effector orientation from config
        default_quat = self._robot_workspace_orientation.copy()

        if self._clutch_engaged:
            # Store reference pose when clutch is first engaged
            if self._clutch_reference_pose is None:
                self._clutch_reference_pose = current_pose
                # Initialize robot reference position at workspace center
                if self._clutch_reference_robot_pos is None:
                    self._clutch_reference_robot_pos = (
                        self._robot_workspace_center.copy()
                    )
                # Store reference orientations
                if self._clutch_reference_ctrl_quat is None:
                    self._clutch_reference_ctrl_quat = ctrl_quat.copy()
                if self._clutch_reference_robot_quat is None:
                    self._clutch_reference_robot_quat = default_quat.copy()
                carb.log_info(
                    f"[VIVE] Reference set: ctrl={ctrl_pos}, robot={self._clutch_reference_robot_pos}"
                )

            # Calculate delta from reference
            ref_pos = np.array(self._clutch_reference_pose.ExtractTranslation())
            delta = (ctrl_pos - ref_pos) * self.cfg.pos_sensitivity

            robot_delta = np.array(
                [
                    delta[self.cfg.axis_map[0]] * self.cfg.axis_sign[0],
                    delta[self.cfg.axis_map[1]] * self.cfg.axis_sign[1],
                    delta[self.cfg.axis_map[2]] * self.cfg.axis_sign[2],
                ]
            )

            # Calculate target position
            target_pos = self._clutch_reference_robot_pos + robot_delta

            # Clamp to workspace bounds
            workspace_min = (
                self._robot_workspace_center - self._robot_workspace_size / 2
            )
            workspace_max = (
                self._robot_workspace_center + self._robot_workspace_size / 2
            )
            target_pos = np.clip(target_pos, workspace_min, workspace_max)

            # Calculate target rotation
            if self.cfg.enable_rotation:
                # Calculate relative rotation from reference controller orientation
                # delta_rot = current_ctrl_rot * inverse(ref_ctrl_rot)
                ref_ctrl_quat_inv = self._quat_inverse(self._clutch_reference_ctrl_quat)
                delta_quat = self._quat_multiply(ctrl_quat, ref_ctrl_quat_inv)

                # Apply axis remapping to rotation
                # Convert quaternion to axis-angle, remap axes, convert back
                delta_quat_remapped = self._remap_rotation_axes(delta_quat)

                # Apply rotation sensitivity by interpolating toward identity
                if self.cfg.rot_sensitivity != 1.0:
                    delta_quat_remapped = self._quat_slerp(
                        np.array([1.0, 0.0, 0.0, 0.0]),
                        delta_quat_remapped,
                        self.cfg.rot_sensitivity,
                    )

                # Apply delta rotation to reference robot orientation
                target_quat = self._quat_multiply(
                    delta_quat_remapped, self._clutch_reference_robot_quat
                )
                target_quat = target_quat / np.linalg.norm(target_quat)  # Normalize
            else:
                # Keep fixed downward orientation
                target_quat = default_quat.copy()

            # Update reference to current for continuous smooth control
            self._clutch_reference_pose = current_pose
            self._clutch_reference_robot_pos = target_pos.copy()
            if self.cfg.enable_rotation:
                self._clutch_reference_ctrl_quat = ctrl_quat.copy()
                self._clutch_reference_robot_quat = target_quat.copy()

        else:
            # Clutch not engaged - maintain last position or use default
            if self._clutch_reference_robot_pos is not None:
                target_pos = self._clutch_reference_robot_pos.copy()
            else:
                target_pos = self._robot_workspace_center.copy()

            if (
                self._clutch_reference_robot_quat is not None
                and self.cfg.enable_rotation
            ):
                target_quat = self._clutch_reference_robot_quat.copy()
            else:
                target_quat = default_quat.copy()

        return target_pos, target_quat

    @staticmethod
    def _quat_inverse(q: np.ndarray) -> np.ndarray:
        """Compute inverse of quaternion (w, x, y, z)."""
        return np.array([q[0], -q[1], -q[2], -q[3]])

    @staticmethod
    def _quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
        """Multiply two quaternions (w, x, y, z)."""
        w1, x1, y1, z1 = q1
        w2, x2, y2, z2 = q2
        return np.array(
            [
                w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            ]
        )

    @staticmethod
    def _quat_slerp(q1: np.ndarray, q2: np.ndarray, t: float) -> np.ndarray:
        """Spherical linear interpolation between quaternions."""
        dot = np.dot(q1, q2)
        if dot < 0:
            q2 = -q2
            dot = -dot

        if dot > 0.9995:
            # Linear interpolation for very close quaternions
            result = q1 + t * (q2 - q1)
            return result / np.linalg.norm(result)

        theta_0 = np.arccos(dot)
        theta = theta_0 * t

        q2_perp = q2 - dot * q1
        q2_perp = q2_perp / np.linalg.norm(q2_perp)

        return q1 * np.cos(theta) + q2_perp * np.sin(theta)

    def _remap_rotation_axes(self, quat: np.ndarray) -> np.ndarray:
        """Remap rotation axes according to axis_map and axis_sign configuration.

        Converts quaternion to axis-angle representation, applies axis remapping,
        then converts back to quaternion.

        Args:
            quat: Input quaternion as [w, x, y, z].

        Returns:
            Remapped quaternion.
        """
        w, x, y, z = quat

        # Handle identity rotation (no rotation)
        angle = 2.0 * np.arccos(np.clip(w, -1.0, 1.0))
        if angle < 1e-6:
            return quat  # No rotation, return as-is

        # Extract rotation axis
        sin_half = np.sin(angle / 2.0)
        if abs(sin_half) < 1e-6:
            return quat  # Singularity, return as-is

        axis = np.array([x, y, z]) / sin_half

        # Remap axis according to configuration
        remapped_axis = np.array(
            [
                axis[self.cfg.axis_map[0]] * self.cfg.axis_sign[0],
                axis[self.cfg.axis_map[1]] * self.cfg.axis_sign[1],
                axis[self.cfg.axis_map[2]] * self.cfg.axis_sign[2],
            ]
        )

        # Normalize the remapped axis
        axis_norm = np.linalg.norm(remapped_axis)
        if axis_norm > 1e-6:
            remapped_axis = remapped_axis / axis_norm

        # Convert back to quaternion
        sin_half = np.sin(angle / 2.0)
        cos_half = np.cos(angle / 2.0)

        return np.array(
            [
                cos_half,
                remapped_axis[0] * sin_half,
                remapped_axis[1] * sin_half,
                remapped_axis[2] * sin_half,
            ]
        )

    def _get_default_command(self) -> torch.Tensor:
        """Return a default zero-movement command."""
        # Return workspace center position with default orientation
        pos = self._robot_workspace_center.copy()
        if self._clutch_reference_robot_quat is not None and self.cfg.enable_rotation:
            quat = self._clutch_reference_robot_quat.copy()
        else:
            quat = (
                self._robot_workspace_orientation.copy()
            )  # Use configurable default orientation
        gripper_cmd = 1.0 if self._gripper_closed else -1.0

        command = [pos[0], pos[1], pos[2], quat[0], quat[1], quat[2], quat[3]]
        if self.gripper_term:
            command.append(gripper_cmd)
        return torch.tensor(command, dtype=torch.float32, device=self._device)

    @staticmethod
    def _quat_to_axis_angle(quat: Gf.Quatd) -> np.ndarray:
        """Convert quaternion to axis-angle representation.

        The axis-angle representation encodes rotation as a vector whose direction
        is the axis of rotation and whose magnitude is the angle of rotation.

        Args:
            quat: Input quaternion from Gf (OpenXR/USD format).

        Returns:
            3D numpy array representing rotation as axis * angle in radians.
            Zero vector if rotation angle is negligible.
        """
        # Extract real and imaginary parts
        # Gf.Quatd format: real part is w, imaginary is (x, y, z)
        w = quat.GetReal()
        x, y, z = quat.GetImaginary()

        # Compute rotation angle
        # angle = 2 * arccos(w), but clamp w to [-1, 1] for numerical stability
        w_clamped = np.clip(w, -1.0, 1.0)
        angle = 2.0 * np.arccos(w_clamped)

        # If angle is very small, return zero vector (no rotation)
        if angle < 1e-6:
            return np.zeros(3)

        # Compute axis (normalized imaginary part)
        sin_half_angle = np.sin(angle / 2.0)

        # Avoid division by zero
        if abs(sin_half_angle) < 1e-6:
            return np.zeros(3)

        axis = np.array([x, y, z]) / sin_half_angle

        # Return axis * angle (axis-angle representation)
        return axis * angle

    def _on_teleop_command(self, event):
        """Handle teleop command events from AR UI panel.

        This method is called when the AR UI panel sends start/stop/reset commands.

        Args:
            event: The event containing the command message.
        """
        try:
            msg = event.payload["message"]
            carb.log_info(f"[VIVE DEBUG] Received teleop command: {msg}")

            if "start" in msg:
                if "START" in self._additional_callbacks:
                    carb.log_info("[VIVE DEBUG] Calling START callback")
                    self._additional_callbacks["START"]()
            elif "stop" in msg:
                if "STOP" in self._additional_callbacks:
                    carb.log_info("[VIVE DEBUG] Calling STOP callback")
                    self._additional_callbacks["STOP"]()
            elif "reset" in msg:
                if "RESET" in self._additional_callbacks:
                    carb.log_info("[VIVE DEBUG] Calling RESET callback")
                    self._additional_callbacks["RESET"]()
                self.reset()
        except Exception as e:
            carb.log_error(f"Error handling teleop command: {e}")


@dataclass
class Se3ViveControllerCfg(DeviceCfg):
    """Configuration for HTC Vive controller device.

    This configuration specifies how the Vive controller inputs are mapped
    to robot SE(3) commands for teleoperation.
    """

    gripper_term: bool = True
    """Whether to append a gripper command term to the output command.
    When True, output is 8D (7D pose + 1D gripper). When False, output is 7D pose only."""

    hand: str = "right"
    """Which hand's controller to use. Options: 'left' or 'right'. Default is 'right'."""

    pos_sensitivity: float = 1.0
    """Scaling factor for position movements. Higher values = larger robot movements per controller movement. Default is 1.0."""

    rot_sensitivity: float = 1.0
    """Scaling factor for rotation movements. Higher values = larger robot rotations. Default is 1.0."""

    clutch_threshold: float = 0.5
    """Trigger value threshold (0-1) to engage clutch. Default is 0.5."""

    sim_device: str = "cpu"
    """Device for tensor operations. Options: 'cpu' or 'cuda'. Default is 'cpu'."""

    retargeters: list | None = None
    """Optional list of retargeter instances. Default is None (direct SE3 control)."""

    xr_cfg: XrCfg | None = None
    """Optional XR anchor configuration for Vive teleoperation scene placement."""

    # Robot workspace parameters for absolute pose mapping
    robot_workspace_center: tuple[float, float, float] = (0.5, 0.0, 0.4)
    """Center of the robot's reachable workspace in (x, y, z) meters. 
    Default is (0.5, 0.0, 0.4)."""

    robot_workspace_size: tuple[float, float, float] = (0.4, 0.4, 0.3)
    """Size of the robot's workspace in (x, y, z) meters.
    Default is (0.4, 0.4, 0.3) giving a 40cm x 40cm x 30cm workspace."""

    # Axis mapping: maps controller axes (0=X, 1=Y, 2=Z) to robot axes
    # Default maps: Robot X <- Controller Z, Robot Y <- Controller X, Robot Z <- Controller Y
    axis_map: tuple[int, int, int] = (2, 0, 1)
    """Maps controller axes to robot axes. (robot_x_source, robot_y_source, robot_z_source).
    Values are controller axis indices: 0=X (right), 1=Y (up), 2=Z (forward/back).
    Default (2, 0, 1) maps controller Z to robot X, controller X to robot Y, controller Y to robot Z."""

    axis_sign: tuple[float, float, float] = (-1.0, -1.0, 1.0)
    """Sign multipliers for each robot axis after mapping.
    Default (-1, -1, 1) inverts X and Y so forward motion goes forward and right goes left."""

    enable_rotation: bool = True
    """Whether to enable rotation control from the controller.
    When True, controller rotation is mapped to end-effector rotation.
    When False, end-effector maintains a fixed downward orientation.
    Default is True."""

    robot_workspace_orientation: tuple[float, float, float, float] = (
        0.0,
        1.0,
        0.0,
        0.0,
    )
    """Default orientation of the end-effector in the robot's workspace as quaternion (w, x, y, z).
    This is used as the initial/default orientation when clutch is not engaged.
    Default is (0, 1, 0, 0) which points downward (180° rotation around X-axis).
    Set this to match your robot's EE orientation at the default pose."""

    class_type: type[DeviceBase] = Se3ViveController
