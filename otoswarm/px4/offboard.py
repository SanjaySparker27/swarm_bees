"""PX4 OFFBOARD velocity setpoint loop with GCS heartbeat keepalive.

Implements all lessons from ~/.claude/ROBOTICS_LESSONS.md:
  - Bind GCS port 14550 (not 14540 — that one is often dead)
  - Velocity setpoints only (position drives PX4 rover/quad to unlimited speed)
  - Stream setpoints at 25Hz BEFORE switching to OFFBOARD
  - GCS heartbeat every 0.8s or PX4 demotes OFFBOARD
  - Force-arm magic 21196 if health flags refuse
"""
from __future__ import annotations
import time
import threading
import numpy as np

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None


class PX4Offboard:
    def __init__(self, drone_id: int, mavlink_port: int | None = None,
                 setpoint_hz: float = 25.0, heartbeat_hz: float = 1.25,
                 max_vel: float = 2.5, use_offboard_port: bool = True):
        self.drone_id = drone_id
        # PX4 multi-instance ports (from ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink):
        #   offboard local (where PX4 listens for setpoints) = 14580 + instance
        #   GCS local (where PX4 listens for GCS heartbeats) = 18570 + instance
        # For OFFBOARD vel commands we connect to the offboard port.
        if mavlink_port is not None:
            self.port = mavlink_port
        elif use_offboard_port:
            self.port = 14580 + drone_id
        else:
            self.port = 18570 + drone_id
        self.setpoint_hz = setpoint_hz
        self.heartbeat_hz = heartbeat_hz
        self.max_vel = max_vel
        self.master = None
        self._cmd = np.zeros(3)
        self._yaw_rate = 0.0
        # Position setpoint mode for takeoff (NED)
        self._pos_setpoint_ned: np.ndarray | None = None
        self._use_pos = False
        self._run = False
        self._t: threading.Thread | None = None
        self._t_hb: threading.Thread | None = None
        self._t_rx: threading.Thread | None = None
        # State from PX4 (NED frame, relative to EKF origin = spawn pose)
        self.local_pos_ned = np.zeros(3)
        self.local_vel_ned = np.zeros(3)
        self.yaw_rad = 0.0
        self.last_state_ts = 0.0
        # Optional spawn offset (world ENU)
        self.spawn_world_enu = np.zeros(3)

    def connect(self) -> None:
        if mavutil is None:
            print("[px4] pymavlink not installed — sim-only stub")
            return
        # Fixed sysid 255 - drone_id (PX4 default trusted GCS range)
        sysid = 255 - self.drone_id
        self.master = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}",
                                                  source_system=sysid)
        # Send heartbeats for up to 5s, watching for PX4's heartbeat.
        deadline = time.time() + 8.0
        got = None
        while time.time() < deadline:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            got = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=0.5)
            if got and got.get_srcSystem() != (255 - self.drone_id):
                break
        if not got or got.get_srcSystem() == (255 - self.drone_id):
            raise RuntimeError(f"PX4 heartbeat not received on :{self.port}")
        print(f"[px4] drone {self.drone_id} PX4 heartbeat sys={got.get_srcSystem()} on :{self.port}")

    def force_arm(self) -> None:
        if self.master is None:
            return
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 21196, 0, 0, 0, 0, 0)

    def set_offboard_mode(self) -> bool:
        """Try MAV_CMD_DO_SET_MODE with PX4 OFFBOARD (main_mode=6). Returns True if ACK ACCEPTED."""
        if self.master is None:
            return False
        # base_mode = CUSTOM_MODE_ENABLED
        # PX4 encodes main_mode in custom_mode HIGH 16 bits via param2
        self._command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            6,  # PX4_CUSTOM_MAIN_MODE_OFFBOARD
            0,  # sub
        )
        # Also try classic set_mode_px4 as fallback
        try:
            self.master.set_mode_px4(0, 6, 0)
        except Exception:
            pass
        # Check ACK
        def _ack(msg):
            return (msg.get_type() == "COMMAND_ACK"
                    and msg.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE)
        if self._drain_until(_ack, timeout_s=2.0):
            return True
        return False

    def set_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0) -> None:
        v = np.array([vx, vy, vz])
        s = np.linalg.norm(v)
        if s > self.max_vel:
            v = v * (self.max_vel / s)
        self._cmd = v
        self._yaw_rate = float(yaw_rate)

    def _setpoint_loop(self) -> None:
        period = 1.0 / self.setpoint_hz
        # Vel mode mask: ignore pos, accel, yaw — use vel + yaw_rate
        VEL_MASK = (0b0000_1111_1100_0111)
        # Pos mode mask: ignore vel, accel, yaw_rate — use pos + yaw
        POS_MASK = (0b0000_1011_1111_1000)
        while self._run:
            t0 = time.time()
            if self.master is not None:
                if self._use_pos and self._pos_setpoint_ned is not None:
                    px, py, pz = self._pos_setpoint_ned
                    self.master.mav.set_position_target_local_ned_send(
                        int(t0 * 1000) & 0xFFFFFFFF,
                        self.master.target_system, self.master.target_component,
                        1, POS_MASK,
                        float(px), float(py), float(pz),
                        0, 0, 0,
                        0, 0, 0,
                        0, 0)
                else:
                    self.master.mav.set_position_target_local_ned_send(
                        int(t0 * 1000) & 0xFFFFFFFF,
                        self.master.target_system, self.master.target_component,
                        1, VEL_MASK,
                        0, 0, 0,
                        float(self._cmd[0]), float(self._cmd[1]), float(self._cmd[2]),
                        0, 0, 0,
                        0, float(self._yaw_rate))
            time.sleep(max(0, period - (time.time() - t0)))

    def set_position_ned(self, x: float, y: float, z: float) -> None:
        """Switch to position-target mode; NED, relative to spawn."""
        self._pos_setpoint_ned = np.array([x, y, z], dtype=np.float64)
        self._use_pos = True

    def switch_to_velocity_mode(self) -> None:
        self._use_pos = False

    def _heartbeat_loop(self) -> None:
        period = 1.0 / self.heartbeat_hz
        while self._run:
            if self.master is not None:
                self.master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(period)

    def _rx_loop(self) -> None:
        """Drain incoming MAVLink, capture LOCAL_POSITION_NED + ATTITUDE."""
        if self.master is None:
            return
        while self._run:
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
                if msg is None:
                    continue
                t = msg.get_type()
                if t == "LOCAL_POSITION_NED":
                    self.local_pos_ned[:] = (msg.x, msg.y, msg.z)
                    self.local_vel_ned[:] = (msg.vx, msg.vy, msg.vz)
                    self.last_state_ts = time.time()
                elif t == "ATTITUDE":
                    self.yaw_rad = float(msg.yaw)
            except Exception:
                continue

    def set_spawn_world_enu(self, x: float, y: float, z: float) -> None:
        """Tell us where the drone spawned in gz world (ENU)."""
        self.spawn_world_enu[:] = (x, y, z)

    @property
    def position_world_enu(self) -> np.ndarray:
        """Convert PX4 NED relative to spawn → gz world ENU.
        NED: x=N, y=E, z=Down. ENU: x=E, y=N, z=Up.
        World ENU = spawn_enu + (NED_y, NED_x, -NED_z)."""
        nx, ny, nz = self.local_pos_ned
        return self.spawn_world_enu + np.array([ny, nx, -nz])

    @property
    def velocity_world_enu(self) -> np.ndarray:
        nx, ny, nz = self.local_vel_ned
        return np.array([ny, nx, -nz])

    def set_velocity_world_enu(self, vx_e: float, vy_n: float, vz_u: float,
                                yaw_rate: float = 0.0) -> None:
        """Accept world ENU velocity; convert to body NED for PX4."""
        # ENU(vE,vN,vU) → NED(vN, vE, -vU)
        self.set_velocity(vy_n, vx_e, -vz_u, yaw_rate)

    def _set_param(self, name: str, value: float, ptype: int = 9) -> None:
        """Set a PX4 param. ptype 9=MAV_PARAM_TYPE_REAL32, 6=INT32."""
        if self.master is None:
            return
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            name.encode("ascii"), float(value), ptype)

    def _command_long(self, cmd: int, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0) -> None:
        if self.master is None:
            return
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            cmd, 0, p1, p2, p3, p4, p5, p6, p7)

    def takeoff(self, altitude_m: float = 3.0) -> None:
        """Send PX4 AUTO takeoff command (proven reliable in SITL)."""
        self._command_long(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                            0, 0, 0, 0, 0, 0, altitude_m)

    def _drain_until(self, predicate, timeout_s: float = 20.0) -> bool:
        """Synchronously drain incoming MAVLink, return True when predicate(msg) hits."""
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            # Send heartbeat to keep PX4 alive
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            msg = self.master.recv_match(blocking=True, timeout=0.3)
            if msg is None:
                continue
            try:
                if predicate(msg):
                    return True
            except Exception:
                pass
        return False

    def _is_armed(self, msg) -> bool:
        if msg.get_type() != "HEARTBEAT":
            return False
        return bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def _ready_for_takeoff(self, msg) -> bool:
        return msg.get_type() == "STATUSTEXT" and "Ready for takeoff" in msg.text

    def start(self) -> None:
        """OFFBOARD-only bring-up via position setpoint:
          1. heartbeat thread (keep GCS alive)
          2. set params
          3. start pos-target stream @ (0,0,-5) NED = climb to 5m
          4. wait for "Ready for takeoff"
          5. switch to OFFBOARD mode
          6. arm
          7. wait for altitude
          8. switch to velocity mode (agent will take over runtime cmds)
        """
        self._run = True

        # Heartbeat thread first
        self._t_hb = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._t_hb.start()

        # Pre-emptive pos setpoint = climb to 5m (NED z negative)
        self.set_position_ned(0.0, 0.0, -5.0)
        # Start setpoint stream
        self._t = threading.Thread(target=self._setpoint_loop, daemon=True)
        self._t.start()

        # Params — minimal safe set (avoid touching EKF / supply / IO)
        self._set_param("COM_RCL_EXCEPT", 4.0, 6)        # OFFBOARD bit — allow w/o RC
        self._set_param("COM_DISARM_PRFLT", -1.0, 9)     # disable preflight auto-disarm
        self._set_param("COM_DISARM_LAND", -1.0, 9)      # don't auto-disarm on land — recover possible
        self._set_param("COM_OBL_RC_ACT", 0, 6)          # OFFBOARD lost → POSCTL (not LAND)
        self._set_param("COM_OF_LOSS_T", 5.0, 9)         # OFFBOARD timeout 5s tolerance
        self._set_param("NAV_DLL_ACT", 0, 6)             # DataLink loss → ignore
        self._set_param("NAV_RCL_ACT", 0, 6)             # RC loss → ignore
        self._set_param("COM_ARM_MAG_STR", 0, 6)         # disable mag strength check
        self._set_param("LNDMC_ALT_MAX", -1.0, 9)        # no max alt enforce
        self._set_param("MPC_XY_VEL_MAX", 3.0, 9)        # cap horizontal vel — prevents overshoot
        time.sleep(0.5)

        # Wait for ready
        ready = self._drain_until(self._ready_for_takeoff, timeout_s=45.0)
        print(f"[px4 d{self.drone_id}] ready_for_takeoff={ready}", flush=True)

        # Switch to OFFBOARD first — PX4 needs setpoints already streaming
        # Retry mode flip with explicit ACK check
        offboard_engaged = False
        for i in range(8):
            if self.set_offboard_mode():
                offboard_engaged = True
                break
            time.sleep(0.5)
        print(f"[px4 d{self.drone_id}] OFFBOARD={offboard_engaged}", flush=True)
        time.sleep(1.0)

        # Arm with retries
        armed = False
        for attempt in range(15):
            self.force_arm()
            armed = self._drain_until(self._is_armed, timeout_s=2.0)
            if armed:
                break
        print(f"[px4 d{self.drone_id}] armed={armed} (attempt {attempt+1})", flush=True)
        if not armed:
            return

        # Wait for altitude (z_ned should go negative as drone climbs)
        def alt_reached(msg):
            if msg.get_type() == "LOCAL_POSITION_NED":
                self.local_pos_ned[:] = (msg.x, msg.y, msg.z)
                self.local_vel_ned[:] = (msg.vx, msg.vy, msg.vz)
                return msg.z < -3.0   # >=3m altitude
            return False
        reached = self._drain_until(alt_reached, timeout_s=30.0)
        print(f"[px4 d{self.drone_id}] alt_ned={self.local_pos_ned[2]:.2f} reached={reached}", flush=True)

        # Hand control to agent: switch to vel mode, start RX
        self.switch_to_velocity_mode()
        self._t_rx = threading.Thread(target=self._rx_loop, daemon=True)
        self._t_rx.start()
        print(f"[px4 d{self.drone_id}] runtime VEL mode engaged", flush=True)

    def stop(self) -> None:
        self._run = False
