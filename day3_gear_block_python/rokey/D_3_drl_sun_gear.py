# D_3_drl_sun_gear.py
# DRL "m0609_gear_pick_place_d_3" (2026-12-09)를 ROS2 Python으로 변환한 사용자 제공 코드.
# G1~G3: 일반 pick & place, G4: 순응제어 + BASE -Z 단계 하강/회전.
# 단계당 최대 1.5mm 하강. 10N 이상이면 하강 보류, 회전만 수행.
# 모니터링은 ROS 서비스 조회 기반이며 제어기 수준의 실시간 정지를 보장하지 않음.
# GEAR_ROBOT_SYSTEM=1: 에뮬레이터 테스트용 오류 처리 (연결 모드는 bringup에서 지정).
# GEAR_ONLY_SUN=1: G1~G3을 건너뛰고 G4만 실행.
import os
import math
import time

import rclpy
import DR_init
from rclpy.signals import SignalHandlerOptions
from dsr_msgs2.srv import MoveStop

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

# 0 = 실제 로봇, 1 = 에뮬레이터
ROBOT_SYSTEM = int(os.environ.get("GEAR_ROBOT_SYSTEM", "0"))
ONLY_SUN = os.environ.get("GEAR_ONLY_SUN", "0") == "1"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# 전역 파라미터
Z_UP = 100
Y_PLACE = 300
V1, A1 = 120, 120
V2, A2 = 120, 120

GEAR_THK = 20
APPROACH_DEPTH = Z_UP - GEAR_THK
FORCE_Z = 10  # 하강 보류 기준 [N]; 목표 힘을 인가하는 설정이 아님
MAX_FORCE = 30
WIGGLE_DEG = 15
WIGGLE_VEL, WIGGLE_ACC = 60, 120
INSERT_STEP = 1.5
INSERT_VEL, INSERT_ACC = 20, 40
SEAT_DEPTH = 10
SEAT_FORCE = 2.0
COMPLIANCE_Z = 1000
MAX_INSERT_CYCLES = 30
INSERT_TIMEOUT = 30.0
MONITOR_INTERVAL = 0.02
STOP_TIMEOUT = 3.0

TCP_NAME = "DoutC_GripperDA_v2"
TOOL_NAME = "Tool Weight"


def main(args=None):
    # Keep the ROS context alive on Ctrl+C so the finally block can stop motion.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("gear_pick_place", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()

    try:
        from DSR_ROBOT2 import (
            set_singular_handling, set_velj, set_accj, set_velx, set_accx,
            set_tcp, set_tool, set_robot_mode, set_ref_coord,
            ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS, get_tool_force,
            movej, movel, wait, check_motion,
            set_digital_output, get_current_posx,
            task_compliance_ctrl,
            release_compliance_ctrl,
            check_force_condition, check_position_condition, DR_AXIS_Z,
            DR_AVOID, DR_BASE, DR_MV_MOD_REL, DR_MV_RA_DUPLICATE,
            ON, OFF,
        )
        from DR_common2 import posx, posj
    except ImportError as e:
        log.error(f"Error importing DSR_ROBOT2 : {e}")
        node.destroy_node()
        rclpy.shutdown()
        raise

    stop_client = node.create_client(MoveStop, f"/{ROBOT_ID}/dsr_controller2/motion/move_stop")
    compliance_active = False
    motion_active = False

    def wait_for_driver():
        required = {
            "set_singularity_handling", "set_robot_mode", "set_current_tcp",
            "set_current_tool", "set_ref_coord", "move_joint", "move_line",
            "set_ctrl_box_digital_output", "get_current_posx", "get_tool_force",
            "task_compliance_ctrl",
            "release_compliance_ctrl", "check_motion", "move_stop",
            "check_force_condition", "check_position_condition",
        }
        deadline = time.monotonic() + 10.0
        for client in tuple(node.clients):
            if client.srv_name.rsplit("/", 1)[-1] not in required:
                continue
            remaining = max(0.0, deadline - time.monotonic())
            if not client.wait_for_service(timeout_sec=remaining):
                raise TimeoutError(f"Service unavailable: {client.srv_name}; check bringup/discovery")

    def stop_motion():
        nonlocal motion_active
        if not motion_active:
            return
        if not stop_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("MoveStop service unavailable; check robot on pendant")
        req = MoveStop.Request()
        req.stop_mode = 2  # Soft stop, as defined by dsr_msgs2/MoveStop.
        future = stop_client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=STOP_TIMEOUT)
        if not future.done():
            future.cancel()
            raise TimeoutError("MoveStop response timed out; check robot on pendant")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError("MoveStop failed; check robot on pendant")
        deadline = time.monotonic() + STOP_TIMEOUT
        while True:
            state = check_motion()
            if state == 0:
                motion_active = False
                return
            if state < 0 or time.monotonic() >= deadline:
                raise RuntimeError("Motion stop was not confirmed; no further motion commanded")
            time.sleep(MONITOR_INTERVAL)

    def finish_insertion():
        """Attempt every cleanup action, even if stopping or releasing fails."""
        nonlocal compliance_active
        errors = []
        try:
            stop_motion()
        except Exception as exc:
            errors.append(str(exc))
        if compliance_active and not motion_active:
            try:
                if release_compliance_ctrl() != 0:
                    raise RuntimeError("release_compliance_ctrl failed")
                compliance_active = False
            except Exception as exc:
                errors.append(str(exc))
        elif compliance_active:
            errors.append("Compliance retained: motion stop not confirmed; check pendant")
        if errors:
            raise RuntimeError("; ".join(errors))

    # 충돌/보호정지 후 다음 이동으로 넘어가지 않도록 반환값 확인.
    def _checked(fn, name):
        def wrapper(*args, **kwargs):
            nonlocal motion_active
            is_motion = name in ("movel", "movej")
            if is_motion:
                motion_active = True
            ret = fn(*args, **kwargs)
            if ret != 0:
                raise RuntimeError(f"{name} 실패 (ret={ret}) - 충돌/보호정지 여부를 펜던트에서 확인")
            if is_motion:
                motion_active = False
            return ret
        return wrapper

    movel = _checked(movel, "movel")
    movej = _checked(movej, "movej")
    set_digital_output = _checked(set_digital_output, "set_digital_output")

    # 티칭 포인트
    Global_G1 = posx(400.04, -189.13, 164.38, 136.75, 178.88, 136.81)
    Global_G2 = posx(353.55, -283.11, 164.14, 114.48, 178.82, 115.29)
    Global_G3 = posx(295.35, -195.84, 163.77, 136.50, 178.30, 137.80)
    Global_G4 = posx(350.18, -222.71, 164.18, 131.56, 177.28, 132.05)
    HOME = posj(0.00, 0.00, 90.00, 0.00, 90.00, 0.00)

    def rel(dx=0, dy=0, dz=0):
        return posx(dx, dy, dz, 0, 0, 0)

    # 그리퍼 제어 (컨트롤러 DO 1/2 조합)
    def grasp():
        set_digital_output(2, OFF)
        set_digital_output(1, ON)
        wait(0.3)

    def release():
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        wait(0.3)

    def pick_and_carry(g_pos):
        """g_pos 위에서 내려가 집고, 들어올려 Y_PLACE만큼 이동."""
        movel(g_pos, vel=V1, acc=A1, ref=DR_BASE)
        release()
        movel(rel(dz=-Z_UP), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        grasp()
        movel(rel(dz=Z_UP), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        movel(rel(dy=Y_PLACE), vel=V1, acc=A1, ref=DR_BASE, mod=DR_MV_MOD_REL)

    # G1~G3: 일반 pick & place
    def pick_place_gear(g_pos):
        pick_and_carry(g_pos)
        movel(rel(dz=-Z_UP), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        release()
        movel(rel(dz=Z_UP), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)

    def current_pose():
        pose, _ = get_current_posx(ref=DR_BASE)
        if not isinstance(pose, (list, tuple)) or len(pose) != 6:
            raise RuntimeError("Invalid robot pose; insertion aborted")
        if not all(math.isfinite(value) for value in pose):
            raise RuntimeError("Non-finite robot pose; insertion aborted")
        return pose

    def base_force():
        force = get_tool_force(ref=DR_BASE)
        if not isinstance(force, (list, tuple)) or len(force) != 6:
            raise RuntimeError("Invalid force feedback; insertion aborted")
        if not all(math.isfinite(value) for value in force):
            raise RuntimeError("Non-finite force feedback; insertion aborted")
        return force

    def pick_place_sun_gear(g_pos):
        nonlocal compliance_active
        pick_and_carry(g_pos)
        place_hover = current_pose()
        movel(rel(dz=-APPROACH_DEPTH), vel=V2, acc=A2,
              ref=DR_BASE, mod=DR_MV_MOD_REL)
        gear_pos = current_pose()
        target_z = gear_pos[2] - GEAR_THK
        seat_z = gear_pos[2] - SEAT_DEPTH
        log.info(f"[Sun gear] step descent: BASE -Z, max {INSERT_STEP} mm/step, "
                 f"pause at {FORCE_Z} N; target Z={target_z:.2f}")
        if set_ref_coord(DR_BASE) != 0:
            raise RuntimeError("set_ref_coord(DR_BASE) failed")
        assembly_ok = False
        stop_reason = "max cycles"
        try:
            compliance_active = True
            if task_compliance_ctrl(
                    stx=[3000, 3000, COMPLIANCE_Z, 50, 50, 10], time=0.2) != 0:
                raise RuntimeError("Compliance activation failed; no insertion commanded")
            wait(0.5)
            fz0 = base_force()[2]
            if abs(fz0) >= MAX_FORCE:
                raise RuntimeError("Initial BASE Fz exceeds force limit")

            def observe():
                cur_z = current_pose()[2]
                fz = base_force()[2]
                dfz = abs(fz - fz0)
                if abs(fz) >= MAX_FORCE or dfz >= MAX_FORCE or check_force_condition(
                        DR_AXIS_Z, min=MAX_FORCE, ref=DR_BASE) == 0:
                    raise RuntimeError(f"Force limit: Fz={fz:.2f}, dFz={dfz:.2f} N")
                if cur_z < target_z - 0.5:
                    raise RuntimeError(f"Depth overshoot: Z={cur_z:.2f}")
                at_seat = check_position_condition(
                    DR_AXIS_Z, max=seat_z, ref=DR_BASE) == 0
                contact = check_force_condition(
                    DR_AXIS_Z, min=SEAT_FORCE, ref=DR_BASE) == 0
                at_target = check_position_condition(
                    DR_AXIS_Z, max=target_z + 0.5, ref=DR_BASE) == 0
                seated = (at_seat and contact and dfz >= SEAT_FORCE) or at_target
                return cur_z, dfz, seated

            started = time.monotonic()
            for cycle in range(MAX_INSERT_CYCLES):
                for d_rz in (WIGGLE_DEG, -WIGGLE_DEG):
                    if time.monotonic() - started >= INSERT_TIMEOUT:
                        raise RuntimeError("Insertion timeout; gripper retained")
                    cur_z, dfz, assembly_ok = observe()
                    if assembly_ok:
                        stop_reason = "seated/depth reached"
                        break
                    step = 0.0 if dfz >= FORCE_Z else min(
                        INSERT_STEP, max(0.0, cur_z - target_z))
                    # Translation is BASE -Z, even when the tool is tilted.
                    # One synchronous command combines this step with BASE Z rotation.
                    movel(posx(0, 0, -step, 0, 0, d_rz),
                          vel=[INSERT_VEL, WIGGLE_VEL],
                          acc=[INSERT_ACC, WIGGLE_ACC],
                          ref=DR_BASE, mod=DR_MV_MOD_REL)
                    cur_z, dfz, assembly_ok = observe()
                    log.info(f"[Sun gear] cycle={cycle+1}, step={step:.2f} mm, "
                             f"Z={cur_z:.2f}, remaining={cur_z-target_z:.2f} mm, "
                             f"dFz={dfz:.2f} N")
                    if assembly_ok:
                        stop_reason = "seated/depth reached"
                        break
                if assembly_ok:
                    break
        finally:
            finish_insertion()
        if not assembly_ok:
            raise RuntimeError(f"Sun gear assembly failed: {stop_reason}; "
                               "gripper retained, no automatic retreat")
        release()
        movel(place_hover, vel=V2, acc=A2, ref=DR_BASE)
        log.info("Sun gear assembly OK")

    try:
        wait_for_driver()
        if set_singular_handling(DR_AVOID) != 0:
            raise RuntimeError("Singularity handling setup failed")
        set_velj(60.0)
        set_accj(100.0)
        set_velx(250.0, 80.625)
        set_accx(1000.0, 322.5)

        # 사용자 제공 코드의 수동 전환 -> TCP/Tool 설정 -> 자동 복귀 순서.
        ret_m1 = set_robot_mode(ROBOT_MODE_MANUAL)
        if ret_m1 != 0:
            raise RuntimeError("Cannot enter MANUAL mode for TCP/Tool setup")
        try:
            ret_tcp = set_tcp(TCP_NAME)
            ret_tool = set_tool(TOOL_NAME)
        finally:
            ret_m2 = set_robot_mode(ROBOT_MODE_AUTONOMOUS)
        log.info(f"set_robot_mode(MANUAL)={ret_m1}, set_tcp('{TCP_NAME}')={ret_tcp}, "
                 f"set_tool('{TOOL_NAME}')={ret_tool}, set_robot_mode(AUTONOMOUS)={ret_m2}")
        if ret_m2 != 0:
            raise RuntimeError("Cannot enter AUTONOMOUS mode; no motion commanded")
        if ret_tcp != 0 or ret_tool != 0:
            msg = "TCP/Tool 설정 실패 (TCP 가 틀리면 그리퍼 끝이 바닥에 박힘)"
            if ROBOT_SYSTEM == 0:
                log.error(msg + " -> 로봇을 움직이지 않고 종료")
                return
            log.warn(msg + " -> virtual 이라 계속 진행")

        release()
        movej(HOME, radius=0.00, ra=DR_MV_RA_DUPLICATE)

        for i, g in enumerate([] if ONLY_SUN else [Global_G1, Global_G2, Global_G3], start=1):
            log.info(f"Gear G{i} pick & place")
            pick_place_gear(g)

        log.info("Sun gear G4 pick & place")
        pick_place_sun_gear(Global_G4)
        log.info("Done")
    except KeyboardInterrupt:
        log.info("Program Stopped")
        finish_insertion()
    except Exception as e:
        log.error(f"Robot Error: {e}")
        finish_insertion()
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
