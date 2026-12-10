## Title : m0609_block_sort
## Time : 2026-12-09 19:55:57
Global_P1 = posx(497.36,-146.95,53.53,134.13,177.35,134.86)
Global_P2 = posx(600.03,-146.72,53.49,134.50,177.42,135.06)
Global_P3 = posx(600.01,-42.64,53.44,139.60,177.60,140.15)
Global_P4 = posx(497.70,-42.02,52.36,149.97,177.30,150.68)
Global_Q1 = posx(498.73,4.93,51.46,159.99,176.79,160.57)
Global_Q2 = posx(601.09,5.08,51.80,159.81,176.73,160.13)
Global_Q3 = posx(600.75,106.86,51.47,160.11,176.97,160.32)
Global_Q4 = posx(497.65,107.49,50.98,165.69,176.96,165.53)


set_singular_handling(DR_AVOID)
set_velj(60.0)
set_accj(100.0)
set_velx(250.0, 80.625, DR_OFF)
set_accx(1000.0, 322.5)
gLoop195557662 = 0
while gLoop195557662 < 1:
    # SetNode
    set_tcp("DoutC_GripperDA_v2")
    # SetNode
    set_tool("Tool Weight")
    # SetNode
    set_ref_coord(0)
    # CustomCodeNode
    # ========================================
    # Metal Block Height Sorting
    # Doosan M0609 - DRL
    # ========================================
    
    # 1. Configuration
    # ----------------------------------------
    
    SAFE_Z = 200.0
    SCAN_START_Z = 100.0
    SCAN_MIN_Z = 45.0
    
    MOVE_VEL = 150
    MOVE_ACC = 150
    
    PICK_VEL = 30
    PICK_ACC = 40
    
    FORCE_TARGET = 8.0
    SCAN_VEL = 80.0
    FORCE_TIME = 1.0
    
    INIT_FORCE_CHECK = 5.0
    LATERAL_LIMIT = 5.0
    TOUCH_THRESHOLD = 2.5
    
    FORCE_LIMIT = 15.0
    TORQUE_LIMIT = 3.0
    
    STIFFNESS = [3000,3000,3000,200,200,200]
    
    WAIT_GRIP = 0.5
    N = 9
    
    RUN_ALL = True
    
    
    # 2. Gripper control
    # ----------------------------------------
    
    def grasp():
    
        set_digital_output(2, OFF)
        set_digital_output(1, ON)
        wait(WAIT_GRIP)
    
    
    def release():
    
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        wait(WAIT_GRIP)
    
    
    # 3. Position calculation
    # ----------------------------------------
    
    def at_z(p, z):
    
        return posx(
            p[0], p[1], z,
            p[3], p[4], p[5]
        )
    
    
    def make_grid(p1, p2, p3, p4):
    
        cells = []
    
        for r in range(3):
    
            for c in range(3):
    
                u = c / 2.0
                v = r / 2.0
    
                xyz = []
    
                for k in range(3):
    
                    value = (
                        (1-u)*(1-v)*p1[k]
                        + (1-u)*v*p2[k]
                        + u*v*p3[k]
                        + u*(1-v)*p4[k]
                    )
    
                    xyz.append(value)
    
                p = posx(
                    xyz[0],
                    xyz[1],
                    xyz[2],
                    p1[3],
                    p1[4],
                    p1[5]
                )
    
                cells.append(p)
    
        return cells
    
    
    # 4. Height measurement
    # ----------------------------------------
    
    def measure_height(p):
    
        app = at_z(p, SAFE_Z)
        start = at_z(p, SCAN_START_Z)
    
        if movel(app, vel=MOVE_VEL,
                 acc=MOVE_ACC) < 0:
            return None
    
        if SCAN_START_Z < SAFE_Z:
    
            if movel(start, vel=SCAN_VEL,
                     acc=MOVE_ACC) < 0:
                return None
    
        if task_compliance_ctrl(
            stx=STIFFNESS,
            time=0.5
        ) < 0:
            return None
    
        detected = False
        measured_z = 0.0
        reason = "Timeout"
        peak_force = 0.0
        contact_force = 0.0
    
        force_started = False
        force_off_result = 0
        compliance_off_result = 0
    
        try:
    
            wait(0.5)
    
            f0 = get_tool_force(DR_BASE)
    
            if max(abs(f0[0]),
                   abs(f0[1]),
                   abs(f0[2])) >= INIT_FORCE_CHECK:
    
                reason = "Initial force error"
                return None
    
            if max(abs(f0[3]),
                   abs(f0[4]),
                   abs(f0[5])) >= TORQUE_LIMIT:
    
                reason = "Initial torque error"
                return None
    
            force_started = True
    
            result = set_desired_force(
                fd=[0,0,-FORCE_TARGET,0,0,0],
                dir=[0,0,1,0,0,0],
                time=FORCE_TIME,
                mod=DR_FC_MOD_REL
            )
    
            if result < 0:
    
                reason = "Force control error"
                return None
    
            for t in range(8000):
    
                current, sol = get_current_posx(
                    DR_BASE
                )
    
                f = get_tool_force(DR_BASE)
    
                fx = abs(f[0])
                fy = abs(f[1])
                fz = abs(f[2])
    
                peak_force = max(
                    peak_force, fx, fy, fz
                )
    
                if current[2] <= SCAN_MIN_Z:
    
                    reason = "Minimum Z reached"
                    break
    
                if max(fx, fy, fz) >= FORCE_LIMIT:
    
                    reason = "Force limit exceeded"
                    break
    
                if max(abs(f[3]),
                       abs(f[4]),
                       abs(f[5])) >= TORQUE_LIMIT:
    
                    reason = "Torque limit exceeded"
                    break
    
                if abs(f[0]-f0[0]) >= LATERAL_LIMIT:
    
                    reason = "X collision"
                    break
    
                if abs(f[1]-f0[1]) >= LATERAL_LIMIT:
    
                    reason = "Y collision"
                    break
    
                if abs(f[2]-f0[2]) >= TOUCH_THRESHOLD:
    
                    measured_z = current[2]
                    contact_force = abs(f[2]-f0[2])
    
                    detected = True
                    reason = "Contact detected"
    
                    break
    
                wait(0.01)
    
        finally:
    
            try:
    
                if force_started:
                    force_off_result = release_force(0)
    
            finally:
    
                compliance_off_result = (
                    release_compliance_ctrl()
                )
    
            tp_log("Result: " + reason)
            tp_log("Sampled peak F: " + str(peak_force))
            tp_log("Contact dF: " + str(contact_force))
            tp_log("Contact Z: " + str(measured_z))
    
        if force_off_result < 0:
            return None
    
        if compliance_off_result < 0:
            return None
    
        if not detected:
    
            tp_log(reason)
            return None
    
        if movel(app, vel=PICK_VEL,
                 acc=PICK_ACC) < 0:
            return None
    
        return measured_z - p[2]
    
    
    # 5. Sorting
    # ----------------------------------------
    
    def sort_blocks(heights):
    
        order = [0,1,2,3,4,5,6,7,8]
    
        for a in range(N-1):
    
            for b in range(N-1-a):
    
                left = order[b]
                right = order[b+1]
    
                if heights[left] > heights[right]:
    
                    temp = order[b]
                    order[b] = order[b+1]
                    order[b+1] = temp
    
        return order
    
    
    # 6. Pick and Place
    # ----------------------------------------
    
    def pick_and_place(pick, place):
    
        pick_app = at_z(pick, SAFE_Z)
        place_app = at_z(place, SAFE_Z)
    
        if movel(pick_app, vel=MOVE_VEL,
                 acc=MOVE_ACC) < 0:
            return False
    
        release()
    
        if movel(pick, vel=PICK_VEL,
                 acc=PICK_ACC) < 0:
            return False
    
        grasp()
    
        if movel(pick_app, vel=PICK_VEL,
                 acc=PICK_ACC) < 0:
            return False
    
        if movel(place_app, vel=MOVE_VEL,
                 acc=MOVE_ACC) < 0:
            return False
    
        if movel(place, vel=10,
                 acc=PICK_ACC) < 0:
            return False
    
        release()
    
        if movel(place_app, vel=PICK_VEL,
                 acc=PICK_ACC) < 0:
            return False
    
        return True
    
    
    # 7. Main process
    # ----------------------------------------
    
    def main():
    
        pick_cells = make_grid(
            Global_P1,
            Global_P2,
            Global_P3,
            Global_P4
        )
    
        place_cells = make_grid(
            Global_Q1,
            Global_Q2,
            Global_Q3,
            Global_Q4
        )
    
        set_ref_coord(DR_BASE)
    
        if not (SAFE_Z >= SCAN_START_Z
                and SCAN_START_Z > SCAN_MIN_Z):
    
            tp_log("Invalid Z configuration")
            return
    
        for i in range(N):
    
            if SAFE_Z <= pick_cells[i][2]:
                return
    
            if SAFE_Z <= place_cells[i][2]:
                return
    
        current, sol = get_current_posx(DR_BASE)
    
        if current[2] < SAFE_Z:
            movel(at_z(current, SAFE_Z), vel=MOVE_VEL, acc=MOVE_ACC)
    
        grasp()
    
        heights = [0.0] * N
    
        for i in range(N):
    
            h = measure_height(pick_cells[i])
    
            if h is None:
    
                tp_log(
                    "Failed at cell " + str(i+1)
                )
    
                return
    
            heights[i] = h
    
            tp_log(
                "Cell " + str(i+1)
                + " height: " + str(h)
            )
    
        order = sort_blocks(heights)
    
        display_order = []
    
        for i in range(N):
    
            display_order.append(order[i]+1)
    
        tp_log("Height: " + str(heights))
        tp_log("Order: " + str(display_order))
    
        for j in range(N):
    
            pick_index = order[j]
            place_index = j
    
            tp_log(
                "Move cell "
                + str(pick_index+1)
                + " to "
                + str(place_index+1)
            )
    
            success = pick_and_place(
                pick_cells[pick_index],
                place_cells[place_index]
            )
    
            if not success:
    
                tp_log("Transfer failed")
                return
    
        tp_log("Sorting Complete")
    
    
    # 8. Execution
    # ----------------------------------------
    
    main()
    
    gLoop195557662 = gLoop195557662 + 1
