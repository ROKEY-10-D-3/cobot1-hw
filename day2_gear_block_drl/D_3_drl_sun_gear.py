## Title : m0609_gear_pick_place_d_3
## Time : 2026-12-09 19:28:09
Global_G1 = posx(400.04,-189.13,164.38,136.75,178.88,136.81)
Global_G2 = posx(353.55,-283.11,164.14,114.48,178.82,115.29)
Global_G3 = posx(295.35,-195.84,163.77,136.50,178.30,137.80)
Global_G4 = posx(350.18,-222.71,164.18,131.56,177.28,132.05)


def grasp():
    global System_test
    global Global_G1
    global Global_G2
    global Global_G3
    global Global_G4
    # SetNode
    set_digital_output(1,ON)
    # SetNode
    set_digital_output(2,OFF)
    # WaitNode
    wait(0.50)
    
_alias_sub_name_grasp = grasp

def release():
    global System_test
    global Global_G1
    global Global_G2
    global Global_G3
    global Global_G4
    # SetNode
    set_digital_output(1,OFF)
    # SetNode
    set_digital_output(2,ON)
    # WaitNode
    wait(0.50)
    
_alias_sub_name_release = release

set_singular_handling(DR_AVOID)
set_velj(60.0)
set_accj(100.0)
set_velx(250.0, 80.625, DR_OFF)
set_accx(1000.0, 322.5)
gLoop192809417 = 0
while gLoop192809417 < 1:
    # SetNode
    set_tcp("DoutC_GripperDA_v2")
    # SetNode
    set_tool("Tool Weight")
    # MoveJNode
    movej(posj(0.00, 0.00, 90.00, 0.00, 90.00, 0.00), radius=0.00, ra=DR_MV_RA_DUPLICATE)
    # CustomCodeNode
    # ======================================================
    # 그리퍼 제어 (컨트롤러 DO 1/2 조합)
    # ======================================================
    def grasp():
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        wait(0.3)
    
    def release():
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        wait(0.3)
    
    # ======================================================
    # 전역 파라미터
    # ======================================================
    Z_UP           = 100
    Y_PLACE        = 300
    V1, A1         = 120, 120
    V2, A2         = 120, 120
    
    GEAR_THK       = 20
    APPROACH_DEPTH = Z_UP - GEAR_THK
    FORCE_Z        = 15
    MAX_FORCE      = 30
    WIGGLE_DEG     = 15
    WIGGLE_PERIOD  = 0.7
    MAX_RETRY      = 5
    
    # ======================================================
    # G1~G3 : 기어 1/2/3 - 일반 pick & place
    # ======================================================
    def pick_place_gear(g_pos):
        movel(g_pos, vel=V1, acc=A1, ref=DR_BASE)
        movel(posx(0,0,-Z_UP,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        grasp()
        movel(posx(0,0, Z_UP,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        movel(posx(0,Y_PLACE,0,0,0,0), vel=V1, acc=A1, ref=DR_BASE, mod=DR_MV_MOD_REL)
        movel(posx(0,0,-Z_UP,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        release()
        movel(posx(0,0, Z_UP,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
    
    # ======================================================
    # G4 : Sun Gear - pick 동일, 끼움(place)은 순응+힘제어+재시도
    # ======================================================
    def pick_place_sun_gear(g_pos):
        movel(g_pos, vel=V1, acc=A1, ref=DR_BASE)
        movel(posx(0,0,-Z_UP,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        grasp()
        movel(posx(0,0, Z_UP,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        movel(posx(0,Y_PLACE,0,0,0,0), vel=V1, acc=A1, ref=DR_BASE, mod=DR_MV_MOD_REL)
    
        place_hover = get_current_posx(ref=DR_BASE)[0]
    
        movel(posx(0,0,-APPROACH_DEPTH,0,0,0), vel=V2, acc=A2, ref=DR_BASE, mod=DR_MV_MOD_REL)
        gear_pos = get_current_posx(ref=DR_BASE)[0]
    
        task_compliance_ctrl(stx=[3000, 3000, 100, 50, 50, 10], time=0.2)
        set_desired_force(fd=[0,0,-FORCE_Z,0,0,0], dir=[0,0,1,0,0,0], time=0.2, mod=DR_FC_MOD_REL)
    
        assembly_ok = False
    
        for retry in range(MAX_RETRY):
            move_periodic(amp=[0,0,0,0,0,WIGGLE_DEG], period=WIGGLE_PERIOD, atime=0.1, repeat=3, ref=DR_TOOL)
    
            pos_ok = check_position_condition(DR_AXIS_Z, min=gear_pos[2]-GEAR_THK, max=gear_pos[2]-10, ref=DR_BASE)
            force_ok = check_force_condition(DR_AXIS_Z, min=10, max=20, ref=DR_TOOL)
            over_force = check_force_condition(DR_AXIS_Z, max=MAX_FORCE, ref=DR_TOOL)
    
            if over_force:
                break
            if pos_ok and force_ok:
                assembly_ok = True
                break
    
        release_force()
        wait(0.2)
        release_compliance_ctrl()
        wait(0.1)
    
        release()
        movel(place_hover, vel=V2, acc=A2, ref=DR_BASE)
    
        if not assembly_ok:
            print("Sun gear assembly fail")
    
    # ======================================================
    # 실행
    # ======================================================
    for g in [Global_G1, Global_G2, Global_G3]:
        pick_place_gear(g)
    
    pick_place_sun_gear(Global_G4)
    
    gLoop192809417 = gLoop192809417 + 1
