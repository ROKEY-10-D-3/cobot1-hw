"""Home the robot and open/close the gripper three times."""
import rclpy
import DR_init
import time
from dsr_msgs2.srv import (
    SetCurrentTool, SetCurrentTcp, SetCtrlBoxDigitalOutput, GetCtrlBoxDigitalInput,
    GetCurrentTool, GetCurrentTcp,
)

# for single robot
ROBOT_ID   = "dsr01"
ROBOT_MODEL= "m0609"
VELOCITY, ACC = 30, 30

DR_init.__dsr__id   = ROBOT_ID
DR_init.__dsr__model= ROBOT_MODEL

ON, OFF = 1, 0
CYCLE = 3


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("rokey_grip_simple", namespace=ROBOT_ID)

    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            movej,
            wait,
        )

        from DR_common2 import posj

    except ImportError as e:
        node.get_logger().error(f"Error importing DSR_ROBOT2 : {e}")
        node.destroy_node()
        rclpy.shutdown()
        raise

    def request(service_type, suffix, **values):
        name = f"/{ROBOT_ID}/dsr_controller2/{suffix}"
        client = node.create_client(service_type, name)
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                raise TimeoutError(f"Service unavailable: {name}. Check ROS discovery settings.")
            req = service_type.Request()
            for key, value in values.items():
                setattr(req, key, value)
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if not future.done():
                future.cancel()
                raise TimeoutError(f"Service response timed out: {name}")
            result = future.result()
            if result is None or not result.success:
                raise RuntimeError(f"Service failed: {name}")
            return result
        finally:
            node.destroy_client(client)

    # Wait for discovery before sending requests; the lesson's driver helpers
    # can otherwise send a request before a service has been discovered.
    def set_digital_output(index, value):
        request(SetCtrlBoxDigitalOutput, "io/set_ctrl_box_digital_output",
                index=index, value=value)

    def log_inputs():
        values = [request(GetCtrlBoxDigitalInput, "io/get_ctrl_box_digital_input",
                          index=index).value for index in (1, 2)]
        node.get_logger().info(f"Gripper feedback DI1={values[0]}, DI2={values[1]}")


    def grip():
        node.get_logger().info("set for digital output 1 0 for grip")
        set_digital_output(1, OFF)
        set_digital_output(2, OFF)
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        time.sleep(1)
        log_inputs()

    def release():
        node.get_logger().info("set for digital output 0 1 for release")
        set_digital_output(1, OFF)
        set_digital_output(2, OFF)
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        wait(1)
        log_inputs()
     
    homej = posj([0, 0, 90, 0, 90, 0])

    try:
        tool = request(GetCurrentTool, "tool/get_current_tool").info
        tcp = request(GetCurrentTcp, "tcp/get_current_tcp").info
        node.get_logger().info(f"Current tool: {tool}; TCP: {tcp}")
        if tool != "Tool Weight":
            request(SetCurrentTool, "tool/set_current_tool", name="Tool Weight")
        if tcp != "DoutC_GripperDA_v2":
            request(SetCurrentTcp, "tcp/set_current_tcp", name="DoutC_GripperDA_v2")

        node.get_logger().info(f"Moving to joint position: {homej}")
        if movej(homej, vel=VELOCITY, acc=ACC) != 0:
            raise RuntimeError("Home motion failed; gripper test stopped")

        for i in range(CYCLE):
            node.get_logger().info(f"=== Cycle {i+1}/{CYCLE} ===")

            grip()
            release()
            wait(1)

        node.get_logger().info("Gripper Test Complete")

    except KeyboardInterrupt:
        node.get_logger().info("Program Stopped")
    except Exception as e:
        node.get_logger().error(str(e))
        raise

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

