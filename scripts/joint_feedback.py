"""Convert the DM encoder's two centre codes to a legal zero-boundary command."""
import math

# With PMAX=12.5, 16-bit symmetric position feedback has no exact zero code.
HALF_COUNT = 12.5 / 65535


def command_position(measured, bounds):
    lower, upper = bounds
    at_zero_code = math.isclose(abs(measured), HALF_COUNT, rel_tol=0, abs_tol=1e-12)
    if at_zero_code and ((lower == 0 and measured < 0) or (upper == 0 and measured > 0)):
        return 0.0
    return measured


def capture_joint_limit(bus, motor_id, model_bounds):
    """Sample a stationary, disabled joint at an operator-positioned working limit."""
    import socket
    from read_motor_status import check_interface, transact

    check_interface(bus)
    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.bind((bus,))
        def query(rid=None):
            reply = transact(sock, motor_id, [], fd=rid is None, rid=rid,
                             expected_response_id=0x10 + motor_id)
            if not reply:
                raise ValueError("关节未回复，请检查 CAN")
            return reply
        if query(8)["value"] != motor_id or query(7)["value"] != 0x10 + motor_id:
            raise ValueError("电机反馈路由与记录不符")
        pmax, vmax = query(21)["value"], query(22)["value"]
        if pmax != 12.5 or not isinstance(vmax, (int, float)) or not 0 < vmax < 100:
            raise ValueError("编码器量程未确认")
        positions = []
        for _ in range(3):
            reply = query()
            if reply["status_code"] != 0 or abs((2*reply["velocity_raw"]/4095-1)*vmax) > 0.06:
                raise ValueError("记录工作限位需要关节静止、未使能")
            positions.append((2*reply["position_raw"]/65535-1)*pmax)
    if max(positions) - min(positions) > 0.005:
        raise ValueError("关节仍在移动")
    q = command_position(positions[-1], model_bounds)
    if not model_bounds[0] <= q <= model_bounds[1]:
        raise ValueError("现场读数与模型限位不一致，请先复核零位和方向")
    return q
