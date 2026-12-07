#!/usr/bin/env python3
"""
OpenFlowSim 外部智驾规控闭环示例脚本 (Mock AD Planning & Control Agent)
用法：
    python scripts/mock_ad_agent.py --host 127.0.0.1 --port 5555

协议：TCP JSON-Lines
- 接收 OpenFlowSim 每步推送的感知状态：{"step":..., "time":..., "ego":{...}, "lead_gap":..., "ttc":...}
- 运行 AEB + ACC 纵向规控算法，回传带步号的加速度指令：{"step": 42, "accel": -3.2}
"""

import argparse
import json
import socket


def compute_ad_accel(ego_speed: float, lead_gap: float, ttc: float) -> float:
    """简明 ACC + AEB 纵向规控策略：兼顾巡航舒适度与高危 Cut-in / 急刹紧急制动。"""
    target_speed = 20.0  # 72 km/h 巡航目标速度

    # 一级 AEB：高危碰撞风险，触发全力紧急制动
    if ttc < 1.6 or lead_gap < 7.5:
        return -7.5
    # 二级预警减速：中危跟车距离，线性平稳制动
    if ttc < 3.0 or lead_gap < 18.0:
        return -3.8
    # 常规 ACC 跟车与巡航
    desired_gap = 6.0 + 1.4 * ego_speed
    if lead_gap < desired_gap:
        gap_err = lead_gap - desired_gap
        return max(-3.0, min(0.5, 0.25 * gap_err))

    speed_err = target_speed - ego_speed
    return max(-2.5, min(2.2, 0.6 * speed_err))


def serve(host: str, port: int) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(1)
        print(f"[MockADAgent] 正在监听 {host}:{port}，等待 OpenFlowSim 连接...")

        while True:
            conn, addr = srv.accept()
            print(f"[MockADAgent] 已连接 OpenFlowSim 客户端: {addr}")
            with conn:
                reader = conn.makefile("r", encoding="utf-8")
                writer = conn.makefile("w", encoding="utf-8")
                frame_count = 0
                for line in reader:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line)
                    except json.JSONDecodeError:
                        continue

                    ego = msg.get("ego", {})
                    ego_speed = float(ego.get("speed", 0.0))
                    lead_gap = float(msg.get("lead_gap", 999.0))
                    ttc = float(msg.get("ttc", 99.9))

                    accel = compute_ad_accel(ego_speed, lead_gap, ttc)
                    writer.write(json.dumps({"step": msg.get("step"), "accel": round(accel, 3)}) + "\n")
                    writer.flush()

                    frame_count += 1
                    if frame_count % 50 == 0:
                        print(
                            f"[MockADAgent] step={msg.get('step')} t={msg.get('time'):.2f}s "
                            f"v={ego_speed:.1f}m/s gap={lead_gap:.1f}m ttc={ttc:.2f}s -> accel={accel:.2f}"
                        )
            print("[MockADAgent] 连接已关闭，继续等待下一次联调...")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="OpenFlowSim External AD Co-Sim Agent")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5555)
    args = parser.parse_args()
    serve(args.host, args.port)
