#!/usr/bin/env python3
"""Return once the simulator publishes /scan steadily (no gap over 0.2 s for 3 s).

In a fresh container the simulator compiles its obstacle ray casting (numba) when the first obstacles
appear and nearly stops for about 35 s. A car that starts in that window loses its localization: the
EKF integrates the first speed after the gap over the whole gap (rehearsal r3_first, 9 m in one step).
"""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# main 함수는 이석규 담당
# main 함수는 이석규 담당
def main():
    rclpy.init()
    node = rclpy.create_node('wait_sim')
    arrivals = []
    node.create_subscription(LaserScan, '/scan', lambda _: arrivals.append(time.monotonic()), qos_profile_sensor_data)
    start = time.monotonic()
    told = False
    while True:
        if not rclpy.ok():  # Ctrl+C: rclpy only shuts its context down, the loop has to leave by itself
            sys.exit(130)
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        recent = [stamp for stamp in arrivals if now - stamp < 3.0]
        steady = (len(arrivals) > len(recent) and recent and now - recent[-1] < 0.2
                  and max(b - a for a, b in zip([now - 3.0] + recent, recent)) < 0.2)
        if steady:
            break
        if now - start > 10. and not told:
            told = True
            print('[대기] 시뮬레이터가 아직 정상 속도가 아닙니다(첫 실행은 1분쯤 걸릴 수 있음). 기다리는 중...', flush=True)
        if now - start > 300.:
            print('[오류] 시뮬레이터의 /scan 이 5분 동안 정상 속도로 오지 않았습니다. 1_stack.sh 가 켜져 있는지 확인하세요.', flush=True)
            sys.exit(1)
        arrivals[:] = arrivals[-400:]
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
