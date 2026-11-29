"""O processo `sensors` roda no `EventsExecutor` e entrega tudo, com e sem atraso, em sim time.

O executor padrão do rclpy refaz o conjunto de espera a cada acordada, e esse era o custo do
processo: com IMU a 100 Hz e odometria a 75 Hz, a CPU ia toda para o executor. O teste sobe o
`sensors` como processo, publica um /clock próprio e as mensagens ideais, e confere a saída.
"""
import os
import random
import subprocess
import time

import rclpy
import rclpy.executors
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu

from agri_sensor_degradation import node as sensors_node

CLOCK_HZ = 200.0
IMU_EVERY = 2  # uma IMU a cada 2 /clock: 100 Hz em tempo simulado
COUNT = 300


def test_main_uses_the_events_executor():
    executor = sensors_node.make_executor()
    try:
        # No Jazzy, `rclpy.experimental.EventsExecutor` é uma fábrica que devolve o executor C++.
        assert type(executor).__name__ == 'EventsExecutor'
    finally:
        executor.shutdown()


def run(extra):
    """Sobe o `sensors`, publica COUNT IMUs em sim time; devolve os atrasos em tempo simulado."""
    domain = random.randint(30, 99)
    process = subprocess.Popen(
        ['ros2', 'run', 'agri_sensor_degradation', 'sensors', '--ros-args', '-r', '__ns:=/v',
         '-p', 'use_sim_time:=true'] + extra,
        env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), start_new_session=True)
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('feeder', context=context)
    clock = node.create_publisher(Clock, '/clock', 10)
    ideal = node.create_publisher(Imu, '/v/_sim/imu/data', 10)
    now = [0.0]
    lags = []
    node.create_subscription(
        Imu, '/v/imu/data',
        lambda m: lags.append(now[0] - m.header.stamp.sec - m.header.stamp.nanosec * 1e-9),
        qos_profile_sensor_data)

    def stamp(t):
        return Time(sec=int(t), nanosec=int(round((t % 1.0) * 1e9)) % 1_000_000_000)

    try:
        # espera o processo assinar a IMU ideal
        deadline = time.monotonic() + 20.0
        while ideal.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.1)
        while node.count_publishers('/v/imu/data') == 0 and time.monotonic() < deadline:
            time.sleep(0.1)
        assert ideal.get_subscription_count() > 0, 'o sensors não subiu'
        time.sleep(1.0)  # a descoberta nos dois sentidos
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        k = 0
        sent = 0
        start = time.monotonic()
        # COUNT IMUs e mais 1,5 s de /clock para o atraso soltar as últimas
        total = COUNT * IMU_EVERY + int(1.5 * CLOCK_HZ)
        while k < total:
            k += 1
            now[0] = k / CLOCK_HZ
            clock.publish(Clock(clock=stamp(now[0])))
            if k % IMU_EVERY == 0 and sent < COUNT:
                msg = Imu()
                msg.header.stamp = stamp(now[0])
                msg.orientation.w = 1.0
                ideal.publish(msg)
                sent += 1
            executor.spin_once(timeout_sec=0.0)
            time.sleep(max(0.0, start + k / CLOCK_HZ - time.monotonic()))
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        executor.shutdown()
        return lags
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)
        os.killpg(process.pid, 2)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, 9)


def test_every_message_leaves_without_delay():
    lags = run([])
    assert len(lags) == COUNT
    assert max(lags) < 0.05


def test_delay_holds_each_message_in_sim_time():
    lags = run(['-p', 'delay.enabled:=true', '-p', 'delay.seconds:=0.5'])
    assert len(lags) == COUNT
    assert min(lags) >= 0.5 - 1e-6
    assert max(lags) <= 0.5 + 0.05
