"""O timer que solta as mensagens atrasadas só existe enquanto há mensagem retida.

Sem `delay`, o nó de sensor fica só com o `publish_state` de 1 s; com `delay`, cada mensagem
sai na hora devida, em ordem, e os valores publicados são os mesmos que sairiam sem atraso.
"""

import os
import random
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu

from agri_sensor_degradation.node import SensorNode
from agri_sensor_degradation.sensors import ImuSensor

DELAY = 0.4  # s
TOLERANCE = 0.15  # s de folga para a entrega depois da hora devida


@pytest.fixture
def rig():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(30, 99))
    rclpy.init()
    executor = SingleThreadedExecutor()
    sensor = SensorNode(ImuSensor(seed=3), namespace='/v')
    probe = rclpy.create_node('probe')
    received = []  # (hora de chegada no probe, mensagem)
    probe.create_subscription(Imu, '/v/imu/data',
                              lambda m: received.append((time.monotonic(), m)), 10)
    ideal = probe.create_publisher(Imu, '/v/_sim/imu/data', 10)
    for node in (sensor, probe):
        executor.add_node(node)

    def spin(seconds=0.5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)

    def send(marker):
        """Publica uma mensagem ideal marcada em `angular_velocity.z`; devolve a hora do envio."""
        msg = Imu()
        msg.header.stamp = sensor.get_clock().now().to_msg()
        msg.orientation.w = 1.0
        msg.angular_velocity.z = float(marker)
        sent = time.monotonic()
        ideal.publish(msg)
        spin(0.05)
        return sent

    spin(1.0)
    yield sensor, received, send, spin
    executor.shutdown()
    sensor.destroy_node()
    probe.destroy_node()
    rclpy.shutdown()


def fast_timers(node):
    """Os timers do nó com período menor que 1 s, os únicos que contam como periódicos aqui."""
    return [t for t in node.timers if t.timer_period_ns < 1_000_000_000 and not t.is_canceled()]


def markers(received):
    return [round(m.angular_velocity.z, 6) for _, m in received]


def test_no_fast_timer_without_delay(rig):
    sensor, received, send, spin = rig
    assert fast_timers(sensor) == []
    for i in range(5):
        send(i)
    spin(0.3)
    assert len(received) == 5
    assert fast_timers(sensor) == []


def test_delayed_messages_leave_on_time_and_in_order(rig):
    sensor, received, send, spin = rig
    sensor.set_parameters([Parameter('delay.seconds', value=DELAY),
                           Parameter('delay.enabled', value=True)])
    spin(0.2)
    received.clear()
    sent = [send(i) for i in range(4)]
    spin(DELAY + 0.5)
    assert markers(received) == [0.0, 1.0, 2.0, 3.0]
    for (arrived, _), start in zip(received, sent):
        assert arrived >= start + DELAY - 0.02
        assert arrived <= start + DELAY + TOLERANCE
    assert fast_timers(sensor) == [], 'o timer deve sumir quando a fila esvazia'


def test_messages_held_when_delay_is_switched_off_still_leave(rig):
    sensor, received, send, spin = rig
    sensor.set_parameters([Parameter('delay.seconds', value=DELAY),
                           Parameter('delay.enabled', value=True)])
    spin(0.2)
    received.clear()
    send(1)
    send(2)
    sensor.set_parameters([Parameter('delay.enabled', value=False)])
    spin(0.05)
    send(3)
    spin(0.1)
    assert markers(received) == [3.0], 'sem atraso a nova mensagem sai na hora'
    spin(DELAY + 0.3)
    assert sorted(markers(received)) == [1.0, 2.0, 3.0]
    assert fast_timers(sensor) == []


def test_delay_changed_at_runtime_takes_effect(rig):
    sensor, received, send, spin = rig
    sensor.set_parameters([Parameter('delay.seconds', value=1.5),
                           Parameter('delay.enabled', value=True)])
    spin(0.1)
    sensor.set_parameters([Parameter('delay.seconds', value=0.2)])
    spin(0.1)
    received.clear()
    start = send(7)
    spin(0.6)
    assert markers(received) == [7.0]
    assert received[0][0] <= start + 0.2 + TOLERANCE


def test_delay_does_not_change_the_values(rig):
    """Com ruído ligado e a mesma semente, a sequência sai igual com e sem atraso."""
    sensor, received, send, spin = rig
    noisy = [Parameter('noise.enabled', value=True), Parameter('noise.gyro', value=0.01),
             Parameter('seed', value=11)]

    def run(delayed):
        sensor.set_parameters(noisy + [Parameter('delay.seconds', value=0.2),
                                       Parameter('delay.enabled', value=delayed)])
        sensor.set_parameters([Parameter('seed', value=12)])
        sensor.set_parameters([Parameter('seed', value=11)])
        spin(0.1)
        received.clear()
        for i in range(6):
            send(i)
        spin(0.6)
        return [(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
                for _, m in received]

    plain = run(False)
    delayed = run(True)
    assert len(plain) == 6
    assert delayed == plain
