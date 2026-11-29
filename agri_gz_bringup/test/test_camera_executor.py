"""
O `main()` do `camera_distortion` gira o nó no `EventsExecutor`.

O executor padrão do rclpy refaz o conjunto de espera a cada acordada e, com tempo simulado, o
nó acorda a cada mensagem do `/clock`; o `EventsExecutor` não. O teste troca a classe do nó por
uma falsa e o `rclpy.spin` por um espião, roda o `main()` e confere o executor recebido.
"""

import rclpy

from agri_gz_bringup import camera_distortion


class _FakeNode:
    def destroy_node(self):
        pass


def test_main_spins_on_the_events_executor(monkeypatch):
    seen = {}

    def spin(node, executor=None):
        seen['executor'] = executor

    monkeypatch.setattr(camera_distortion, 'CameraDistortion', _FakeNode)
    monkeypatch.setattr(rclpy, 'spin', spin)
    camera_distortion.main()
    assert type(seen.get('executor')).__name__ == 'EventsExecutor'
