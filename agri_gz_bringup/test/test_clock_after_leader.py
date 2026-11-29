"""A ponte do relógio do comboio sobe só depois de o líder nascer (R1).

Subindo junto com o servidor do Gazebo, a `bridge_clock` às vezes perde o anúncio do `/clock`
no gz-transport e nunca entrega o relógio ao ROS. Na saída do `create` do líder, o servidor já
está de pé. O teste roda o `launch_setup` com os padrões dos argumentos, sem subir nada.
"""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import RegisterEventHandler
from launch_ros.actions import Node


def _actions():
    path = (Path(get_package_share_directory('agri_gz_bringup')) / 'launch'
            / 'convoy.launch.py')
    spec = importlib.util.spec_from_file_location('convoy_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for argument in module.generate_launch_description().get_launch_arguments():
        context.launch_configurations[argument.name] = ''.join(
            s.perform(context) for s in argument.default_value)
    context.launch_configurations['gui'] = 'false'
    return module.launch_setup(context)


def _name(action):
    return getattr(action, '_Node__node_name', None)


def _is_clock_bridge(action):
    return isinstance(action, Node) and _name(action) == 'bridge_clock'


def test_the_clock_bridge_does_not_start_with_the_server():
    assert not any(_is_clock_bridge(a) for a in _actions())


def test_the_clock_bridge_starts_when_the_leader_is_spawned():
    actions = _actions()
    leader_spawn = next(a for a in actions
                        if isinstance(a, Node) and a.node_executable == 'create')
    assert _name(leader_spawn) == 'spawn_pickup'
    handlers = [a.event_handler for a in actions if isinstance(a, RegisterEventHandler)
                and any(_is_clock_bridge(x)
                        for x in a.event_handler._OnActionEventBase__actions_on_event)]
    assert len(handlers) == 1
    others = [a for a in actions if isinstance(a, Node) and a is not leader_spawn]
    assert _targets(handlers[0], leader_spawn)
    assert not any(_targets(handlers[0], a) for a in others)


def _targets(handler, action):
    """Se o evento de saída de `action` dispara o `handler`.

    O `OnProcessExit` guarda o próprio alvo, quando recebe uma ação, ou uma função de comparação.
    """
    matcher = handler._OnActionEventBase__action_matcher
    return matcher(action) if callable(matcher) else matcher is action
