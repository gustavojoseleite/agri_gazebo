"""O `agri_gz_bringup.cpu` mede a CPU por processo lendo o /proc, para o `measure_rtf.py --cpu`."""

import pytest

from agri_gz_bringup import cpu

HZ = 100


def fake_proc(root, processes):
    """Cria um /proc mínimo: `processes` é {pid: (cmdline, utime, stime)}."""
    for pid, (cmdline, utime, stime) in processes.items():
        folder = root / str(pid)
        folder.mkdir(exist_ok=True)
        (folder / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in cmdline) + b'\0')
        # O 2º campo (comm) pode ter espaços e parênteses; utime e stime são o 14º e o 15º.
        fields = [str(pid), '(a (b) c)', 'S'] + ['0'] * 10 + [str(utime), str(stime)] + ['0'] * 5
        (folder / 'stat').write_text(' '.join(fields))
    (root / 'self').mkdir(exist_ok=True)
    (root / 'loadavg').write_text('1 2 3 4/5 6\n')


@pytest.mark.parametrize('cmdline, name', [
    (['/usr/bin/python3', '/ws/lib/agri_sensor_degradation/sensors', '--ros-args'], 'sensors'),
    (['python3', '-u', '/ws/lib/pkg/gnss_odometry'], 'gnss_odometry'),
    (['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge', '/clock@x'], 'parameter_bridge'),
    (['ruby', '/opt/ros/jazzy/bin/gz', 'sim', '-s', 'w.sdf'], 'gz sim'),
    (['gz', 'sim', '-r', 'w.sdf'], 'gz sim'),
    # o servidor do Gazebo reescreve o argv numa string só, com espaços
    (['gz sim /ws/share/worlds/citrus_farm.sdf -r -v 3 -s --headless-rendering'], 'gz sim'),
    (['/usr/bin/python3 /ws/lib/pkg/trail_follower --ros-args'], 'trail_follower'),
    (['/usr/bin/bash', '-c', 'x'], 'bash'),
])
def test_process_name(cmdline, name):
    assert cpu.process_name(cmdline) == name


def test_snapshot_reads_ticks_and_names(tmp_path):
    fake_proc(tmp_path, {10: (['/usr/bin/python3', '/l/sensors'], 30, 20),
                         11: (['gz', 'sim', 'w.sdf'], 400, 100)})
    snap = cpu.snapshot(str(tmp_path))
    assert snap == {10: ('sensors', 50), 11: ('gz sim', 500)}


def test_snapshot_skips_empty_cmdline_and_vanished(tmp_path):
    fake_proc(tmp_path, {10: ([], 5, 5), 12: (['/bin/x'], 1, 1)})
    (tmp_path / '13').mkdir()  # sumiu entre a listagem e a leitura
    assert cpu.snapshot(str(tmp_path)) == {12: ('x', 2)}


def test_usage_sums_by_name_and_sorts():
    before = {1: ('sensors', 100), 2: ('sensors', 100), 3: ('gz sim', 1000)}
    after = {1: ('sensors', 300), 2: ('sensors', 250), 3: ('gz sim', 1500),
             4: ('ukf_node', 50)}  # nasceu no meio: conta desde zero
    rows = cpu.usage(before, after, wall=5.0, hz=HZ)
    assert [n for n, _ in rows] == ['gz sim', 'sensors', 'ukf_node']
    assert dict(rows) == {'gz sim': pytest.approx(1.0), 'sensors': pytest.approx(0.7),
                          'ukf_node': pytest.approx(0.1)}


def test_usage_ignores_processes_that_ended():
    rows = cpu.usage({1: ('a', 10), 2: ('b', 10)}, {1: ('a', 60)}, wall=1.0, hz=HZ)
    assert rows == [('a', pytest.approx(0.5))]


def test_usage_rejects_nonpositive_wall():
    with pytest.raises(ValueError):
        cpu.usage({}, {}, wall=0.0, hz=HZ)


def test_format_table_lists_total():
    text = cpu.format_table([('gz sim', 1.0), ('sensors', 0.5)], cores=6)
    lines = text.splitlines()
    assert 'gz sim' in lines[1] and '1.00' in lines[1]
    assert lines[-1].startswith('total') and '1.50' in lines[-1] and '6' in lines[-1]
