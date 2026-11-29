"""Mede a CPU por processo lendo o /proc, para o `measure_rtf.py --cpu`. Sem dependência de ROS."""

import os


def process_name(cmdline):
    """Nome de um processo a partir dos argumentos: 'gz sim', script Python ou executável."""
    args = list(cmdline)
    if len(args) == 1 and ' ' in args[0].strip():
        args = args[0].split()
    base = [os.path.basename(a) for a in args]
    for i, name in enumerate(base[:-1]):
        if name == 'gz' and base[i + 1] == 'sim' and i <= 1:
            return 'gz sim'
    if base and base[0].startswith('python'):
        for arg in args[1:]:
            if not arg.startswith('-'):
                return os.path.basename(arg)
    return base[0] if base else ''


def _ticks(stat):
    """utime + stime de um `stat`; o `comm` pode ter espaços e parênteses."""
    fields = stat[stat.rindex(')') + 1:].split()
    # Depois do `)` o campo 3 (estado) é o índice 0, então utime (14) é o 11 e stime o 12.
    return int(fields[11]) + int(fields[12])


def snapshot(proc='/proc'):
    """Devolve {pid: (nome, utime + stime)} dos processos visíveis em `proc`."""
    result = {}
    for entry in os.listdir(proc):
        if not entry.isdigit():
            continue
        try:
            with open(os.path.join(proc, entry, 'cmdline'), 'rb') as f:
                raw = f.read()
            cmdline = [a.decode(errors='replace') for a in raw.split(b'\0') if a]
            if not cmdline:
                continue
            with open(os.path.join(proc, entry, 'stat')) as f:
                ticks = _ticks(f.read())
        except (OSError, ValueError, IndexError):
            continue
        result[int(entry)] = (process_name(cmdline), ticks)
    return result


def usage(before, after, wall, hz):
    """Núcleos usados por nome na janela, do maior para o menor."""
    if wall <= 0:
        raise ValueError('a janela de medida precisa ser positiva')
    cores = {}
    for pid, (name, ticks) in after.items():
        start = before[pid][1] if pid in before else 0
        cores[name] = cores.get(name, 0.0) + (ticks - start) / hz / wall
    return sorted(cores.items(), key=lambda item: item[1], reverse=True)


def format_table(rows, cores):
    """Tabela de texto com uma linha por nome e o total no fim."""
    lines = ['processo                          núcleos']
    for name, value in rows:
        lines.append(f'{name:<32} {value:>8.2f}')
    total = sum(value for _, value in rows)
    lines.append(f'{"total":<32} {total:>8.2f} de {cores} núcleos')
    return '\n'.join(lines)
