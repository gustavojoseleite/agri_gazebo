"""A seção "Fator de tempo real" do README registra a medida de CPU do timer da degradação."""

from pathlib import Path
import re

README = Path(__file__).resolve().parents[2] / 'README.md'


def section():
    text = README.read_text()
    start = text.index('### Fator de tempo real')
    end = text.index('\n## ', start)
    return text[start:end]


def test_section_shows_the_cpu_command():
    assert 'measure_rtf.py --cpu' in section()


def test_section_has_before_and_after_rows_with_sensors_cpu():
    rows = [line for line in section().splitlines() if line.startswith('|')]
    before = [r for r in rows if re.search(r'\bantes\b', r)]
    after = [r for r in rows if re.search(r'\bdepois\b', r)]
    assert before and after, 'a tabela precisa de linhas "antes" e "depois"'
    header = ' '.join(rows[:2])
    assert 'sensors' in header and 'RTF' in header


def test_section_names_the_timer_change():
    text = section()
    assert '10 ms' in text and 'atraso' in text
