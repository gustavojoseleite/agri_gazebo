"""O README explica por que a ponte do relógio sobe depois do líder (R2)."""
from pathlib import Path

README = Path(__file__).resolve().parents[2] / 'README.md'


def _paragraph():
    text = README.read_text()
    start = text.index('Um só `/clock` serve o comboio inteiro')
    return text[start:text.index('\n\n', start)]


def test_the_readme_says_when_the_clock_bridge_starts():
    paragraph = _paragraph()
    assert '`create` do líder' in paragraph
    assert 'gz-transport' in paragraph


def test_the_readme_gives_the_measurement():
    paragraph = _paragraph()
    assert '2 travas em 16 partidas' in paragraph
    assert '0 em 30' in paragraph
