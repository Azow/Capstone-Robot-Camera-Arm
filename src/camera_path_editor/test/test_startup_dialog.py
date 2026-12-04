import json

from camera_path_editor import startup_dialog as sd


def test_clean_fills_defaults_and_drops_junk():
    assert sd.clean(None) == sd.DEFAULTS
    out = sd.clean({'arm': 'bogus', 'tab': 'controller', 'port': '  /dev/ttyACM0 ',
                    'sample_period': 'x', 'arrow_every': 0, 'free_spin': 'yes'})
    assert out['arm'] == 'none'
    assert out['tab'] == 'controller'
    assert out['port'] == '/dev/ttyACM0'
    assert out['sample_period'] == sd.DEFAULTS['sample_period']
    assert out['arrow_every'] == sd.DEFAULTS['arrow_every']
    assert out['free_spin'] is False


def test_save_then_load_round_trips(tmp_path):
    path = str(tmp_path / 'sub' / 'startup.json')
    chosen = dict(sd.DEFAULTS, arm='fake', tab='controller', sample_period=0.05, free_spin=True)
    sd.save(chosen, path)
    assert sd.load(path) == chosen
    assert json.load(open(path))['arm'] == 'fake'


def test_load_missing_or_broken_file_gives_defaults(tmp_path):
    assert sd.load(str(tmp_path / 'nope.json')) == sd.DEFAULTS
    broken = tmp_path / 'broken.json'
    broken.write_text('{not json')
    assert sd.load(str(broken)) == sd.DEFAULTS
