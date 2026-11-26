import pytest
import yaml

from inspection_runtime.paths import load_system_config


@pytest.mark.parametrize('system_options,override,expected', [
    ({}, None, True),
    ({}, '0', False),
    ({'enabled': False}, None, False),
    ({'enabled': False}, '1', True),
])
def test_workbench_yaml_is_loaded_without_environment_opt_in(
        tmp_path, monkeypatch, system_options, override, expected):
    (tmp_path / 'vision').mkdir()
    (tmp_path / 'vision/model_workbench.yaml').write_text(
        yaml.safe_dump({'enabled': True, 'python': 'training-python'}))
    system = tmp_path / 'system.yaml'
    system.write_text(yaml.safe_dump({'data_root': '/fixture', 'model_workbench': system_options}))
    monkeypatch.setenv('INSPECTION_CONFIG_ROOT', str(tmp_path))
    monkeypatch.setenv('INSPECTION_SYSTEM_CONFIG', str(system))
    monkeypatch.delenv('INSPECTION_MODEL_WORKBENCH', raising=False)
    if override is not None:
        monkeypatch.setenv('INSPECTION_MODEL_WORKBENCH', override)
    config = load_system_config()
    assert config['model_workbench']['enabled'] is expected
    assert config['model_workbench']['python'] == 'training-python'


def test_legacy_config_without_workbench_file_remains_supported(tmp_path, monkeypatch):
    system = tmp_path / 'system.yaml'
    system.write_text('data_root: /fixture\n')
    monkeypatch.setenv('INSPECTION_CONFIG_ROOT', str(tmp_path))
    monkeypatch.setenv('INSPECTION_SYSTEM_CONFIG', str(system))
    monkeypatch.delenv('INSPECTION_MODEL_WORKBENCH', raising=False)
    assert 'model_workbench' not in load_system_config()
