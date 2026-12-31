"""The parameter file shows every parameter of the node, with its default."""

from pathlib import Path

import yaml

ROOT = Path(__file__).parents[2]


def parameters_in(block, prefix=''):
    """List the parameters of a block of the declaration, with their full names."""
    found = {}
    for name, content in block.items():
        if 'type' in content and isinstance(content['type'], str):
            found[prefix + name] = content
        else:
            found.update(parameters_in(content, prefix + name + '.'))
    return found


def values_in(block, prefix=''):
    """List the values of a block of the parameter file, with their full names."""
    found = {}
    for name, content in block.items():
        if isinstance(content, dict):
            found.update(values_in(content, prefix + name + '.'))
        else:
            found[prefix + name] = content
    return found


def test_the_file_has_every_parameter_with_its_default():
    """A parameter that is only in the code would be hidden from the user."""
    shown = values_in(
        yaml.safe_load((ROOT / 'config/xsens_mvn.yaml').read_text())['/**']['ros__parameters']
    )
    declared = yaml.safe_load((ROOT / 'parameters/xsens_mvn_parameters.yaml').read_text())['xsens_mvn']
    declared = parameters_in(declared)

    assert set(shown) == set(declared)
    for name, parameter in declared.items():
        assert parameter['description'], name
        assert shown[name] == parameter['default_value'], name
        assert type(shown[name]) is type(parameter['default_value']), name
