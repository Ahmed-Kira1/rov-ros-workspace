import os

import pytest
import yaml


def vehicle_params_path():
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, '..', '..', 'rov_description', 'config', 'simple_rov.yaml')
    if os.path.exists(src):
        return os.path.normpath(src)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('rov_description'), 'config', 'simple_rov.yaml')


@pytest.fixture(scope='session')
def vehicle_params():
    with open(vehicle_params_path(), 'r') as f:
        return yaml.safe_load(f)
