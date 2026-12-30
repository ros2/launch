# Copyright 2018 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for the LaunchDescriptionEntity class."""

import importlib.util
from pathlib import Path

import pytest

# Load the module directly so this test does not depend on optional runtime
# dependencies pulled in by the ``launch`` package __init__ (e.g. ament_index_python).
_MODULE_PATH = Path(__file__).resolve().parents[2] / 'launch' / 'launch_description_entity.py'
_spec = importlib.util.spec_from_file_location('launch_description_entity_under_test', _MODULE_PATH)
assert _spec is not None and _spec.loader is not None
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
LaunchDescriptionEntity = _module.LaunchDescriptionEntity


def test_launch_description_entity_constructors():
    """Test the constructors for LaunchDescriptionEntity class."""
    LaunchDescriptionEntity()


def test_launch_description_entity_methods():
    """Test the methods of the LaunchDescriptionEntity class."""
    class MockLaunchContext:
        ...

    lde = LaunchDescriptionEntity()
    with pytest.raises(NotImplementedError):
        lde.describe()
    assert isinstance(lde.describe_sub_entities(), list)
    assert isinstance(lde.describe_conditional_sub_entities(), list)
    assert lde.describe_details() == []
    assert lde.visit(MockLaunchContext()) is None
    assert lde.get_asyncio_future() is None


def test_launch_description_entity_describe_details_override():
    """Test that describe_details() can be overridden to report implementation details."""
    class MockLaunchDescriptionEntity(LaunchDescriptionEntity):
        def describe(self):
            return 'MockLaunchDescriptionEntity'

        def describe_details(self):
            return [('detail', [])]

    lde = MockLaunchDescriptionEntity()
    assert lde.describe_details() == [('detail', [])]
    assert LaunchDescriptionEntity().describe_details() == []
