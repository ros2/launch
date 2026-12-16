# Copyright 2026 Tran Hoai Phu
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

"""Test YAML Entity.get_attr with data_type=None and type annotations."""

from typing import get_args
from typing import get_type_hints
from typing import List
from typing import Type

from launch.frontend import Entity as BaseEntity
from launch_yaml.entity import Entity

import pytest


def test_yaml_entity_get_attr_type_annotations():
    """Verify YAML Entity.get_attr data_type annotation includes None and List[BaseEntity]."""
    hints = get_type_hints(Entity.get_attr)
    data_type_args = get_args(hints['data_type'])
    assert type(None) in data_type_args
    assert Type[List[BaseEntity]] in data_type_args


def test_yaml_entity_get_attr_data_type_none():
    """Verify YAML Entity.get_attr handles data_type=None for any valid YAML value."""
    entity = Entity({'count': 42, 'flag': True, 'label': 'hello', 'items': [1, 2]}, 'param')

    assert entity.get_attr('count', data_type=None) == 42
    assert entity.get_attr('flag', data_type=None) is True
    assert entity.get_attr('label', data_type=None) == 'hello'
    assert entity.get_attr('items', data_type=None) == [1, 2]
    assert entity.get_attr('missing', data_type=None, optional=True) is None

    with pytest.raises(AttributeError):
        entity.get_attr('missing', data_type=None)


def test_yaml_entity_without_value():
    """Verify an entity written with no value, e.g. `- reset_env:`, has no keys."""
    entity = Entity(None, 'reset_env')
    assert entity.get_attr('missing', optional=True) is None
    entity.assert_entity_completely_parsed()


def test_yaml_entity_empty_list_of_entities():
    """Verify an empty list of nested entities, e.g. `env: []`, is an empty list."""
    entity = Entity({'cmd': 'ls', 'env': []}, 'executable')
    assert entity.get_attr('env', data_type=List[Entity]) == []


def test_yaml_entity_children_have_parent():
    """Verify child entities point back to the entity they come from."""
    entity = Entity(
        {'env': [{'name': 'A', 'value': '1'}], 'children': [{'log_info': {'message': 'x'}}]},
        'group')
    assert entity.get_attr('env', data_type=List[Entity])[0].parent is entity
    assert entity.children[0].parent is entity


def test_yaml_entity_children_error_message():
    """Verify the error for an entity without children is readable."""
    with pytest.raises(ValueError) as excinfo:
        Entity({'scoped': True}, 'group').children
    assert 'children entities. That can be' in str(excinfo.value)
