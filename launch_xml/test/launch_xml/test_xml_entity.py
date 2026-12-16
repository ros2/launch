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

"""Test XML Entity.get_attr with data_type=None and type annotations."""

from typing import get_args
from typing import get_type_hints
from typing import List
from typing import Type
import xml.etree.ElementTree as ET

from launch.frontend import Entity as BaseEntity
from launch_xml.entity import Entity

import pytest


def test_xml_entity_get_attr_type_annotations():
    """Verify XML Entity.get_attr data_type annotation includes None and List[BaseEntity]."""
    hints = get_type_hints(Entity.get_attr)
    data_type_args = get_args(hints['data_type'])
    assert type(None) in data_type_args
    assert Type[List[BaseEntity]] in data_type_args


def test_xml_entity_get_attr_data_type_none():
    """Verify XML Entity.get_attr handles data_type=None for YAML-style parsing."""
    element = ET.fromstring('<param count="42" flag="true" label="hello" />')
    entity = Entity(element)

    assert entity.get_attr('count', data_type=None) == 42
    assert entity.get_attr('flag', data_type=None) is True
    assert entity.get_attr('label', data_type=None) == 'hello'
    assert entity.get_attr('missing', data_type=None, optional=True) is None

    with pytest.raises(AttributeError):
        entity.get_attr('missing', data_type=None)


def test_xml_entity_children_have_parent():
    """Verify child entities point back to the entity they come from."""
    element = ET.fromstring('<executable cmd="ls"><env name="A" value="1"/></executable>')
    entity = Entity(element)
    assert entity.parent is None

    children = entity.children
    assert len(children) == 1
    assert children[0].parent is entity

    env = entity.get_attr('env', data_type=List[Entity])
    assert env[0].parent is entity


def test_xml_entity_get_attr_conversion_error_message():
    """Verify the conversion error message is readable."""
    entity = Entity(ET.fromstring('<executable shell="maybe"/>'))
    with pytest.raises(TypeError) as excinfo:
        entity.get_attr('shell', data_type=bool, can_be_str=False)
    assert "type '<class 'bool'>'. 'maybe' can not be converted" in str(excinfo.value)
