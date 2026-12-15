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

"""Test frontend Entity and frontend type_utils annotations."""

import sys
import typing
from typing import get_args
from typing import get_type_hints
from typing import List
from typing import Optional

from launch.frontend.entity import Entity
from launch.frontend.type_utils import check_is_list_entity
from launch.frontend.type_utils import get_data_type_from_identifier
from launch.utilities.type_utils import AllowedTypesType


def test_entity_get_attr_type_annotations_allow_none():
    """Verify Entity.get_attr overloads and implementation allow data_type=None."""
    impl_hints = get_type_hints(Entity.get_attr)
    assert type(None) in get_args(impl_hints['data_type'])

    if sys.version_info >= (3, 11):
        none_overloads = [
            hints for overload_fn in typing.get_overloads(Entity.get_attr)
            for hints in [get_type_hints(overload_fn)]
            if 'data_type' in hints and hints['data_type'] is type(None)
        ]
        assert len(none_overloads) == 2
        assert any('optional' in hints for hints in none_overloads)
        assert any('optional' not in hints for hints in none_overloads)


def test_frontend_type_utils_none_handling():
    """Verify check_is_list_entity and get_data_type_from_identifier handle None."""
    hints = get_type_hints(check_is_list_entity)
    assert type(None) in get_args(hints['data_type'])

    id_hints = get_type_hints(get_data_type_from_identifier)
    assert id_hints['return'] == Optional[AllowedTypesType]

    assert check_is_list_entity(None) is False
    assert check_is_list_entity(str) is False
    assert check_is_list_entity(List[Entity]) is True

    assert get_data_type_from_identifier('yaml') is None
    assert get_data_type_from_identifier('str') is str
    assert get_data_type_from_identifier('list_of_int') == List[int]
