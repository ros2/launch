# Copyright 2019 Apex.AI, Inc.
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

import launch_testing
import launch_testing.markers


def test_parametrize_attribute():

    @launch_testing.parametrize('val', [1, 2, 3])
    def fake_test_description(arg):
        pass  # pragma: no cover

    assert hasattr(fake_test_description, '__parametrized__')


def test_binding_arguments():

    results = []

    @launch_testing.parametrize('val', [1, 2, 3])
    def fake_test_description(val):
        results.append(val)

    for func, params in fake_test_description():
        func()

    assert results == [1, 2, 3]


def test_binding_one_tuples():

    results = []

    @launch_testing.parametrize('val', [(1,), (2,), (3,)])
    def fake_test_description(val):
        results.append(val)

    for func, params in fake_test_description():
        func()

    assert results == [1, 2, 3]


def test_partial_binding():

    results = []

    @launch_testing.parametrize('val', ['x', 'y', 'z'])
    def fake_test_description(val, arg):
        results.append((val, arg))

    for index, (func, params) in enumerate(fake_test_description()):
        func(arg=index)

    assert results == [('x', 0), ('y', 1), ('z', 2)]


def test_multiple_args():

    results = []

    @launch_testing.parametrize('arg_1, arg_2', [(5, 10), (15, 20), (25, 30)])
    def fake_test_description(arg_1, arg_2):
        results.append((arg_1, arg_2))

    for index, (func, params) in enumerate(fake_test_description()):
        func()

    assert results == [(5, 10), (15, 20), (25, 30)]


def test_decorators_above_parametrize_reach_each_run():

    @launch_testing.markers.keep_alive
    @launch_testing.ready_to_test_action_timeout(3)
    @launch_testing.parametrize('val', [1, 2])
    def fake_test_description(val):
        pass  # pragma: no cover

    runs = list(fake_test_description())
    assert len(runs) == 2
    for func, params in runs:
        assert func.__markers__ == {'keep_alive': True}
        assert func.__ready_to_test_action_timeout__ == 3


def test_decorators_below_parametrize_reach_each_run():

    @launch_testing.parametrize('val', [1, 2])
    @launch_testing.markers.keep_alive
    @launch_testing.ready_to_test_action_timeout(3)
    def fake_test_description(val):
        pass  # pragma: no cover

    for func, params in fake_test_description():
        assert func.__markers__ == {'keep_alive': True}
        assert func.__ready_to_test_action_timeout__ == 3
