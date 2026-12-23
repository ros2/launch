# Copyright 2018-2021 Open Source Robotics Foundation, Inc.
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

"""Module for OnProcessExit class."""

from typing import Any
from typing import Callable
from typing import cast
from typing import Optional
from typing import TYPE_CHECKING
from typing import Union

from .on_action_event_base import OnActionEventBase
from ..event import Event
from ..events.process import ProcessExited
from ..launch_context import LaunchContext
from ..some_entities_type import SomeEntitiesType

if TYPE_CHECKING:
    import launch  # noqa: F401
    import launch.actions  # noqa: F401


class OnProcessExit(OnActionEventBase):
    """
    Convenience class for handling a process exited event.

    It may be configured to only handle the exiting of a specific action,
    or to handle all exited processes.
    """

    def __init__(
        self,
        *,
        target_action:
            Optional[Union[
                Callable[['launch.actions.ExecuteLocal'], bool],
                'launch.actions.ExecuteLocal']] = None,
        on_exit:
            Union[
                SomeEntitiesType,
                Callable[[ProcessExited, LaunchContext], Optional[SomeEntitiesType]]
            ],
        **kwargs: Any
    ) -> None:
        """Create an OnProcessExit event handler."""
        from ..actions import ExecuteLocal
        super().__init__(
            action_matcher=cast(
                Optional[Union[Callable[['launch.Action'], bool], 'launch.Action']], target_action
                ),
            on_event=cast(
                Union[SomeEntitiesType,
                      Callable[[Event, LaunchContext], Optional[SomeEntitiesType]]],
                on_exit
                ),
            target_event_cls=ProcessExited,
            target_action_cls=ExecuteLocal,
            **kwargs,
        )
