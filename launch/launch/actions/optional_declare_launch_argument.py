# Copyright 2026 Open Source Robotics Foundation, Inc.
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

"""Module for the OptionalDeclareLaunchArgument action."""

from .declare_launch_argument import DeclareLaunchArgument
from ..launch_context import LaunchContext


class OptionalDeclareLaunchArgument(DeclareLaunchArgument):
    """
    Action that declares a launch argument which may be omitted.

    Unlike :py:class:`DeclareLaunchArgument`, no error is raised when the
    argument is not provided and no default value is given.  If the argument
    is provided, it is validated exactly like a regular launch argument,
    including its choices.

    This is useful when the value is optional and the launch file has another
    source for it, for example a parameter file that should only be overridden
    when the user passes the argument.
    """

    @property
    def is_optional(self) -> bool:
        """Whether this launch argument may be omitted without an error."""
        return True

    def execute(self, context: LaunchContext) -> None:
        """Execute the action."""
        if self.name not in context.launch_configurations and self.default_value is None:
            return
        super().execute(context)
