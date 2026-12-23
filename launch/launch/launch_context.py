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

"""Module for LaunchContext class."""

import asyncio
import collections
import contextlib
import os
from typing import Any
from typing import Deque
from typing import Dict
from typing import Iterable
from typing import Iterator
from typing import List  # noqa: F401
from typing import Mapping
from typing import MutableMapping
from typing import NamedTuple
from typing import NoReturn
from typing import Optional
from typing import Text
from typing import Union

import launch.logging

from .event import Event
from .event_handler import BaseEventHandler
from .substitution import Substitution


class EventHandlerScope(NamedTuple):
    """Copies of the scoped state of a context, taken when an event handler was registered."""

    context_locals: Dict[Text, Any]
    launch_configurations: Dict[Text, Any]
    environment: Dict[Text, Text]


class LaunchContext:
    """Runtime context used by various launch entities when being visited or executed."""

    def __init__(
        self,
        *,
        argv: Optional[Iterable[Text]] = None,
        noninteractive: bool = False
    ) -> None:
        """
        Create a LaunchContext.

        :param: argv stored in the context for access by the entities, None results in []
        :param: noninteractive if True (not default), this service will assume it has
            no terminal associated e.g. it is being executed from a non interactive script
        """
        self.__argv = argv if argv is not None else []
        self.__noninteractive = noninteractive

        self._event_queue: asyncio.Queue[Event] = asyncio.Queue()
        self._event_handlers: Deque[BaseEventHandler] = collections.deque()
        # Scopes captured for event handlers that asked for one, keyed by handler.
        self._event_handler_scopes: Dict[BaseEventHandler, EventHandlerScope] = {}
        self._completion_futures: List[asyncio.Future[Any]] = []

        self.__globals: Dict[Text, Any] = {}
        self.__locals_stack: List[Dict[Text, Any]] = []
        self.__locals: Dict[Text, Any] = {}
        self.__combined_locals_cache: Optional[Dict[Text, Any]] = None

        self.__launch_configurations_stack: List[Dict[Text, Any]] = []
        self.__launch_configurations: Dict[Text, Any] = {}

        self.__environment_stack: List[Mapping[Text, Text]] = []
        # We will reset to this copy when "reset_environment" is called
        self.__environment_reset: Mapping[Text, Text] = os.environ.copy()

        self.__is_shutdown = False
        self.__asyncio_loop: Optional[asyncio.AbstractEventLoop] = None

        self.__logger = launch.logging.get_logger(__name__)

    @property
    def argv(self) -> Union[Iterable[Text], List[Text]]:
        """Getter for argv."""
        return self.__argv

    @property
    def noninteractive(self) -> bool:
        """Getter for noninteractive."""
        return self.__noninteractive

    def _set_is_shutdown(self, state: bool) -> None:
        self.__is_shutdown = state

    @property
    def is_shutdown(self) -> bool:
        """Getter for is_shutdown."""
        return self.__is_shutdown

    def _set_asyncio_loop(self, loop: Optional[asyncio.AbstractEventLoop]) -> None:
        self.__asyncio_loop = loop

    @property
    def asyncio_loop(self):
        """Getter for asyncio_loop."""
        return self.__asyncio_loop

    def add_completion_future(self, completion_future: asyncio.Future[Any]) -> None:
        """Add an asyncio.Future to the list of futures that the LaunchService will wait on."""
        self._completion_futures.append(completion_future)

    def _push_locals(self) -> None:
        self.__locals_stack.append(dict(self.__locals))

    def _pop_locals(self) -> None:
        if not self.__locals_stack:
            raise RuntimeError('locals stack unexpectedly empty')
        self.__locals = self.__locals_stack.pop()
        self._clear_combined_locals_cache()

    def extend_globals(self, extensions: Dict[Text, Any]) -> None:
        """
        Extend the context.locals object permanently with new members.

        These "globals" are in the context.locals, but are overridden by
        overlapping keys provided by extend_locals().
        """
        self.__globals.update(extensions)
        self._clear_combined_locals_cache()

    def extend_locals(self, extensions: Dict[Text, Any]) -> None:
        """Extend the context.locals object with new members until popped."""
        self.__locals.update(extensions)
        self._clear_combined_locals_cache()

    def _clear_combined_locals_cache(self) -> None:
        self.__combined_locals_cache = None

    def _get_combined_locals(self) -> Dict[Text, Any]:
        if self.__combined_locals_cache is None:
            self.__combined_locals_cache = dict(self.__globals)
            self.__combined_locals_cache.update(self.__locals)
        return self.__combined_locals_cache

    def get_locals_as_dict(self) -> Dict[Text, Any]:
        """Access the context locals as a dictionary."""
        return self._get_combined_locals()

    @property  # noqa: A003
    def locals(self):  # noqa: A003
        """Getter for the locals."""
        class AttributeDict:

            def __init__(self, dict_in: Dict[Text, Any]):
                self.__dict__['__dict'] = dict_in

            def __getattr__(self, key: Text) -> Any:
                _dict = self.__dict__['__dict']
                if key not in _dict:
                    raise AttributeError(
                        "context.locals does not contain attribute '{}', it contains: [{}]".format(
                            key,
                            ', '.join(_dict.keys())
                        )
                    )
                return _dict[key]

            def __setattr__(self, key: Text, value: Any) -> NoReturn:
                raise AttributeError("can't set attribute '{}', locals are read-only".format(key))

        return AttributeDict(self._get_combined_locals())

    def _push_environment(self) -> None:
        self.__environment_stack.append(os.environ.copy())

    def _pop_environment(self) -> None:
        if not self.__environment_stack:
            raise RuntimeError('environment stack unexpectedly empty')

        # Note that we cannot just assign os.environ to the copy of the
        # environment that we saved during _push_environment() above.
        # That's because os.environ.copy() returns a dict, while os.environ
        # is a os._Environ object.  They act the same in many, but not all
        # circumstances.  Instead, when we go to pop the environment, we
        # clear out the current environment and push the values from the
        # copy one-by-one into os.environ.

        old_env = self.__environment_stack.pop()
        os.environ.clear()
        os.environ.update(old_env)

    def _reset_environment(self) -> None:
        # See the comment in _pop_environment for why we do this dance.
        os.environ.clear()
        os.environ.update(self.__environment_reset)

    def _replace_environment(self, environment: Mapping[Text, Text]) -> None:
        os.environ.clear()
        os.environ.update(environment)

    def _push_launch_configurations(self) -> None:
        self.__launch_configurations_stack.append(self.__launch_configurations.copy())

    def _pop_launch_configurations(self) -> None:
        if not self.__launch_configurations_stack:
            raise RuntimeError('launch_configurations stack unexpectedly empty')
        self.__launch_configurations = self.__launch_configurations_stack.pop()

    @property
    def launch_configurations(self) -> Dict[Text, Any]:
        """Getter for launch_configurations dictionary."""
        return self.__launch_configurations

    @property
    def environment(self) -> MutableMapping[Text, Text]:
        """Getter for environment variables dictionary."""
        return os.environ

    def would_handle_event(self, event: Event) -> bool:
        """Check whether an event would be handled or not."""
        return any(handler.matches(event) for handler in self._event_handlers)

    def register_event_handler(self, event_handler: BaseEventHandler,
                               append: bool = False) -> None:
        """
        Register a event handler.

        :param append: if 'true', the new event handler will be executed after the previously
            registered ones. If not, it will prepend the old handlers.
        """
        if append:
            self._event_handlers.append(event_handler)
        else:
            self._event_handlers.appendleft(event_handler)

    def unregister_event_handler(self, event_handler: BaseEventHandler) -> None:
        """Unregister an event handler."""
        self._event_handlers.remove(event_handler)
        self._event_handler_scopes.pop(event_handler, None)

    def _capture_event_handler_scope(self, event_handler: BaseEventHandler) -> None:
        """
        Remember the current locals, launch configurations and environment for a handler.

        The launch service restores them while the handler handles an event, so that the
        entities it returns are visited in the scope the handler was registered in.
        """
        self._event_handler_scopes[event_handler] = EventHandlerScope(
            context_locals=dict(self.__locals),
            launch_configurations=self.__launch_configurations.copy(),
            environment=dict(os.environ),
        )

    @contextlib.contextmanager
    def _event_handler_scope(self, event_handler: BaseEventHandler) -> Iterator[None]:
        """
        Enter the scope captured for the given handler, if any, and leave it afterwards.

        Locals are always pushed, so that the 'event' local set by the handler does not leak.
        Changes made inside a captured scope do not persist.
        """
        scope = self._event_handler_scopes.get(event_handler)
        self._push_locals()
        if scope is None:
            try:
                yield
            finally:
                self._pop_locals()
            return
        self.extend_locals(scope.context_locals)
        self._push_launch_configurations()
        self.__launch_configurations.clear()
        self.__launch_configurations.update(scope.launch_configurations)
        self._push_environment()
        self._replace_environment(scope.environment)
        try:
            yield
        finally:
            self._pop_environment()
            self._pop_launch_configurations()
            self._pop_locals()

    def emit_event_sync(self, event: Event) -> None:
        """Emit an event synchronously."""
        self.__logger.debug("emitting event synchronously: '{}'".format(event.name))
        self._event_queue.put_nowait(event)

    async def emit_event(self, event: Event) -> None:
        """Emit an event."""
        self.__logger.debug("emitting event: '{}'".format(event.name))
        await self._event_queue.put(event)

    def perform_substitution(self, substitution: Substitution) -> Text:
        """Perform substitution on given Substitution."""
        return substitution.perform(self)
