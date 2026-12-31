# Copyright 2019 Open Source Robotics Foundation, Inc.  # noqa: A005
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

"""Module for the launch specific logging."""

import codecs
import datetime
import locale
import logging
import logging.handlers
import os
import re
import socket
import sys
from typing import (Any, Dict, List, Literal, Optional, Protocol, Set, Tuple,
                    Type, Union)

from typing_extensions import TypeAlias

from . import handlers

__all__ = [
    'get_logger',
    'get_output_loggers',
    'handlers',
    'launch_config',
    'reset',
]


class FactoryCallable(Protocol):

    def __call__(self, a: str, encoding: str) -> logging.Handler: ...


LogStyle: TypeAlias = Literal['%', '{', '$']

# Formats behind the 'default' and 'default_with_timestamp' format aliases.
_DEFAULT_FORMAT = '[{levelname}] [{name}]: {message}'
_DEFAULT_FORMAT_WITH_TIMESTAMP = '{created:.7f} ' + _DEFAULT_FORMAT
# Formatter for process output on the screen, which is logged as is.
_MESSAGE_ONLY_FORMATTER = logging.Formatter('{message}', style='{')
# Color and text style escape sequences, e.g. '\033[0m' or '\033[7;32;41m'.
# osrf_pycommon.terminal_color only matches sequences with a single code.
_COLOR_ESCAPE_SEQUENCE_REGEX = re.compile(r'\033\[[0-9;:]*m')


class _StripColorFormatter(logging.Formatter):
    """Formatter that removes color escape sequences."""

    def format(self, record: logging.LogRecord) -> str:  # noqa: A003
        return _COLOR_ESCAPE_SEQUENCE_REGEX.sub('', super().format(record))


def _get_logging_directory() -> str:
    """
    Get logging directory path.

    Uses various environment variables to construct a logging directory path.

    Use $ROS_LOG_DIR if ROS_LOG_DIR is set and not empty.
    Otherwise, use $ROS_HOME/log, using ~/.ros for ROS_HOME if not set or if empty.

    It also expands '~' to the current user's home directory,
    and normalizes the path, converting the path separator if necessary.

    :return: the path to the logging directory
    """
    log_dir = os.environ.get('ROS_LOG_DIR')
    if not log_dir:
        log_dir = os.environ.get('ROS_HOME')
        if not log_dir:
            log_dir = os.path.join('~', '.ros')
        log_dir = os.path.join(log_dir, 'log')
    return os.path.normpath(os.path.expanduser(log_dir))


def _make_unique_log_dir(*, base_path: str) -> str:
    """
    Make a unique directory for logging.

    :param: base_path for directory creation
    :return: the path to the created directory
    """
    while True:
        now = datetime.datetime.now()
        datetime_str = now.strftime('%Y-%m-%d-%H-%M-%S-%f')
        log_dirname = '{0}-{1}-{2}'.format(
            datetime_str, socket.gethostname(), os.getpid()
        )
        log_dir = os.path.join(base_path, log_dirname)
        # Check that filename does not exist
        # TODO(hidmic): fix (unlikely) TOCTTOU race
        if not os.path.isdir(log_dir):
            os.makedirs(log_dir, exist_ok=True)
            return log_dir


def _renew_latest_log_dir(*, log_dir: str) -> bool:
    """
    Renew the symbolic link to the latest logging directory.

    :param log_dir: the current logging directory
    :return True if the link was successfully created/updated, False otherwise
    """
    base_dir = os.path.dirname(log_dir)
    latest_dir = os.path.join(base_dir, 'latest')

    if os.path.lexists(latest_dir):
        if not os.path.islink(latest_dir):
            return False
        os.unlink(latest_dir)
    os.symlink(log_dir, latest_dir, target_is_directory=True)
    return True


class LaunchConfig:
    """Launch Logging Configuration class."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._log_dir = None
        self._log_file_name = 'launch.log'
        self.file_handlers: Dict[str, logging.Handler] = {}
        self.screen_handler = None
        self.screen_formatter: Optional[logging.Formatter] = None
        self.file_formatter: Optional[logging.Formatter] = None
        self.file_formatter_class: Type[logging.Formatter] = logging.Formatter
        self._log_handler_factory: Optional[FactoryCallable] = None
        logging.root.setLevel(logging.INFO)
        self.set_screen_format('default')
        self.set_log_format('default')

    @property
    def level(self) -> int:
        return logging.root.getEffectiveLevel()

    @level.setter
    def level(self, new_level: int) -> None:
        """
        Set up launch logging verbosity level for all loggers.

        :param new_level: the default log level used for all loggers.
        """
        logging.root.setLevel(new_level)

    @property
    def log_file_name(self) -> str:
        """Get the current log file name."""
        return self._log_file_name

    @log_file_name.setter
    def log_file_name(self, log_file_name: str):
        """
        Set the name of the log file.

        :param log_file_name: the name of the log file where logger output should be written.
        """
        self._log_file_name = log_file_name

    @property
    def log_dir(self):
        """Get the current log directory, generating it if necessary."""
        if self._log_dir is None:
            self._log_dir = _make_unique_log_dir(
                base_path=_get_logging_directory()
            )
            try:
                success = _renew_latest_log_dir(log_dir=self._log_dir)
                if not success:
                    import warnings
                    warnings.warn(
                        'Cannot create a symlink to latest log directory')

            except OSError as e:
                import warnings
                warnings.warn(
                    ('Cannot create a symlink to latest log directory: {}\n')
                    .format(e))

        return self._log_dir

    @log_dir.setter
    def log_dir(self, new_log_dir) -> None:
        """
        Set up launch logging directory.

        :param new_log_dir: used as base path for all log file collections.
        """
        if new_log_dir is not None:
            if any(self.file_handlers):
                import warnings
                warnings.warn((
                    'Loggers have been already configured to output to log files below {}. '
                    'Proceed at your own risk.'
                ).format(self._log_dir))
            if not os.path.isdir(new_log_dir):
                raise ValueError('{} is not a directory'.format(new_log_dir))
        self._log_dir = new_log_dir

    @property
    def log_handler_factory(self) -> FactoryCallable:
        """Get the log_handler_factory, generating it if necessary."""
        if self._log_handler_factory is None:
            if os.name != 'nt':
                self._log_handler_factory = \
                    handlers.WatchedFileHandler  # type: ignore[attr-defined]
            else:
                self._log_handler_factory = handlers.FileHandler  # type: ignore[attr-defined]
        return self._log_handler_factory

    @log_handler_factory.setter
    def log_handler_factory(self, new_log_handler_factory: FactoryCallable) -> None:
        """
        Set up log handler factory.

        :param new_log_handler_factory: a callable to build log file handler.
           It takes a path to the log file and it must return a `logging.Handler`
           variant with per logger formatting support.
           See `launch.logging.handlers` module for further reference and easy reuse
           of existing standard `logging.handlers` module handlers.
           Defaults to regular log file handlers for logging if no factory is given.
        """
        self._log_handler_factory = new_log_handler_factory

    def set_screen_format(self, screen_format: str, *,
                          screen_style: Optional[LogStyle] = None) -> None:
        """
        Set up screen formats.

        For the ``screen_format`` argument there are a few aliases:

          - 'default' to log verbosity level, logger name and logged message
          - 'default_with_timestamp' to add timestamps to the 'default' format

        :param screen_format: format specification used when logging to the screen,
            as expected by the `logging.Formatter` constructor.
            Alternatively, aliases for common formats are available, see above.
            This format can also be overridden by the environment variable
            'OVERRIDE_LAUNCH_SCREEN_FORMAT'.
        :param screen_style: the screen style used if no alias is used for
            screen_format.
            No style can be provided if a format alias is given.
        """
        # Check if the environment variable is set
        screen_format_env = os.environ.get('OVERRIDE_LAUNCH_SCREEN_FORMAT')
        # If the environment variable is set override the given format
        if screen_format_env not in [None, '']:
            # encoded escape characters correctly
            screen_format = screen_format_env.encode(  # type: ignore[union-attr]
                'latin1').decode('unicode_escape')
            # Set the style correspondingly
            screen_style = '{'
        if screen_format is not None:
            if screen_format == 'default':
                screen_format = _DEFAULT_FORMAT
                if screen_style is not None:
                    raise ValueError(
                        'Cannot set a custom format style for the "default" screen format.'
                    )
            if screen_format == 'default_with_timestamp':
                screen_format = _DEFAULT_FORMAT_WITH_TIMESTAMP
                if screen_style is not None:
                    raise ValueError(
                        'Cannot set a custom format style for the '
                        '"default_with_timestamp" screen format.'
                    )
            if screen_style is None:
                screen_style = '{'
            self.screen_formatter = logging.Formatter(
                screen_format, style=screen_style
            )
            if self.screen_handler is not None:
                self.screen_handler.setFormatter(self.screen_formatter)
        else:
            self.screen_formatter = None

    def get_screen_handler(self):
        """
        Get the one and only screen logging handler.

        See launch_config() documentation for screen logging configuration.
        """
        if self.screen_handler is None:
            stream = codecs.StreamWriter(sys.stdout, errors='replace')
            stream.encode = lambda msg, errors='replace': (
                msg.encode(locale.getpreferredencoding(False), errors).decode(
                    locale.getpreferredencoding(False), errors=errors),
                msg)
            self.screen_handler = handlers.StreamHandler(stream)
            self.screen_handler.setFormatter(self.screen_formatter)
        return self.screen_handler

    def set_log_format(self, log_format: str, *, log_style: Optional[LogStyle] = None,
                       strip_color: bool = False) -> None:
        """
        Set up launch log file format.

        :param log_format: the format used when logging to the main launch log file,
            as expected by the `logging.Formatter` constructor.
            Alternatively, the 'default' alias can be given to log verbosity level,
            logger name and logged message.
            This format can also be overridden by the environment variable
            'OVERRIDE_LAUNCH_LOG_FORMAT'.
        :param log_style: the log style used if no alias is given for log_format.
            No style can be provided if a format alias is given.
        :param strip_color: whether to remove color escape sequences from everything
            logged to files, including the output of processes started afterwards.
            This can also be overridden by setting the environment variable
            'OVERRIDE_LAUNCH_LOG_STRIP_COLOR' to '1' or '0'.
        """
        strip_color_env = os.environ.get('OVERRIDE_LAUNCH_LOG_STRIP_COLOR')
        if strip_color_env not in [None, '']:
            if strip_color_env not in ['0', '1']:
                raise ValueError(
                    "OVERRIDE_LAUNCH_LOG_STRIP_COLOR must be '0' or '1', "
                    f"got '{strip_color_env}'"
                )
            strip_color = strip_color_env == '1'
        self.file_formatter_class = _StripColorFormatter if strip_color else logging.Formatter
        # Check if the environment variable is set
        log_format_env = os.environ.get('OVERRIDE_LAUNCH_LOG_FORMAT')
        # If the environment variable is set override the given format
        if log_format_env not in [None, '']:
            # encoded escape characters correctly
            log_format = log_format_env.encode(  # type: ignore[union-attr]
                'latin1').decode('unicode_escape')
            # Set the style correspondingly
            log_style = '{'
        if log_format is not None:
            if log_format == 'default':
                log_format = _DEFAULT_FORMAT_WITH_TIMESTAMP
                if log_style is not None:
                    raise ValueError(
                        'Cannot set a custom format style for the "default" log format.'
                    )
            if log_style is None:
                log_style = '{'
            self.file_formatter = self.file_formatter_class(
                log_format, style=log_style
            )
            for handler in self.file_handlers.values():
                handler.setFormatter(self.file_formatter)
        else:
            self.file_formatter = None

    def get_log_file_path(self, file_name: str = 'launch.log') -> str:
        """
        Get the absolute path to the given log file.

        :param: file_name of the log file from which to get the absolute path.
        :return: the absolute path to the log file.
        """
        return os.path.join(self.log_dir, file_name)

    def get_log_file_handler(self, file_name: str = 'launch.log'):
        """
        Get the logging handler to a log file.

        See launch_config() documentation for application wide log file
        logging configuration.

        :param: file_name of the log file whose handler is to be retrieved.
        :return: the logging handler associated to the file (always the same
        once constructed).
        """
        if file_name not in self.file_handlers:
            file_path = self.get_log_file_path(file_name)
            factory = self.log_handler_factory
            file_handler = factory(file_path, encoding='utf-8')
            file_handler.setFormatter(self.file_formatter)
            self.file_handlers[file_name] = file_handler
        return self.file_handlers[file_name]


launch_config = LaunchConfig()


def log_launch_config(*, logger: logging.Logger = logging.root) -> None:
    """Log logging configuration details relevant for a user with the given logger."""
    if any(launch_config.file_handlers):
        logger.info('All log files can be found below {}'.format(launch_config.log_dir))
    logger.info('Default logging verbosity is set to {}'.format(logging.getLevelName(
        logging.root.getEffectiveLevel()
    )))


def get_logger(name: Optional[str] = None) -> logging.Logger:
    """Get named logger, configured to output to screen and launch main log file."""
    logger = logging.getLogger(name)
    screen_handler = launch_config.get_screen_handler()
    if screen_handler not in logger.handlers:
        logger.addHandler(screen_handler)
    launch_log_file_handler = launch_config.get_log_file_handler(launch_config.log_file_name)
    if launch_log_file_handler not in logger.handlers:
        logger.addHandler(launch_log_file_handler)
    return logger


def _normalize_output_configuration(config: Union[str, Dict[str, Any]]) -> Dict[str, Set[str]]:
    """
    Normalize output configuration to a dict representation.

    See `get_output_loggers()` documentation for further reference.
    """
    normalized_config: Dict[str, Set[str]] = {
        'both': set(), 'stdout': set(), 'stderr': set()
    }
    if isinstance(config, str):
        if config == 'screen':
            normalized_config.update({
                'both': {'screen'}
            })
        elif config == 'log':
            normalized_config.update({
                'both': {'log'},
                'stderr': {'screen'}
            })
        elif config == 'both':
            normalized_config.update({
                'both': {'log', 'screen'},
            })
        elif config == 'own_log':
            normalized_config.update({
                'both': {'own_log'},
                'stdout': {'own_log'},
                'stderr': {'own_log'}
            })
        elif config == 'full':
            normalized_config.update({
                'both': {'screen', 'log', 'own_log'},
                'stdout': {'own_log'},
                'stderr': {'own_log'}
            })
        else:
            raise ValueError((
                '{} is not a valid standard output config '
                'i.e. "screen", "log" or "both"'
            ).format(config))
    elif isinstance(config, dict):
        for source, destinations in config.items():
            if source not in ('stdout', 'stderr', 'both'):
                raise ValueError((
                    '{} is not a valid output source '
                    'i.e. "stdout", "stderr" or "both"'
                ).format(source))
            if isinstance(destinations, str):
                destinations = {destinations}
            for destination in destinations:
                if destination not in ('screen', 'log', 'own_log'):
                    raise ValueError((
                        '{} is not a valid output destination '
                        'i.e. "screen", "log" or "own_log"'
                    ).format(destination))
            normalized_config[source] = set(destinations)
    else:
        raise ValueError(
            '{} is not a valid output configuration'.format(config)
        )
    return normalized_config


def get_output_loggers(process_name: str, output_config: Union[str, Dict[str, Any]],
                       main_log_file_name='launch.log') -> Tuple[logging.Logger, logging.Logger]:
    """
    Get the stdout and stderr output loggers for the given process name.

    The output_config may be a dictionary with one or more of the optional keys
    'stdout', 'stderr', or 'both' (stdout and stderr combined) which represent
    the various process output sources, and values for those keys to assign one
    or more logging destinations to the source.
    The logging destination values may be:

      - 'screen': log it to the screen,
      - 'log': log it to launch log file, or
      - 'own_log': log it to a separate log file.

    When logging the stdout and stderr separately, the log file names follow
    the ``<process_name>-<source>.log`` pattern where ``<source>`` is either
    'stdout' or 'stderr'
    When the 'both' logging destination is used the log file name follows the
    ``<process_name>.log`` pattern.

    The "launch log file" is a log file which is create for each run of
    the launch.LaunchService, and at least captures the log output from launch
    itself, but may also include output from subprocess's if configured so.

    Alternatively, the output_config parameter may be a string which represents
    one of a couple available aliases for common logging configurations.
    The available aliases are:

      - 'screen': stdout and stderr are logged to the screen,
      - 'log': stdout and stderr are logged to launch log file and stderr to
            the screen,
      - 'both': both stdout and stderr are logged to the screen and to launch
            main log file,
      - 'own_log' for stdout, stderr and their combination to be logged to
            their own log files, and
      - 'full' to have stdout and stderr sent to the screen, to the main launch
            log file, and their own separate and combined log files.

    :param process_name: the process-like action whose outputs want to be logged.
    :param output_config: configuration for the output loggers,
        see above for details.
    :param main_log_file_name: the name of the main log file to be used.
        Defaults to 'launch.log'.
    :returns: a tuple with the stdout and stderr output loggers.
    """
    output_config = _normalize_output_configuration(output_config)
    own_log_formatter = launch_config.file_formatter_class('{message}', style='{')
    for source in ('stdout', 'stderr'):
        logger = logging.getLogger('{}-{}'.format(process_name, source))
        # If a 'screen' output is configured for this source or for
        # 'both' sources, this logger should output to screen.
        if 'screen' in (output_config['both'] | output_config[source]):
            screen_handler = launch_config.get_screen_handler()
            # Add screen handler if necessary.
            if screen_handler not in logger.handlers:
                screen_handler.setFormatterFor(logger, _MESSAGE_ONLY_FORMATTER)
                logger.addHandler(screen_handler)

        # If a 'log' output is configured for this source or for
        # 'both' sources, this logger should output to launch main log file.
        if 'log' in (output_config['both'] | output_config[source]):
            launch_log_file_handler = launch_config.get_log_file_handler(main_log_file_name)
            # Add launch main log file handler if necessary.
            if launch_log_file_handler not in logger.handlers:
                launch_log_file_handler.setFormatterFor(
                    logger,
                    launch_config.file_formatter_class('{created:.7f} {message}', style='{')
                )
                logger.addHandler(launch_log_file_handler)

        # If an 'own_log' output is configured for this source, this logger
        # should output to its own log file.
        if 'own_log' in output_config[source]:
            own_log_file_handler = launch_config.get_log_file_handler(
                '{}-{}.log'.format(process_name, source)
            )
            own_log_file_handler.setFormatter(own_log_formatter)
            # Add own log file handler if necessary.
            if own_log_file_handler not in logger.handlers:
                logger.addHandler(own_log_file_handler)
        # If an 'own_log' output is configured for 'both' sources,
        # this logger should output to a combined log file.
        if 'own_log' in output_config['both']:
            combined_log_file_handler = launch_config.get_log_file_handler(process_name + '.log')
            combined_log_file_handler.setFormatter(own_log_formatter)
            # Add combined log file handler if necessary.
            if combined_log_file_handler not in logger.handlers:
                logger.addHandler(combined_log_file_handler)
    # Retrieve both loggers.
    return (
        logging.getLogger(process_name + '-stdout'),
        logging.getLogger(process_name + '-stderr')
    )


# Mypy does not support dynamic base classes, so workaround by typing the base
# class as Any
_Base: Any = logging.getLoggerClass()


# Track all loggers to support module resets
class LaunchLogger(_Base):
    all_loggers: List[logging.Logger] = []

    def __new__(cls, *args, **kwargs):
        instance = super(LaunchLogger, cls).__new__(cls)
        LaunchLogger.all_loggers.append(instance)
        return instance

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.propagate = False


def reset() -> None:
    """Reset logging."""
    # Reset existing logging infrastructure
    for logger in LaunchLogger.all_loggers:
        logger.setLevel(logging.NOTSET)
        del logger.handlers[:]
    launch_config.reset()
    logging.setLoggerClass(LaunchLogger)


# Initial module reset
reset()
