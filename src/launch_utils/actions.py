'''
/*******************************************************************************
*   Copyright (C) 2025-2026 Cardinal Space Mining Club                         *
*                                                                              *
*                                 ;xxxxxxx:                                    *
*                                ;$$$$$$$$$       ...::..                      *
*                                $$$$$$$$$$x   .:::::::::::..                  *
*                             x$$$$$$$$$$$$$$::::::::::::::::.                 *
*                         :$$$$$&X;      .xX:::::::::::::.::...                *
*                 .$$Xx++$$$$+  :::.     :;:   .::::::.  ....  :               *
*                :$$$$$$$$$  ;:      ;xXXXXXXXx  .::.  .::::. .:.              *
*               :$$$$$$$$: ;      ;xXXXXXXXXXXXXx: ..::::::  .::.              *
*              ;$$$$$$$$ ::   :;XXXXXXXXXXXXXXXXXX+ .::::.  .:::               *
*               X$$$$$X : +XXXXXXXXXXXXXXXXXXXXXXXX; .::  .::::.               *
*                .$$$$ :xXXXXXXXXXXXXXXXXXXXXXXXXXXX.   .:::::.                *
*                 X$$X XXXXXXXXXXXXXXXXXXXXXXXXXXXXx:  .::::.                  *
*                 $$$:.XXXXXXXXXXXXXXXXXXXXXXXXXXX  ;; ..:.                    *
*                 $$& :XXXXXXXXXXXXXXXXXXXXXXXX;  +XX; X$$;                    *
*                 $$$: XXXXXXXXXXXXXXXXXXXXXX; :XXXXX; X$$;                    *
*                 X$$X XXXXXXXXXXXXXXXXXXX; .+XXXXXXX; $$$                     *
*                 $$$$ ;XXXXXXXXXXXXXXX+  +XXXXXXXXx+ X$$$+                    *
*               x$$$$$X ;XXXXXXXXXXX+ :xXXXXXXXX+   .;$$$$$$                   *
*              +$$$$$$$$ ;XXXXXXx;;+XXXXXXXXX+    : +$$$$$$$$                  *
*               +$$$$$$$$: xXXXXXXXXXXXXXX+      ; X$$$$$$$$                   *
*                :$$$$$$$$$. +XXXXXXXXX;      ;: x$$$$$$$$$                    *
*                ;x$$$$XX$$$$+ .;+X+      :;: :$$$$$xX$$$X                     *
*               ;;;;;;;;;;X$$$$$$$+      :X$$$$$$&.                            *
*               ;;;;;;;:;;;;;x$$$$$$$$$$$$$$$$x.                               *
*               :;;;;;;;;;;;;.  :$$$$$$$$$$X                                   *
*                .;;;;;;;;:;;    +$$$$$$$$$                                    *
*                  .;;;;;;.       X$$$$$$$:                                    *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*                                                                              *
*******************************************************************************/
'''

import os
import sys
from datetime import datetime

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

from launch.actions import ExecuteProcess
from launch_ros.actions import Node

sys.path.append(os.path.join(
    get_package_share_directory('launch_utils'), 'src'))
from launch_utils.common import flatten_dict, ros_distro_at_least
from launch_utils.tf_converter import json_to_urdf


class NodeAction:
    '''
    Reads a launch config action block as a ros node configuration, and
    provides helper functions for extracting options/formatting a launchable
    object.
    '''
    NODE_OPTIONS_TAG = 'pragma:node_options'
    PRAGMA_PREFIX = 'pragma:'

    @staticmethod
    def remove_node_options(config: dict):
        if NodeAction.NODE_OPTIONS_TAG in config:
            del config[NodeAction.NODE_OPTIONS_TAG]

    @staticmethod
    def remove_pragmas(config: dict):
        '''
        Remove every `pragma:*` key (e.g. a preset's description), at any
        depth: they're for the config tools, not ROS parameters.
        '''
        for key in [k for k in config if k.startswith(NodeAction.PRAGMA_PREFIX)]:
            del config[key]
        for value in config.values():
            if isinstance(value, dict):
                NodeAction.remove_pragmas(value)

    def __init__(self, config: dict):
        if NodeAction.NODE_OPTIONS_TAG in config:
            self._options = config.pop(NodeAction.NODE_OPTIONS_TAG)
        else:
            self._options = {}
        if 'remappings' in self._options:
            self._remappings = self._options.pop('remappings')
        else:
            self._remappings = {}
        NodeAction.remove_pragmas(config)
        self._config = config

    @property
    def options(self):
        return self._options

    @property
    def remappings(self):
        return self._remappings

    @property
    def config(self):
        return self._config

    def get_option(self, key, default=None):
        return (self.options[key]
                if key in self.options and self.options[key]
                else default)

    def get_flattened_params(self) -> dict:
        return flatten_dict(self.config)

    def format_node(self, package: str, executable: str, **kwargs) -> Node:
        '''
        Create a launchable `Node` from the provided config block and passed parameters.
        Note that any provided `kwargs` may be overridden by the internal options if
        there are conflicting keys.
        '''

        remaps = list(self.remappings.items())
        if 'remappings' in kwargs:
            remaps.extend(kwargs.pop('remappings'))
        params = [self.get_flattened_params()]
        if 'parameters' in kwargs:
            params.extend(kwargs.pop('parameters'))

        return Node(
            package=package,
            executable=executable,
            remappings=remaps,
            parameters=params,
            **{**kwargs, **self.options}
        )




def get_fg_bridge_action(config):
    return NodeAction(config).format_node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        output='screen'
    )

def get_direct_fg_gui_action(connection):
    return ExecuteProcess(
        cmd=[
            'foxglove-studio',
            '--url',
            f'"foxglove://open?ds=foxglove-websocket&ds.url=ws://{connection}/"'
        ],
        output='screen'
    )
def get_xdg_fg_gui_action(connection):
    return ExecuteProcess(
        cmd=[
            'xdg-open',
            f'foxglove://open?ds=foxglove-websocket&ds.url=ws://{connection}/'
        ],
        output='screen'
    )
def get_fg_gui_action(config):
    connection = config.get('connection', 'localhost:8765')
    if config.get('use_xdg', False):
        return get_xdg_fg_gui_action(connection)
    else:
        return get_direct_fg_gui_action(connection)

def get_joy_node_action(config):
    return NodeAction(config).format_node(
        package='joy',
        executable='joy_node',
        output='screen'
    )

def get_profiling_manager_action(config):
    # csm_metrics is an optional dependency: skip the profiler if it isn't installed
    try:
        get_package_share_directory('csm_metrics')
    except PackageNotFoundError:
        print("Package 'csm_metrics' not found, skipping the 'profiling_manager' action.")
        return None
    return NodeAction(config).format_node(
        package='csm_metrics',
        executable='profiling_manager.py',
        exec_name='profiling_manager',
        output='screen'
    )

def get_robot_state_pub_action(config):
    if 'robot_description' in config:
        # replace json description with urdf string --> already formatted for passing to params
        config['robot_description'] = json_to_urdf(config['robot_description'])
    else:
        config['robot_description'] = {}
    return NodeAction(config).format_node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen'
    )

# ----

def get_bag_play_action(
        bag: str,
        topics: list = [],
        paused: bool = True,
        start_time: float = None,
        loop: bool = False,
        remappings: dict = {}):
    cmd_args = ['ros2', 'bag', 'play', '--clock', '10', '--disable-keyboard-controls', bag]
    if ros_distro_at_least('lyrical'):
        cmd_args.extend(['--progress-bar-update-rate', '0'])
    if topics:
        cmd_args.append('--topics')
        cmd_args.extend(topics)
    if paused:
        cmd_args.append('--start-paused')
    if start_time is not None:
        cmd_args.append('--start-offset')
        cmd_args.append(str(start_time))
    if loop:
        cmd_args.append('--loop')
    if remappings:
        cmd_args.append('--remap')
        for in_, out_ in remappings.items():
            cmd_args.append(f'{in_}:={out_}')

    return ExecuteProcess(
        cmd=cmd_args,
        output='screen'
    )
def get_bag_play_action_from_config(bag, config):
    return get_bag_play_action(
        bag,
        config.get('topics', []),
        config.get('start_paused', True),
        config.get('start_time', None),
        config.get('loop', False),
        config.get('remappings', {})
    )

def get_bag_record_action(
        topics: list,
        file_prefix='bag_recordings/bag',
        services=False,
        mcap=True):
    cmd_args = [
        'ros2', 'bag', 'record',
        '-o', f'{file_prefix}_{datetime.now().strftime("%Y_%m_%d-%H_%M_%S")}']
    if mcap:
        cmd_args.append('-s')
        cmd_args.append('mcap')
    if topics:
        if ros_distro_at_least('lyrical'):
            cmd_args.append('--topics')
        cmd_args.extend(topics)
    else:
        cmd_args.append('--all')
    if services:
        cmd_args.append('--all-services')
    return ExecuteProcess(
        cmd=cmd_args,
        output='screen'
    )
def get_bag_record_action_from_config(config):
    return get_bag_record_action(
        config.get('topics', None),
        config.get('output_prefix', 'bag_recordings/bag'),
        config.get('services', False),
        config.get('mcap', True)
    )

def get_bag_rerecord_action(
        src_bag: str,
        exclude_topics: list = [],
        mcap=True,
        bag_name=''):
    cmd_args = [
        'ros2', 'bag', 'record', '--all', '--use-sim-time',
        '-o', (bag_name if bag_name else
               f'{src_bag.rstrip("/")}-rerecord_{datetime.now().strftime("%Y_%m_%d-%H_%M_%S")}')]
    if mcap:
        cmd_args.append('-s')
        cmd_args.append('mcap')
    if exclude_topics:
        cmd_args.append('--exclude')
        cmd_args.append('|'.join(exclude_topics))
    return ExecuteProcess(
        cmd=cmd_args,
        output='screen'
    )
def get_bag_rerecord_action_from_config(bag, config):
    return get_bag_rerecord_action(
        bag,
        config.get('exclude_topics', None),
        config.get('mcap', True),
        config.get('output_bag_name', '')
    )


# ---

def get_util_actions(config, launch_args={}):
    '''
    Handles starting the following utilities using preset action names and launch args:
    - Foxglove bridge node - requires `foxglove_bridge` config block
    - Foxglove gui - requires `foxglove_gui` config block
    - Ros2 joy node - requires `joy_node` config block
    - CSM profiling manager - requires `profiling_manager` config block and the
      (optional) `csm_metrics` package; skipped with a warning if it isn't installed
    - Robot state publisher - requires `robot_tf` config block
    - Ros2 bag player - requires `bag` launch arg and uses `bag_play` config block if present
    - Ros2 bag record - requires `bag_record` config block
    - Bag rerecorder - requres `bag` launch arg and `bag_rerecord` config block

    Returns list of launchable items, which can be directly passed to `LaunchDescription`.
    '''
    a = []
    if 'foxglove_bridge' in config:
        a.append(get_fg_bridge_action(config['foxglove_bridge']))
    if 'foxglove_gui' in config:
        a.append(get_fg_gui_action(config['foxglove_gui']))
    if 'joy_node' in config:
        a.append(get_joy_node_action(config['joy_node']))
    if 'profiling_manager' in config:
        profiling_action = get_profiling_manager_action(config['profiling_manager'])
        if profiling_action is not None:
            a.append(profiling_action)
    if 'robot_tf' in config:
        a.append(get_robot_state_pub_action(config['robot_tf']))
    if 'bag' in launch_args:
        a.append(
            get_bag_play_action_from_config(
                launch_args['bag'],
                config.get('bag_play', {})
            )
        )
        if 'bag_rerecord' in config:
            a.append(
                get_bag_rerecord_action_from_config(
                    launch_args['bag'],
                    config['bag_rerecord']
                )
            )
    if 'bag_record' in config:
        a.append(get_bag_record_action_from_config(config['bag_record']))
    return a

def extract_util_configs(config):
    '''
    Removes the following preset action blocks from the config and returns them as a separate dict:
    - `foxglove_bridge`
    - `foxglove_gui`
    - `joy_node`
    - `profiling_manager`
    - `robot_tf`
    - `bag_play`
    - `bag_record`
    - `bag_rerecord`
    '''
    v = {tag: config[tag] for tag in config if tag in
         ['foxglove_bridge',
          'foxglove_gui',
          'joy_node',
          'profiling_manager',
          'robot_tf',
          'bag_play',
          'bag_record',
          'bag_rerecord']
         }
    for key in v:
        del config[key]
    return v
