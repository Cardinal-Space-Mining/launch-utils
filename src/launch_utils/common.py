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
import re
import copy
import json
from collections import deque

# ament_index_python and netifaces are imported where they're used, so the
# config loader (try_load_json, resolve_json_imports) works without ROS sourced.


def does_package_exist(pkg):
    '''
    Test if a package can be found using `get_package_share_directory()`
    '''
    from ament_index_python.packages import get_package_share_directory
    try:
        get_package_share_directory(pkg)
        return True
    except:
        return False

def ros_distro_at_least(distro: str) -> bool:
    '''
    Returns true if the active ROS 2 distro (`ROS_DISTRO` env var) is the given
    distro or newer. Distros are released alphabetically; `rolling` is always newest.
    '''
    current = os.environ.get('ROS_DISTRO', '').lower()
    if not current:
        return False
    if current == 'rolling':
        return True
    return current >= distro.lower()

def try_load_json(json_path, default_json_path=''):
    '''
    Attempt to load a json if the path is valid, otherwise fallback to the default.
    If both are invalid, or if parsing fails, a `RuntimeError` is thrown.
    '''
    if not json_path or not os.path.exists(json_path):
        if not default_json_path or not os.path.exists(default_json_path):
            raise RuntimeError('No JSON file provided.')
        json_path = default_json_path
    try:
        with open(json_path, 'r') as f:
            json_data = f.read()
    except Exception as e:
        raise RuntimeError(
            f"JSON file '{json_path}' does not exist or could not be read : {e}")
    try:
        return json.loads(json_data), json_path
    except Exception as e:
        raise RuntimeError(
            f"Failed to load json data from file '{json_path}' : {e}")

def dict_deep_merge_into(primary: dict, secondary: dict):
    for k, v in secondary.items():
        if k not in primary:
            primary[k] = v
        elif isinstance(primary[k], dict) and isinstance(v, dict):
            dict_deep_merge_into(primary[k], v)

def resolve_json_imports(json_data, json_path=None):
    '''
    Load the files listed under the 'pragma:import' key (and theirs, in turn)
    and merge their data into the given dict, which isn't modified.

    A relative import is found next to the file that lists it, or else
    relative to the current directory. `json_path` is the file `json_data`
    came from; without one (data given directly), the current directory.

    Files are merged in a fixed order, breadth first: the given data, then its
    imports in the order listed, then their imports. On a conflict the value
    merged first wins, so a file's values beat those of the files it imports.
    Each file is merged once, so cyclic imports are harmless.
    '''
    IMPORT_TAG = 'pragma:import'
    if json_path:
        real_json_path = os.path.realpath(json_path)
        base_path = os.path.dirname(real_json_path)
        finished = {real_json_path}
    else:
        base_path = os.getcwd()
        finished = set()
    result = copy.deepcopy(json_data)
    queue = deque((dep, base_path) for dep in result.pop(IMPORT_TAG, []))
    while queue:
        dep, importer_path = queue.popleft()
        target = find_json_import(dep, importer_path)
        if target in finished:
            continue
        block, _ = try_load_json(target)
        finished.add(target)
        target_base_path = os.path.dirname(target)
        queue.extend(
            (nested, target_base_path) for nested in block.pop(IMPORT_TAG, []))
        dict_deep_merge_into(result, block)

    return result

def find_json_import(dep, importer_path):
    '''
    The real path of an import: next to the importing file, else relative to
    the current directory (or absolute). Raises a `RuntimeError` if neither
    exists.
    '''
    for candidate in (os.path.join(importer_path, dep), dep):
        if os.path.exists(candidate):
            return os.path.realpath(candidate)
    raise RuntimeError(
        f"Import '{dep}' could not be found (looked in '{importer_path}' "
        f"and '{os.getcwd()}')!")

def parse_json_data_arg(json_data):
    '''
    The `json_data` launch argument as a dict: launch arguments arrive as
    strings, so a string is parsed as JSON. Raises a `RuntimeError` if it
    isn't valid JSON or isn't a JSON object.
    '''
    if isinstance(json_data, str):
        try:
            json_data = json.loads(json_data)
        except Exception as e:
            raise RuntimeError(f"Failed to parse the 'json_data' argument : {e}")
    if not isinstance(json_data, dict):
        raise RuntimeError("The 'json_data' argument must be a JSON object.")
    return json_data

def try_load_json_from_args(launch_args, default_json_path=''):
    '''
    Search for `json_data` arg (a JSON object, given as a string on the CLI),
    followed by `json_path` arg via CLI args, then finally use a default path
    parameter. Raises a `RuntimeError` if none of these options are valid.
    Imports in `json_data` are found relative to the current directory.
    '''
    json_data = launch_args.get('json_data', None)
    if json_data:
        json_data = parse_json_data_arg(json_data)
        json_path = None
    else:
        json_path = launch_args.get('json_path', default_json_path)
        json_data, json_path = try_load_json(json_path, default_json_path)
    json_data = resolve_json_imports(json_data, json_path)
    return json_data if json_data else {}

def flatten_dict(d, parent_key='', sep='.'):
    '''
    Flatten a nested parameter dict into a dict with single depth, appending
    namespaces using the '.' syntax. This allows for direct insertion into the
    `Node` class's parameters argument.
    '''
    items = {}
    for k, v in d.items():
        new_key = f"{parent_key}{sep}{k}" if parent_key else k
        if isinstance(v, dict):
            items.update(flatten_dict(v, new_key, sep=sep))
        else:
            items[new_key] = v
    return items

def parse_launch_args(arg_list):
    """
    Parse a list of arguments in the format 'key:=value' into a dictionary.

    Args:
        arg_list (list of str): Arguments like ['key:=value', 'key2:=value2']

    Returns:
        dict: Parsed key:value pairs
    """
    parsed_dict = {}
    for arg in arg_list:
        if ":=" in arg:
            # Split only on the first occurrence
            key, value = arg.split(":=", 1)
            parsed_dict[key.strip()] = value.strip()
    return parsed_dict



def get_local_ips():
    import netifaces
    ips = []
    for iface in netifaces.interfaces():
        addrs = netifaces.ifaddresses(iface)
        if netifaces.AF_INET in addrs:
            for addr in addrs[netifaces.AF_INET]:
                ips.append(addr['addr'])
    return ips

def get_matched_local_ip(local_ips, remote_ip):
    subnet = '.'.join(remote_ip.split('.')[:3])
    for local_ip in local_ips:
        if local_ip.startswith(subnet):
            return local_ip
    return local_ips[0]

def get_local_iface_ips():
    import netifaces
    iface_ips = []
    for iface in netifaces.interfaces():
        addrs = netifaces.ifaddresses(iface)
        if netifaces.AF_INET in addrs:
            for addr in addrs[netifaces.AF_INET]:
                ip = addr['addr']
                if ip:
                    iface_ips.append((iface, ip))
    return iface_ips

def get_matched_local_iface(local_iface_ips, remote_ip):
    subnet = '.'.join(remote_ip.split('.')[:3])
    for local_iface_ip in local_iface_ips:
        if local_iface_ip[1].startswith(subnet):
            return local_iface_ip[0]
    return None

def get_mac_from_arp(ip):
    try:
        output = os.popen(f'arp -n {ip}').read().rstrip()
        for line in output.splitlines():
            if ip in line:
                parts = line.split()
                for part in parts:
                    if ':' in part and len(part.split(':')) == 6:
                        return part
    except Exception:
        pass
    return None

def get_bag_topic_types(bag: str):
    # "Parse lines like: '/topic_name [msg_type]'"
    topic_pattern = re.compile(r'Topic:\s+(\S+)\s+\|\s+Type:\s+(\S+)')
    output = os.popen(f'ros2 bag info {bag}').read().rstrip()

    type_topics = {}
    for line in output.splitlines():
        match = topic_pattern.search(line)
        if match:
            topic, msg_type = match.groups()
            if msg_type not in type_topics:
                type_topics[msg_type] = []
            type_topics[msg_type].append(topic)

    return type_topics
