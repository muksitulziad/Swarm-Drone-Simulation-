#!/usr/bin/env python3
"""Generate an offline-complete Harmonic world from pinned upstream resources.

No pip dependencies. Git/network needed only when source checkouts are absent.
Output is disposable; original checkouts are never modified.
"""
import argparse
import copy
import json
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

PLUGIN_REF = 'f116b03552d05c8d0b0bed5ed67033a1183121d1'
HUMANS_REF = '8163eb4b5e7e21985c6591d1c0bfb56468c0093f'
ARDUPILOT_REF = '2a3dc4b7bf2507120f7378a7b2fde73185e0c325'


def checkout(path, url, revision, sparse=None):
    path = Path(path).expanduser().resolve()
    if not path.exists():
        path.mkdir(parents=True)
        subprocess.run(['git', 'init', str(path)], check=True)
        subprocess.run(['git', '-C', str(path), 'remote', 'add', 'origin', url], check=True)
        fetch = ['git', '-C', str(path), 'fetch', '--depth', '1']
        if sparse:
            subprocess.run(['git', '-C', str(path), 'sparse-checkout', 'set', sparse], check=True)
            subprocess.run(['git', '-C', str(path), 'config', 'remote.origin.promisor', 'true'], check=True)
            subprocess.run(['git', '-C', str(path), 'config', 'remote.origin.partialclonefilter', 'blob:none'], check=True)
            fetch.append('--filter=blob:none')
        subprocess.run(fetch + ['origin', revision], check=True)
        subprocess.run(['git', '-C', str(path), 'checkout', '--detach', 'FETCH_HEAD'], check=True)
    actual = subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip()
    if actual != revision:
        raise ValueError(f'{path}: expected {revision}, found {actual}; refusing to alter existing checkout')
    if subprocess.check_output(['git', '-C', str(path), 'status', '--porcelain'], text=True).strip():
        raise ValueError(f'{path}: source checkout has local modifications')
    return path


def element(parent, tag, text=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if text is not None:
        child.text = str(text)
    return child


def write_xml(root, path):
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def generate(output, upstream, humans, camera_rate=10):
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    models = output / 'models'
    models.mkdir(exist_ok=True)
    for source in [upstream / 'models/iris_with_standoffs', humans / 'person_standing']:
        shutil.copytree(source, models / source.name, dirs_exist_ok=True)
    human_xml = ET.parse(models / 'person_standing/model.sdf').getroot()
    element(human_xml.find('model'), 'static', 'true')
    write_xml(human_xml, models / 'person_standing/model.sdf')
    for i, port in [(1, 9002), (2, 9012)]:
        dest = models / f'drone_{i}'
        dest.mkdir(exist_ok=True)
        root = ET.parse(upstream / 'models/iris_with_ardupilot/model.sdf').getroot()
        model = root.find('model')
        model.set('name', f'drone_{i}')
        # Inline the nested model, retaining its scope and ALL original physics.
        # This permits independent camera topics without changing shared source.
        model.remove(model.find('include'))
        body = copy.deepcopy(ET.parse(upstream / 'models/iris_with_standoffs/model.sdf').getroot().find('model'))
        model.insert(0, body)
        plugin = model.find("plugin[@name='ArduPilotPlugin']")
        plugin.find('fdm_port_in').text = str(port)
        sensor = element(body.find("link[@name='base_link']"), 'sensor', name='search_camera', type='camera')
        element(sensor, 'pose', '0.18 0 -0.04 0 0.6 0')
        element(sensor, 'always_on', 'true')
        element(sensor, 'update_rate', str(camera_rate))
        element(sensor, 'topic', f'/drone_{i}/camera/image_raw')
        element(sensor, 'gz_frame_id', f'drone_{i}/camera_link')
        camera = element(sensor, 'camera')
        element(camera, 'horizontal_fov', '1.3962634015954636')
        image = element(camera, 'image')
        element(image, 'width', '640')
        element(image, 'height', '480')
        element(image, 'format', 'R8G8B8')
        clip = element(camera, 'clip')
        element(clip, 'near', '0.05')
        element(clip, 'far', '60')
        write_xml(root, dest / 'model.sdf')
        config = ET.fromstring(f'<model><name>drone_{i}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><description>Official Iris with isolated JSON port and search camera</description></model>')
        write_xml(config, dest / 'model.config')
    root = ET.fromstring('''<sdf version="1.9"><world name="two_drone_search">
      <physics name="1ms" type="ignore"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
      <gravity>0 0 -9.80665</gravity>
      <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.6 0.8 1 1</background><sky/></scene>
      <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><latitude_deg>-35.363262</latitude_deg><longitude_deg>149.165237</longitude_deg><elevation>584</elevation><heading_deg>0</heading_deg></spherical_coordinates>
      <light name="sun" type="directional"><pose>10 10 20 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -1</direction><cast_shadows>true</cast_shadows></light>
      <model name="ground"><static>true</static><pose>10 10 -0.05 0 0 0</pose><link name="ground_link"><collision name="collision"><geometry><box><size>20 20 0.1</size></box></geometry></collision><visual name="grass"><geometry><box><size>20 20 0.1</size></box></geometry><material><ambient>0.35 0.45 0.23 1</ambient><diffuse>0.35 0.45 0.23 1</diffuse></material></visual></link></model>
      <model name="base_station"><static>true</static><pose>10 0.6 0 0 0 0</pose><link name="mast"><visual name="mast"><pose>0 0 0.75 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>1.5</length></cylinder></geometry><material><diffuse>0.1 0.2 0.9 1</diffuse></material></visual><visual name="console"><pose>0 0 0.25 0 0 0</pose><geometry><box><size>0.7 0.5 0.5</size></box></geometry><material><diffuse>0.15 0.15 0.2 1</diffuse></material></visual></link></model>
    </world></sdf>''')
    world = root.find('world')
    for lib, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'), ('scene-broadcaster', 'SceneBroadcaster'), ('imu', 'Imu'), ('sensors', 'Sensors')]:
        plugin = element(world, 'plugin', filename=f'gz-sim-{lib}-system', name=f'gz::sim::systems::{name}')
        if name == 'Sensors':
            element(plugin, 'render_engine', 'ogre2')
    for i, x in [(1, 2), (2, 12)]:
        include = element(world, 'include')
        element(include, 'uri', f'model://drone_{i}')
        element(include, 'name', f'drone_{i}')
        element(include, 'pose', f'{x} 2 0.2 0 0 1.5707963267948966')
    for i, (x, y) in enumerate([(5, 9), (15, 14)], 1):
        include = element(world, 'include')
        element(include, 'uri', 'model://person_standing')
        element(include, 'name', f'human_{i}')
        element(include, 'pose', f'{x} {y} 0 0 0 0')
    write_xml(root, output / 'search.sdf')
    for name, source in [('ARDUPILOT_GAZEBO', upstream), ('GAZEBO_MODELS', humans)]:
        license_path = next((p for p in [source / 'LICENSE', source / 'LICENSE.md', source / 'COPYING'] if p.exists()), None)
        if license_path:
            shutil.copy2(license_path, output / f'{name}_LICENSE')
    (output / 'sources.json').write_text(json.dumps({'ardupilot_gazebo': PLUGIN_REF, 'gazebo_models': HUMANS_REF, 'ardupilot': ARDUPILOT_REF}, indent=2) + '\n')
    return output / 'search.sdf'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('run'))
    parser.add_argument('--camera-rate', type=int, choices=(5, 10), default=10)
    cache = Path.home() / '.cache/two_drone_search/sources'
    parser.add_argument('--upstream', type=Path, default=cache / 'ardupilot_gazebo')
    parser.add_argument('--humans', type=Path, default=cache / 'gazebo_models')
    args = parser.parse_args()
    upstream = checkout(args.upstream, 'https://github.com/ArduPilot/ardupilot_gazebo.git', PLUGIN_REF)
    humans = checkout(args.humans, 'https://github.com/osrf/gazebo_models.git', HUMANS_REF, 'person_standing')
    print(generate(args.output, upstream, humans, args.camera_rate))


if __name__ == '__main__':
    main()
