"""Resource-backed generator contract tests; no Gazebo required."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(os.environ.get('ARDUPILOT_GAZEBO_SOURCE') and os.environ.get('GAZEBO_MODELS_SOURCE'),
                     'resource integration: set ARDUPILOT_GAZEBO_SOURCE and GAZEBO_MODELS_SOURCE to pinned clones')
class WorldContract(unittest.TestCase):
    def test_generates_isolated_physical_iris_and_textured_people(self):
        with tempfile.TemporaryDirectory() as temp:
            command = [sys.executable, str(ROOT / 'sim/generate_world.py'), '--output', temp]
            if os.environ.get('ARDUPILOT_GAZEBO_SOURCE'):
                command += ['--upstream', os.environ['ARDUPILOT_GAZEBO_SOURCE']]
            if os.environ.get('GAZEBO_MODELS_SOURCE'):
                command += ['--humans', os.environ['GAZEBO_MODELS_SOURCE']]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            run = Path(temp)
            world = ET.parse(run / 'search.sdf').getroot().find('world')
            self.assertEqual(world.attrib['name'], 'two_drone_search')
            self.assertIsNotNone(world.find("plugin[@name='gz::sim::systems::Imu']"))
            self.assertEqual(world.findtext("model[@name='ground']/pose"), '10 10 -0.05 0 0 0')
            for i, x, port in [(1, 2, 9002), (2, 12, 9012)]:
                model = ET.parse(run / f'models/drone_{i}/model.sdf').getroot().find('model')
                self.assertEqual(model.attrib['name'], f'drone_{i}')
                plugin = model.find("plugin[@name='ArduPilotPlugin']")
                self.assertEqual(plugin.findtext('fdm_port_in'), str(port))
                self.assertEqual(plugin.findtext('imuName'), 'iris_with_standoffs::imu_link::imu_sensor')
                self.assertEqual(len(plugin.findall('control')), 4)
                self.assertEqual(len(model.findall("plugin[@name='gz::sim::systems::LiftDrag']")), 8)
                body = model.find("model[@name='iris_with_standoffs']")
                self.assertIsNotNone(body.find("link[@name='imu_link']/sensor[@type='imu']"))
                sensor = body.find("link[@name='base_link']/sensor[@type='camera']")
                self.assertEqual(sensor.findtext('topic'), f'/drone_{i}/camera/image_raw')
                self.assertEqual(sensor.findtext('camera/image/width'), '640')
                self.assertGreater(float(sensor.findtext('pose').split()[4]), 0)
                include = world.find(f"include[name='drone_{i}']")
                self.assertEqual(float(include.findtext('pose').split()[0]), x)
            people = [n for n in world.findall('include') if n.findtext('uri') == 'model://person_standing']
            self.assertEqual(len(people), 2)
            human = ET.parse(run / 'models/person_standing/model.sdf')
            self.assertTrue(human.find('.//visual/geometry/mesh/uri').text.endswith('standing.dae'))
            self.assertTrue((run / 'models/person_standing/materials/textures/tshirt02_texture.png').is_file())
            for model in run.glob('models/*/model.sdf'):
                for uri in ET.parse(model).findall('.//uri'):
                    if uri.text.startswith('model://'):
                        self.assertTrue((run / 'models' / uri.text.removeprefix('model://')).exists(), uri.text)


if __name__ == '__main__':
    unittest.main()
