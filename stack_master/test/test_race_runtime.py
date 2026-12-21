from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def test_race_has_one_mpc_controller_and_safety_defaults():
    root = ET.parse(ROOT / 'launch/race.launch.xml').getroot()
    controllers = [node for node in root.findall('.//node')
                   if node.get('pkg') == 'controller']
    assert len(controllers) == 1
    parameter_files = [item.get('from') for item in controllers[0].findall('param')]
    assert any(path and path.endswith('/config/mpc.yaml') for path in parameter_files)
    args = {item.get('name'): item.get('default') for item in root.findall('arg')}
    assert args['safety_mode'] == 'true'
    assert args['launch_joy'] == 'true'


def test_no_pure_pursuit_runtime_selector():
    text = (ROOT / 'launch/race.launch.xml').read_text()
    assert 'lateral_controller' not in text
    assert 'controller:=pp' not in text
