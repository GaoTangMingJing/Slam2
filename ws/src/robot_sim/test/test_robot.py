"""Small offline smoke checks for the active robot and default world."""
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import xacro


ROOT = Path(__file__).resolve().parents[1]


def test_robot_description_converts_and_has_rgbd_ackermann():
    source = ROOT / 'urdf/robot_sim_compact.urdf.xacro'
    expanded = xacro.process_file(
        str(source),
        mappings={'tire_mesh_path': str(ROOT / 'worlds/meshes/robot_tire.obj')},
    )
    with tempfile.TemporaryDirectory() as temp_dir:
        urdf = Path(temp_dir) / 'robot.urdf'
        urdf.write_text(expanded.toxml())
        result = subprocess.run(
            ['ign', 'sdf', '-p', str(urdf)], capture_output=True, text=True, check=True,
        )
    model = ET.fromstring(result.stdout).find('model')
    assert model is not None
    assert model.find("plugin[@name='gz::sim::systems::AckermannSteering']") is not None
    assert model.find(".//sensor[@name='rgbd_camera']") is not None
    assert len([j for j in model.findall('joint') if j.get('name', '').endswith('_wheel_joint')]) == 4


def test_default_simulation_uses_the_current_garage_and_vehicle():
    launch = (ROOT / 'launch/sim.launch.py').read_text()
    world = ET.parse(ROOT / 'worlds/single_garage.sdf').getroot()
    assert 'single_garage.sdf' in launch
    assert 'robot_sim_compact.urdf.xacro' in launch
    assert world.find("world[@name='single_garage']/model[@name='single_garage_shell']") is not None
