from importlib.resources import files
from xml.etree import ElementTree


def test_plus_simulation_model():
    directory = files("maker_arm").joinpath("urdf", "maker_arm_plus")
    model = ElementTree.fromstring(directory.joinpath("robot.urdf").read_bytes())

    joints = [joint.get("name") for joint in model.findall("joint[@type='revolute']")]
    assert joints == [f"J{i}" for i in range(1, 7)]
    mimic = model.find("joint[@name='finger_right_joint']/mimic")
    assert mimic.get("joint") == "finger_left_joint"

    for kind in ("visual", "collision"):
        meshes = model.findall(f"link/{kind}/geometry/mesh")
        assert meshes
        for mesh in meshes:
            path = directory.joinpath(mesh.attrib["filename"])
            assert path.is_file(), path
