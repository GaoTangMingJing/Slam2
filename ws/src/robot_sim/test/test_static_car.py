"""Validate the parked obstacle independently of the empty mapping world."""
from pathlib import Path
import math
import subprocess
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
MODEL=ROOT/'models/parked_car/model.sdf'


def test_fortress_accepts_static_car_without_runtime_dependencies():
    subprocess.run(['ign','sdf','-k',str(MODEL)],check=True,capture_output=True,text=True)
    model=ET.parse(MODEL).getroot().find('model')
    assert model.findtext('static')=='true'
    assert not model.findall('.//plugin')
    assert not model.findall('.//sensor')
    assert not model.findall('joint')
    assert not model.findall('.//uri')
    assert len(model.findall('link'))==1


def test_collision_geometry_matches_visible_body_cabin_and_wheels():
    model=ET.parse(MODEL).getroot().find('model')
    visuals={v.attrib['name']:v for v in model.findall('.//visual')}
    collisions=model.findall('.//collision')
    assert len(collisions)==8
    for c in collisions:
        v=visuals[c.attrib['name'].removesuffix('_collision')]
        assert c.findtext('pose')==v.findtext('pose')
        assert ET.canonicalize(ET.tostring(c.find('geometry')).decode(),strip_text=True)==ET.canonicalize(ET.tostring(v.find('geometry')).decode(),strip_text=True)
    for v in visuals.values():
        assert v.find('transparency') is None
        assert float(v.findtext('material/diffuse').split()[-1])==1


def test_model_contacts_ground_and_default_pose_fits_a_garage_slot():
    model=ET.parse(MODEL).getroot().find('model')
    low=[math.inf]*3;high=[-math.inf]*3
    for v in model.findall('.//visual'):
        x,y,z,roll,pitch,heading=map(float,v.findtext('pose').split())
        box=v.find('geometry/box')
        if box is not None:
            dimensions=list(map(float,box.findtext('size').split()))
        else:
            cylinder=v.find('geometry/cylinder')
            radius=float(cylinder.findtext('radius'));length=float(cylinder.findtext('length'))
            assert abs(roll-math.pi/2)<1e-9 and pitch==0 and heading==0
            dimensions=[2*radius,length,2*radius]
        for i,(p,d) in enumerate(zip((x,y,z),dimensions)):
            low[i]=min(low[i],p-d/2);high[i]=max(high[i],p+d/2)
    assert abs(low[2])<1e-9
    assert high[2]<=1.501
    assert high[0]-low[0]<4.32
    assert high[1]-low[1]<1.87
    # Default standalone spawn: world center (2.8,4.65), yaw -pi/2.
    assert 4.65-high[0]>2.2 and 4.65-low[0]<7.1
    assert 2.8+low[1]>.4 and 2.8+high[1]<5.2
    world=ET.parse(ROOT/'worlds/single_garage.sdf').getroot()
    assert world.find(".//model[@name='parked_car']") is None


def spawn_module():
    import importlib.util
    spec=importlib.util.spec_from_file_location('spawn_static_car',ROOT/'scripts/spawn_parked_car.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_create_rejects_false_success_after_timeout(monkeypatch):
    from types import SimpleNamespace
    import pytest
    module=spawn_module()
    monkeypatch.setattr(module,'wait_for_world',lambda _:None)
    output='[ERROR] Request to create entity timed out\n[INFO] OK creation of entity.'
    monkeypatch.setattr(module.subprocess,'run',lambda *_a,**_k:SimpleNamespace(returncode=0,stdout=output,stderr=''))
    with pytest.raises(RuntimeError,match='did not confirm'):
        module.create_car(MODEL,'parked_car_1','single_garage',2.8,4.65,-math.pi/2)


def test_create_checks_response_and_disables_renaming(monkeypatch):
    from types import SimpleNamespace
    module=spawn_module();calls=[]
    monkeypatch.setattr(module,'wait_for_world',lambda world:calls.append(world))
    def run(command,**kwargs):
        calls.append(command)
        return SimpleNamespace(returncode=0,stdout='[INFO] Requested creation of entity.\n[INFO] OK creation of entity.',stderr='')
    monkeypatch.setattr(module.subprocess,'run',run)
    module.create_car(MODEL,'parked_car_1','single_garage',2.8,4.65,-math.pi/2)
    assert calls[0]=='single_garage'
    assert '-allow_renaming=false' in calls[1]
    assert 'false' not in calls[1]


def test_missing_world_is_reported_before_create(monkeypatch):
    from types import SimpleNamespace
    import pytest
    module=spawn_module();times=iter([0.,0.,1.])
    monkeypatch.setattr(module.time,'monotonic',lambda:next(times))
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    monkeypatch.setattr(module.subprocess,'run',lambda *_a,**_k:SimpleNamespace(returncode=0,stdout='',stderr=''))
    with pytest.raises(RuntimeError,match='Start Gazebo/navigation FIRST'):
        module.wait_for_world('single_garage',timeout=.1)


def test_roof_and_window_frames_connect_without_floating_or_shared_top_faces():
    link=ET.parse(MODEL).getroot().find('model/link')
    def box(name):
        v=link.find(f"visual[@name='{name}']")
        return list(map(float,v.findtext('pose').split()))[:3],list(map(float,v.findtext('geometry/box/size').split()))
    body,body_size=box('body');cabin,cabin_size=box('cabin');roof,roof_size=box('roof')
    assert math.isclose(cabin[2]-cabin_size[2]/2,body[2]+body_size[2]/2)
    assert math.isclose(cabin[2]+cabin_size[2]/2,roof[2]-roof_size[2]/2)
    assert roof[2]+roof_size[2]/2 > cabin[2]+cabin_size[2]/2+.05
    assert not any(v.attrib['name'].startswith('window_') for v in link.findall('visual'))
    for v in link.findall('visual'):
        if v.attrib['name'].startswith('pillar_'):
            pose,size=box(v.attrib['name'])
            assert abs(pose[1])-size[1]/2 < cabin_size[1]/2 < abs(pose[1])+size[1]/2
