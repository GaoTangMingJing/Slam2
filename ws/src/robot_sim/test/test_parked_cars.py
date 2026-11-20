from pathlib import Path
import importlib.util
import math
import pytest

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def cars(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT/'scripts'))
    spec=importlib.util.spec_from_file_location('parked_cars_tested',ROOT/'scripts/parked_cars.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'get_package_share_directory',lambda _:str(ROOT))
    return module


def test_scene_parser_ignores_nested_names_and_braces_in_strings(cars):
    text='header { data { key: "model {" } } model { name: "robot_sim" link { name: "parked_car_2" } } model { name: "parked_car_1" }'
    assert cars.scene_model_names(text)=={'robot_sim','parked_car_1'}


@pytest.mark.parametrize('bay',range(1,9))
def test_bay_pose_is_world_center_and_faces_aisle(cars,bay):
    x,y,a=cars.bay_pose(bay)
    assert x==pytest.approx([2.8,7.6,12.4,17.2][(bay-1)%4])
    assert y==pytest.approx(4.65 if bay<=4 else -4.65)
    assert math.sin(a)*y<0
    assert abs(y)-4.31/2>2.2 and abs(y)+4.31/2<7.1


def test_batch_skip_existing_and_delete_only_selected_test_cars(cars,monkeypatch):
    world={'ground','robot_sim','parked_car_1'};created=[];deleted=[]
    monkeypatch.setattr(cars,'wait_for_world',lambda _:None)
    monkeypatch.setattr(cars,'inventory',lambda _:set(world))
    def create(model,name,world_name,*pose):
        created.append((name,pose));world.add(name)
    def remove(world_name,name):
        deleted.append(name);world.remove(name)
    monkeypatch.setattr(cars,'create_car',create);monkeypatch.setattr(cars,'remove_car',remove)
    cars.manage('spawn',[1,2,6],'single_garage')
    assert [n for n,_ in created]==['parked_car_2','parked_car_6']
    cars.manage('delete',[1,2],'single_garage')
    assert deleted==['parked_car_1','parked_car_2']
    assert world=={'ground','robot_sim','parked_car_6'}


def test_delete_refuses_other_entities_and_false_acknowledgement(cars,monkeypatch):
    with pytest.raises(ValueError,match='non-test'):cars.remove_car('single_garage','robot_sim')
    monkeypatch.setattr(cars,'service',lambda *_:'data: false')
    with pytest.raises(RuntimeError,match='rejected'):cars.remove_car('single_garage','parked_car_1')
