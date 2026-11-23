from pathlib import Path
import importlib.util
import math
import xml.etree.ElementTree as ET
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
def test_pair_fits_inside_marked_bay_and_faces_aisle(cars, bay):
    (first, (x1, y1, yaw1)), (second, (x2, y2, yaw2)) = cars.bay_cars(bay)
    assert (first, second) == (f'parked_car_{bay}_a', f'parked_car_{bay}_b')
    world = ET.parse(ROOT / 'worlds/single_garage.sdf')
    side = 'left' if bay <= 4 else 'right'
    col = (bay - 1) % 4
    dividers = [
        world.find(f".//visual[@name='{side}_side_divider_{i}']")
        for i in (col, col + 1)
    ]
    left, right = (float(line.findtext('pose').split()[0]) for line in dividers)
    line_width = float(dividers[0].findtext('geometry/box/size').split()[0])
    car_width = 1.87
    assert x1 - car_width / 2 > left + line_width / 2
    assert x2 + car_width / 2 < right - line_width / 2
    assert x2 - x1 > car_width
    assert (x1 + x2) / 2 == pytest.approx((left + right) / 2)
    for y, yaw in ((y1, yaw1), (y2, yaw2)):
        assert y == pytest.approx(4.65 if bay <= 4 else -4.65)
        assert math.sin(yaw) * y < 0
        assert abs(y) - 4.31 / 2 > 2.2 and abs(y) + 4.31 / 2 < 7.1


def test_batch_completes_partial_pair_and_deletes_only_selected_test_cars(cars,monkeypatch,capsys):
    world={'ground','robot_sim','parked_car_1_a','parked_car_3'};created=[];deleted=[]
    monkeypatch.setattr(cars,'wait_for_world',lambda _:None)
    monkeypatch.setattr(cars,'inventory',lambda _:set(world))
    def create(model,name,world_name,*pose):
        created.append((name,pose));world.add(name)
    def remove(world_name,name):
        deleted.append(name);world.remove(name)
    monkeypatch.setattr(cars,'create_car',create);monkeypatch.setattr(cars,'remove_car',remove)
    with pytest.raises(RuntimeError, match='delete --bays 3'):
        cars.manage('spawn',[1,3],'single_garage')
    assert not created
    cars.manage('spawn',[1,2,6],'single_garage')
    cars.manage('spawn',[1,2,6],'single_garage')
    assert [n for n,_ in created]==[
        'parked_car_1_b','parked_car_2_a','parked_car_2_b','parked_car_6_a','parked_car_6_b'
    ]
    cars.manage('list',[1,3],'single_garage')
    output = capsys.readouterr().out
    assert 'Bay 1: 2/2 cars' in output
    assert 'legacy single car parked_car_3' in output
    cars.manage('delete',[1,2,3],'single_garage')
    assert deleted==['parked_car_1_a','parked_car_1_b','parked_car_2_a','parked_car_2_b','parked_car_3']
    assert world=={'ground','robot_sim','parked_car_6_a','parked_car_6_b'}


def test_delete_refuses_other_entities_and_false_acknowledgement(cars,monkeypatch):
    with pytest.raises(ValueError,match='non-test'):cars.remove_car('single_garage','robot_sim')
    monkeypatch.setattr(cars,'service',lambda *_:'data: false')
    with pytest.raises(RuntimeError,match='rejected'):cars.remove_car('single_garage','parked_car_1')
