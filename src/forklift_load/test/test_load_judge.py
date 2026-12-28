import json
from pathlib import Path

import pytest
from factory_interfaces.msg import LoadState
from forklift_load.load_node import LoadJudge, box_mass, pallet_mass

EMPTY, LOADED, UNKNOWN = LoadState.STATE_EMPTY, LoadState.STATE_LOADED, LoadState.STATE_UNKNOWN
SDF = Path(__file__).parents[2] / 'factory_gazebo/models/quarter_pallet/model.sdf'


def weights(model, total_kg):
    return json.dumps({'pallets': {'RED': {'model': 'pallet_red_0', 'total_kg': 1.0},
                                   'BLUE': {'model': model, 'total_kg': total_kg}}})


def test_pallet_mass(tmp_path):
    assert pallet_mass(SDF) == 15.0
    assert pallet_mass(tmp_path / 'none.sdf') is None


def test_box_mass():
    assert box_mass(weights('pallet_blue_0', 4.0), 'pallet_blue_0') == 4.0
    assert box_mass(weights('pallet_blue_0', 0), 'pallet_blue_0') == 0.0      # 빈 팔레트는 0, 모름이 아님


@pytest.mark.parametrize('data', [
    weights('pallet_blue_0', None), weights('pallet_blue_1', 4.0), weights(None, 4.0),
    weights('pallet_blue_0', float('nan')), weights('pallet_blue_0', -1), weights('pallet_blue_0', 'x'),
    '', '[]', '{}', '{"pallets": null}'])
def test_box_mass_unknown(data):
    assert box_mass(data, 'pallet_blue_0') is None


def test_pick_carry_drop():
    j = LoadJudge(15.0)
    assert j.judge(0)[0] == UNKNOWN                      # 첫 상태를 받기 전
    j.on_state('pallet_blue_0', 'detached', 0)
    assert j.judge(0) == (EMPTY, '', 0.0, '')
    j.on_weights(weights('pallet_blue_0', 4.0), 9)
    j.on_state('pallet_blue_0', 'attached', 10)
    loaded = (LOADED, 'pallet_blue_0', 19.0, '')
    assert j.judge(10) == loaded
    j.on_weights(weights(None, 4.0), 11)                 # 들린 뒤 model이 빔
    assert j.judge(11) == loaded
    j.on_state('pallet_blue_1', 'attached', 20)          # 교체 팔레트의 일시 부착
    j.on_weights(weights('pallet_blue_1', 4.0), 21)      # 새 팔레트 이름에 이전 무게
    assert j.judge(22) == loaded
    j.on_state('pallet_blue_1', 'detached', 22)
    assert j.judge(300) == loaded                        # pallet_weights가 끊겨도 저장값 유지
    j.on_state('pallet_blue_0', 'detached', 301)
    assert j.judge(301)[0] == EMPTY


def test_weights_missing_or_old():
    for received, attached, state in ((None, 10, UNKNOWN), (7.0, 10, LOADED), (6.9, 10, UNKNOWN)):
        j = LoadJudge(15.0)
        if received is not None:
            j.on_weights(weights('pallet_blue_0', 4.0), received)
        j.on_state('pallet_blue_0', 'attached', attached)
        assert j.judge(attached)[0] == state


def test_other_unknown():
    j = LoadJudge(None)
    j.on_weights(weights('pallet_blue_0', 4.0), 0)
    j.on_state('pallet_blue_0', 'attached', 0)
    assert j.judge(0) == (UNKNOWN, 'pallet_blue_0', -1.0, '팔레트 질량 모름')
    j = LoadJudge(15.0)
    j.on_weights(weights('pallet_blue_0', 4.0), 0)
    j.on_state('pallet_blue_0', 'attached', 0)
    j.on_state('pallet_blue_1', 'attached', 10)
    assert j.judge(13.1)[3] == '팔레트 2개 부착'
