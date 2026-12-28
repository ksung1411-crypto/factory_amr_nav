from pathlib import Path

from factory_interfaces.msg import LoadState
from forklift_load.load_node import LoadJudge, pallet_mass

EMPTY, LOADED, UNKNOWN = LoadState.STATE_EMPTY, LoadState.STATE_LOADED, LoadState.STATE_UNKNOWN
SDF = Path(__file__).parents[2] / 'factory_gazebo/models/quarter_pallet/model.sdf'


def test_pallet_mass(tmp_path):
    assert pallet_mass(SDF) == 15.0
    assert pallet_mass(tmp_path / 'none.sdf') is None


def test_pick_carry_drop():
    j = LoadJudge(15.0)
    assert j.judge(0)[0] == UNKNOWN                      # 첫 상태를 받기 전
    j.on_state('pallet_blue_0', 'detached', None, 0)
    assert j.judge(0) == (EMPTY, '', 0.0, '')
    j.on_state('pallet_blue_0', 'attached', 4.0, 10)
    assert j.judge(10) == (LOADED, 'pallet_blue_0', 19.0, '')
    j.on_state('pallet_blue_1', 'attached', 0.0, 20)     # 교체 팔레트의 일시 부착
    assert j.judge(22) == (LOADED, 'pallet_blue_0', 19.0, '')
    j.on_state('pallet_blue_1', 'detached', None, 22)
    assert j.judge(30)[0] == LOADED
    j.on_state('pallet_blue_0', 'detached', None, 40)
    assert j.judge(40)[0] == EMPTY


def test_unknown():
    j = LoadJudge(15.0)
    j.on_state('pallet_red_0', 'attached', None, 0)
    assert j.judge(0) == (UNKNOWN, 'pallet_red_0', -1.0, '상자 무게 모름')
    j = LoadJudge(None)
    j.on_state('pallet_red_0', 'attached', 4.0, 0)
    assert j.judge(0)[3] == '팔레트 질량 모름'
    j = LoadJudge(15.0)
    j.on_state('pallet_red_0', 'attached', 4.0, 0)
    j.on_state('pallet_red_1', 'attached', 0.0, 10)
    assert j.judge(13.1)[3] == '팔레트 2개 부착'
