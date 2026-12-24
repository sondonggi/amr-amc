"""상위 미션 MQTT 메시지 해석 (source /opt/ros/humble/setup.bash 뒤 pytest)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'scripts'))
from amr_mqtt_bridge import parse_bus_payload  # noqa: E402


@pytest.mark.parametrize('payload', [
    b'{"amrId":"1","calld":7}',
    b'{"amrId":1,"calld":"7"}',
    b'{"amrId":"01","callId":7}',
    b' {"calld": 7, "amrId": "1", "ts": "x"} ',
])
def test_valid(payload):
    assert parse_bus_payload(payload, 1) == 7


@pytest.mark.parametrize('payload', [
    b'', b'7', b'[]', b'null', b'{bad', b'\xff\xfe',
    b'{"calld":7}',                     # 호기 없음
    b'{"amrId":"2","calld":7}',         # 다른 호기
    b'{"amrId":null,"calld":7}',
    b'{"amrId":"1"}',
    b'{"amrId":"1","calld":null}',
    b'{"amrId":"1","calld":true}',
    b'{"amrId":"1","calld":0}',
    b'{"amrId":"1","calld":-7}',
    b'{"amrId":"1","calld":7.5}',
    b'{"amrId":"1","calld":"M3"}',
    b'{"amrId":"1","calld":99999999999}',
])
def test_invalid(payload):
    with pytest.raises(ValueError):
        parse_bus_payload(payload, 1)
