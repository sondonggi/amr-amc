#!/usr/bin/env python3
"""local_graph.json 의 노드/엣지를 MQTT 브로커에 1회 발행 (retain)

운행 중에는 amr_mqtt_bridge.py 가 파일 변경을 감지해 자동 발행한다.
이 스크립트는 수동 확인/재발행용.

사용 예:
  python3 publish_graph_mqtt.py                 # 기본 브로커/토픽으로 발행
  python3 publish_graph_mqtt.py --dry-run       # 발행하지 않고 payload만 출력
  python3 publish_graph_mqtt.py --clear         # retain 메시지 삭제
"""

import argparse
import json
import os
import re
import sys
from pathlib import Path

import paho.mqtt.client as mqtt


def resolve_graph_path() -> Path:
    env_path = os.environ.get('HERO_LOCAL_GRAPH')
    if env_path:
        return Path(env_path)
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('hero')) / 'config' / 'local_graph.json'
    except Exception:
        return Path(__file__).resolve().parents[2] / 'config' / 'local_graph.json'


def resolve_robot_id() -> int:
    """HERO_ROBOT_ID > 호기 이름(HERO_ROBOT_NAME 또는 ~/.hero/robot_name, 예: AMR#2)의 숫자 > 1"""
    env_id = os.environ.get('HERO_ROBOT_ID', '').strip()
    if env_id.isdigit():
        return int(env_id)
    name = os.environ.get('HERO_ROBOT_NAME', '').strip()
    if not name:
        try:
            name = (Path.home() / '.hero' / 'robot_name').read_text(encoding='utf-8').strip()
        except OSError:
            name = ''
    match = re.search(r'\d+', name)
    return int(match.group()) if match else 1


def make_mqtt_client(client_id: str) -> mqtt.Client:
    """paho-mqtt 1.x / 2.x 모두 지원. 콜백은 위치 인자 개수가 버전마다 다르다."""
    if hasattr(mqtt, 'CallbackAPIVersion'):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


def graph_topic(robot_id: int) -> str:
    return f'hero/robot/{robot_id}/graph'


def build_payload(graph, robot_id: int):
    id_to_name = {n['id']: n['name'] for n in graph['nodes']}

    nodes = [
        {
            'id': n['name'],
            'type': n.get('type', 'waypoint'),
            'name': str(n.get('process') or '').strip() or n['name'],
            'x': round(float(n['x']), 3),
            'y': round(float(n['y']), 3),
            'theta': round(float(n.get('yaw', 0.0)), 3),
        }
        for n in graph['nodes']
    ]

    edges = []
    for e in graph['edges']:
        src, dst = id_to_name.get(e['from_node_id']), id_to_name.get(e['to_node_id'])
        if src is None or dst is None:
            print(f'[경고] 존재하지 않는 노드를 참조하는 엣지 건너뜀: {e}', file=sys.stderr)
            continue
        direction = 'TwoWay' if e.get('bidirectional', False) else 'OneWay'
        edges.append({'from': src, 'to': dst, 'direction': direction})

    return {'amrId': str(robot_id), 'nodes': nodes, 'edges': edges}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--host', default=os.environ.get('MQTT_BROKER_HOST', '192.168.10.95'))
    p.add_argument('--port', type=int, default=int(os.environ.get('MQTT_BROKER_PORT', '1883')))
    p.add_argument('--amr-id', type=int, default=resolve_robot_id())
    p.add_argument('--topic', default=None, help='기본: hero/robot/<amr-id>/graph')
    p.add_argument('--graph', default=str(resolve_graph_path()))
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--clear', action='store_true', help='retain 메시지 삭제')
    args = p.parse_args()
    topic = args.topic or graph_topic(args.amr_id)

    if args.clear:
        payload = b''
    else:
        with open(args.graph, encoding='utf-8') as f:
            data = build_payload(json.load(f), args.amr_id)
        payload = json.dumps(data, ensure_ascii=False)
        print(f'amrId={data["amrId"]} 노드 {len(data["nodes"])}개, 엣지 {len(data["edges"])}개 '
              f'({len(payload)} bytes) -> {topic}')
        if args.dry_run:
            print(json.dumps(data, ensure_ascii=False, indent=2))
            return

    client = make_mqtt_client(f'graph_publisher_{os.getpid()}')
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()
    info = client.publish(topic, payload, qos=1, retain=True)
    info.wait_for_publish(timeout=5)
    ok = info.is_published()
    client.loop_stop()
    client.disconnect()

    if not ok:
        print(f'[실패] {args.host}:{args.port} 발행 실패 (rc={info.rc})', file=sys.stderr)
        sys.exit(1)
    print(f'[완료] {args.host}:{args.port} 토픽 "{topic}" 에 {"삭제" if args.clear else "발행"} (retain)')


if __name__ == '__main__':
    main()
