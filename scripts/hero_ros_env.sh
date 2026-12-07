# shellcheck shell=bash
# 로봇마다 ROS_DOMAIN_ID 를 호기 번호로 나눈다. source 해서 쓴다.
#
# 같은 네트워크의 AMR 들이 모두 기본 도메인(0)이면 /tf·/cmd_vel·/goal_node 등
# 모든 토픽이 서로 섞인다(상대 로봇 TF 로 위치가 튀고 TF_OLD_DATA 발생).
#
# 호기 번호: HERO_ROBOT_ID > HERO_ROBOT_NAME > ~/.hero/robot_name(예: AMR#2) 의 숫자.
# MQTT amrId(publish_graph_mqtt.resolve_robot_id)와 같은 규칙이라 도메인 N == amrId N.
# 직접 지정: HERO_ROS_DOMAIN_ID=<0~101>
#
# run_amr.sh / run_hmi.sh / map.sh / map_add.sh 와 ~/.bashrc 에서 source 한다.
# 같은 로봇의 터미널(ros2 topic echo, tele 등)도 같은 도메인이어야 토픽이 보인다.

hero_robot_number() {
  local value="${HERO_ROBOT_ID:-}"
  if [[ "$value" =~ ^[0-9]+$ ]]; then
    echo "$((10#$value))"
    return 0
  fi
  value="${HERO_ROBOT_NAME:-}"
  if [[ -z "$value" && -r "$HOME/.hero/robot_name" ]]; then
    value="$(head -n 1 "$HOME/.hero/robot_name" 2>/dev/null)"
  fi
  if [[ "$value" =~ ([0-9]+) ]]; then
    echo "$((10#${BASH_REMATCH[1]}))"
    return 0
  fi
  return 1
}

hero_configure_ros_domain() {
  local quiet="${1:-}" domain=""
  if [[ -n "${HERO_ROS_DOMAIN_ID:-}" ]]; then
    domain="$HERO_ROS_DOMAIN_ID"
  elif ! domain="$(hero_robot_number)"; then
    echo "[WARN] 호기 번호를 알 수 없어 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} 그대로 사용합니다." >&2
    echo "       같은 네트워크에 AMR 이 여러 대면 토픽이 섞입니다. 예: echo 'AMR#1' > ~/.hero/robot_name" >&2
    return 0
  fi

  # 리눅스에서 FastDDS 포트가 임시 포트 대역과 겹치지 않는 범위(ROS 2 권장 0~101).
  if ! [[ "$domain" =~ ^[0-9]+$ ]] || (( 10#$domain > 101 )); then
    echo "[WARN] ROS_DOMAIN_ID 후보 '$domain' 가 0~101 범위가 아니라 무시합니다." >&2
    return 0
  fi
  domain="$((10#$domain))"

  if [[ -n "${ROS_DOMAIN_ID:-}" && "$ROS_DOMAIN_ID" != "$domain" && -z "$quiet" ]]; then
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID -> $domain (호기 번호 기준으로 변경)"
  fi
  export ROS_DOMAIN_ID="$domain"
  [[ -n "$quiet" ]] || echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID (호기 번호 기준. 다른 터미널에서 ros2 명령을 쓰려면 같은 값이어야 합니다)"
}
