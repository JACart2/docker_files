#!/bin/bash
set -euo pipefail

COMPOSE_SERVICES=(frontend backend)

case "${ENABLE_ANOMALY_DETECTION:-false}" in
    true)
        export BAG_RECORD_TOPICS="${BAG_RECORD_TOPICS:-/ai_anomaly_logging}"
        export ANOMALY_AUTOSTART="${ANOMALY_AUTOSTART:-true}"
        export ANOMALY_DETECTION_COMMAND="cd /root/dev_ws && colcon build --symlink-install && source install/setup.bash && ros2 launch anomaly_detection anomaly_detection.launch.py"
        COMPOSE_SERVICES+=(anomaly_detection)
        ;;
    false)
        ;;
    *)
        echo "Invalid ENABLE_ANOMALY_DETECTION '${ENABLE_ANOMALY_DETECTION}'. Use 'true' or 'false'." >&2
        exit 1
        ;;
esac

source ./dashboard-api.sh

dashboard_configure "$@"
dashboard_start_registration

echo "Starting cart with:"
echo "  CART_NAME=${CART_NAME}"
echo "  CART_ID=${CART_ID}"
echo "  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "  DASHBOARD_ROOT=${DASHBOARD_ROOT}"
if [[ "${ENABLE_ANOMALY_DETECTION:-false}" == "true" ]]; then
    echo "Anomaly detection: enabled"
else
    echo "Anomaly detection: disabled"
fi

BROWSER_PID=""

cleanup() {
    echo "Cleaning up..."

    dashboard_stop_registration

    if [ -n "${BROWSER_PID:-}" ]; then
        kill "$BROWSER_PID" 2>/dev/null || true
        wait "$BROWSER_PID" 2>/dev/null || true
    fi
}

trap cleanup EXIT
trap 'exit 130' SIGINT SIGTERM

bash ./initialize_host.sh

wait_for_frontend() {
    until curl -fsS http://localhost:5173 >/dev/null 2>&1; do
        sleep 2
    done
}

open_browser_when_ready() {
    wait_for_frontend

    if command -v xdg-open >/dev/null 2>&1; then
        xdg-open "http://localhost:5173" >/dev/null 2>&1 || true
    elif command -v open >/dev/null 2>&1; then
        open "http://localhost:5173" >/dev/null 2>&1 || true
    else
        echo "Frontend available at http://localhost:5173"
    fi
}

open_browser_when_ready &
BROWSER_PID=$!

docker compose up \
    "${COMPOSE_SERVICES[@]}" \
    --build \
    --remove-orphans \
    --force-recreate
