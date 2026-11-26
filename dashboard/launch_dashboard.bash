#!/bin/bash
# Start (or restart) the dashboard server inside the emlanding container.
#   ./dashboard/launch_dashboard.bash            -> http://localhost:8765
#   ./dashboard/launch_dashboard.bash stop
#   PORT=9000 HOST=0.0.0.0 ./dashboard/launch_dashboard.bash
CONTAINER=${CONTAINER:-emlanding}
PROJ=/root/projects/project_coresense
PORT=${PORT:-8765}
HOST=${HOST:-127.0.0.1}

docker exec "$CONTAINER" pkill -f "dashboard/server.py" 2>/dev/null
[ "$1" = "stop" ] && { echo "dashboard stopped"; exit 0; }

docker exec -d "$CONTAINER" bash -c \
  "cd $PROJ && exec python3 dashboard/server.py --host $HOST --port $PORT > /tmp/dashboard.log 2>&1"
sleep 1
if curl -fs "http://localhost:$PORT/api/plan" > /dev/null; then
  echo "dashboard running at http://localhost:$PORT"
else
  echo "dashboard did not start; see: docker exec $CONTAINER cat /tmp/dashboard.log"
  exit 1
fi
