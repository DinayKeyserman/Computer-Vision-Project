#!/usr/bin/env bash
# Starts the three processes in the required order:
#   1. video_player   (creates the shared memory + semaphore, asks which video to play)
#   2. slow_algorithm (opens the shared memory, waits for detection requests)
#   3. fast_algorithm (opens the shared memory, connects everything together)
# video_player stays in the foreground so you can type the video number and use q / space.
# When video_player ends (or you press Ctrl+C / close the terminal), slow and fast are stopped too.
set -e
# Seconds to wait between starting slow_algorithm and fast_algorithm.
# Override like this: FAST_DELAY=5 ./run.sh
FAST_DELAY=${FAST_DELAY:-3}
cd "$(dirname "$0")/Processes"

for exe in video_player slow_algorithm fast_algorithm; do
    [[ -x ./$exe ]] || { echo "Missing ./Processes/$exe - build first: cmake -S . -B build && cmake --build build"; exit 1; }
done

# Programs left over from an earlier run keep the ports (5555-5558) busy,
# which makes the new fast_algorithm crash and the video freeze. Stop them first.
if pgrep -x -u "$(id -u)" 'video_player|slow_algorithm|fast_algorithm' > /dev/null; then
    echo "[run.sh] Stopping programs left over from an earlier run..."
    pkill -x -u "$(id -u)" 'video_player|slow_algorithm|fast_algorithm' || true
    sleep 1
fi

# Remove leftovers from a previous crashed run so we wait for the fresh ones.
rm -f /dev/shm/DroneFrameMemory /dev/shm/sem.DroneFrameMutex

PID_DIR=$(mktemp -d)
cleanup() {
    kill $WATCHER_PID $(cat "$PID_DIR"/*.pid 2>/dev/null) 2>/dev/null || true
    rm -rf "$PID_DIR"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

stop_player() {   # called if slow or fast dies, so the video does not freeze forever
    echo "[run.sh] $1 stopped unexpectedly. Its log (Processes/$1.log):"
    tail -n 5 "$1.log"
    pkill -P $$ -x video_player || true
}

(
    # Wait until video_player has created the shared memory and semaphore.
    while [[ ! -e /dev/shm/DroneFrameMemory || ! -e /dev/shm/sem.DroneFrameMutex ]]; do sleep 0.1; done
    ./slow_algorithm > slow_algorithm.log 2>&1 &
    echo $! > "$PID_DIR/slow.pid"
    sleep "$FAST_DELAY"
    ./fast_algorithm > fast_algorithm.log 2>&1 &
    echo $! > "$PID_DIR/fast.pid"
    echo "[run.sh] slow_algorithm and fast_algorithm started (logs in Processes/*.log)"

    # Watch both: if one crashes, end the run instead of leaving the video frozen.
    while true; do
        sleep 1
        kill -0 "$(cat "$PID_DIR/slow.pid")" 2>/dev/null || { stop_player slow_algorithm; break; }
        kill -0 "$(cat "$PID_DIR/fast.pid")" 2>/dev/null || { stop_player fast_algorithm; break; }
    done
) &
WATCHER_PID=$!

./video_player || true
