"""Keep one discovery/worker node alive and exchange graph + RPC messages."""

from collections import deque
import json
import shutil
import subprocess
import threading

from mmr_ros_graph.model import empty_snapshot
from mmr_ros_graph.model import snapshot_from_payload
from mmr_ros_graph.rclpy_backend import RclpyReader
from mmr_ros_graph.rclpy_backend import rclpy_available


class DiscoveryStreamReader:
    """Persistent bridge to `ros2 run mmr_ros_graph live_graph worker`.

    Runs one warm ROS node inside the ROS environment (such as the Linux VM
    on macOS) and exchanges JSON-lines over stdin/stdout so graph discovery,
    parameter reads/writes, topic monitoring, and /rosout logs all reuse the
    same spinning node without spawning per-request CLI processes.
    """

    def __init__(self, period=1.0, on_graph=None, on_topic=None, on_log=None, command=None):
        """Configure worker cadence, event callbacks, and optional custom command override."""
        self._period = float(period or 1.0)
        self._on_graph = on_graph
        self._on_topic = on_topic
        self._on_log = on_log
        self._custom_command = command

        self._snapshot = empty_snapshot('discovery', 'waiting for discovery')
        self._logs = deque(maxlen=300)
        self._topic_state = {
            'topic': '',
            'type': '',
            'active': False,
            'hz': 0.0,
            'kbps': 0.0,
            'count': 0,
            'sample': None,
            'error': '',
        }
        self._stderr_tail = deque(maxlen=20)
        self._lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._rpc_lock = threading.Lock()
        self._pending_rpc = {}
        self._next_rpc_id = 0
        self._stop = threading.Event()
        self._proc = None
        self._stdout_thread = None
        self._stderr_thread = None

    def start(self):
        """Spawn the persistent worker subprocess and start stdout/stderr reader threads."""
        cmd = self._build_command()
        if cmd is None:
            self._store(empty_snapshot('discovery', 'ros2 was not found on PATH'))
            return
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
            )
        except OSError as exc:
            self._store(empty_snapshot('discovery', f'failed to start discovery worker: {exc}'))
            return
        self._stdout_thread = threading.Thread(
            target=self._run_stdout, name='mmr-discovery-out', daemon=True)
        self._stderr_thread = threading.Thread(
            target=self._run_stderr, name='mmr-discovery-err', daemon=True)
        self._stdout_thread.start()
        self._stderr_thread.start()

    def _build_command(self):
        """Build the CLI command launching `live_graph worker`, or return `command` override."""
        if self._custom_command is not None:
            return list(self._custom_command)
        program = shutil.which('ros2')
        if not program:
            return None
        return [
            program,
            'run',
            'mmr_ros_graph',
            'live_graph',
            'worker',
            '--period',
            str(self._period),
        ]

    def stop(self):
        """Close worker stdin to trigger clean EOF exit, escalating to terminate/kill if needed."""
        self._stop.set()
        self._fail_pending_rpc('discovery worker stopped')
        proc = self._proc
        if proc is not None:
            # Closing stdin triggers EOF inside the container worker so it exits cleanly.
            if proc.stdin is not None:
                try:
                    proc.stdin.close()
                except OSError:
                    pass
            if proc.poll() is None:
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:
                        proc.wait(timeout=1.5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
        if self._stdout_thread is not None:
            self._stdout_thread.join(timeout=2)
        if self._stderr_thread is not None:
            self._stderr_thread.join(timeout=1)
        if proc is not None:
            for stream in (proc.stdout, proc.stderr):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass

    def snapshot(self):
        """Return the latest received `GraphSnapshot`."""
        with self._lock:
            return self._snapshot

    def get_logs(self, node='', min_level=0):
        """Return buffered `/rosout` log entries optionally filtered by node and level."""
        with self._lock:
            items = list(self._logs)
        if node:
            norm = '/' + node.lstrip('/')
            items = [item for item in items if item.get('name') == norm or item.get('name') == node.lstrip('/')]
        if min_level:
            items = [item for item in items if int(item.get('level') or 0) >= int(min_level)]
        return items

    def clear_logs(self):
        """Clear local `/rosout` cache and instruct the remote worker to clear its buffer."""
        with self._lock:
            self._logs.clear()
        if self._proc is not None and self._proc.poll() is None:
            self._rpc('clear_logs', {}, timeout=2.0, fallback={'ok': True})

    def topic_state(self):
        """Return the latest watched-topic telemetry state dictionary."""
        with self._lock:
            return dict(self._topic_state)

    def get_parameters(self, node_name, timeout=5.0):
        """Request parameter names, descriptors, and values for `node_name` via worker RPC."""
        return self._rpc(
            'get_params',
            {'node': node_name},
            timeout=timeout,
            fallback={'node': node_name, 'parameters': [], 'error': 'Discovery worker unavailable'},
        )

    def set_parameter(self, node_name, name, value, param_type=None, timeout=5.0):
        """Send a parameter update to `node_name` via worker RPC."""
        return self._rpc(
            'set_param',
            {'node': node_name, 'name': name, 'value': value, 'type': param_type},
            timeout=timeout,
            fallback={'ok': False, 'reason': 'Discovery worker unavailable', 'node': node_name, 'name': name},
        )

    def watch_topic(self, topic_name, msg_type='', timeout=4.0):
        """Ask the worker to start or stop subscribing to `topic_name` (`''` disables watch)."""
        return self._rpc(
            'watch_topic',
            {'topic': topic_name or '', 'type': msg_type or ''},
            timeout=timeout,
            fallback={'topic': topic_name or '', 'active': False, 'error': 'Discovery worker unavailable'},
        )

    def describe_interface(self, interface_type, timeout=4.0):
        """Ask the ROS worker for field definitions and `.msg/.srv/.action` text for `interface_type`."""
        return self._rpc(
            'describe_interface',
            {'type': interface_type or ''},
            timeout=timeout,
            fallback={'type': interface_type or '', 'kind': '', 'definition': '', 'sections': [], 'example_request': None, 'error': 'Discovery worker unavailable'},
        )

    def call_service(self, service_name, service_type='', request=None, timeout=5.0):
        """Invoke a ROS 2 service inside the container worker and return the JSON reply."""
        return self._rpc(
            'call_service',
            {'service': service_name or '', 'type': service_type or '', 'request': request or {}},
            timeout=timeout,
            fallback={'ok': False, 'service': service_name or '', 'type': service_type or '', 'response': None, 'error': 'Discovery worker unavailable'},
        )

    def _rpc(self, op, args, timeout, fallback):
        """Write one JSON-line request with a monotonic `id` and wait for its correlated reply."""
        proc = self._proc
        if self._stop.is_set() or proc is None or proc.poll() is not None or proc.stdin is None:
            return fallback

        event = threading.Event()
        box = {}
        with self._rpc_lock:
            self._next_rpc_id += 1
            req_id = self._next_rpc_id
            self._pending_rpc[req_id] = (event, box)

        line = json.dumps({'id': req_id, 'op': op, **args}) + '\n'
        try:
            with self._write_lock:
                proc.stdin.write(line)
                proc.stdin.flush()
        except OSError as exc:
            with self._rpc_lock:
                self._pending_rpc.pop(req_id, None)
            err_copy = dict(fallback)
            if 'error' in err_copy:
                err_copy['error'] = str(exc)
            elif 'reason' in err_copy:
                err_copy['reason'] = str(exc)
            return err_copy

        if not event.wait(timeout=timeout):
            with self._rpc_lock:
                self._pending_rpc.pop(req_id, None)
            err_copy = dict(fallback)
            if 'error' in err_copy:
                err_copy['error'] = f'Timed out waiting for {op}'
            elif 'reason' in err_copy:
                err_copy['reason'] = f'Timed out waiting for {op}'
            return err_copy

        return box.get('payload', fallback)

    def _fail_pending_rpc(self, reason):
        """Wake and fail all waiting RPC callers when the worker stops unexpectedly."""
        with self._rpc_lock:
            pending = list(self._pending_rpc.items())
            self._pending_rpc.clear()
        for _req_id, (event, box) in pending:
            box['payload'] = {'ok': False, 'error': reason, 'reason': reason, 'parameters': []}
            event.set()

    def _store(self, snapshot):
        """Store the latest snapshot and invoke the optional `on_graph` callback."""
        with self._lock:
            self._snapshot = snapshot
        if self._on_graph is not None:
            self._on_graph(snapshot)

    def _run_stderr(self):
        """Capture the trailing stderr lines from the worker so crash causes surface in the UI."""
        stream = self._proc.stderr if self._proc is not None else None
        if stream is None:
            return
        for line in stream:
            text = line.strip()
            if text:
                with self._lock:
                    self._stderr_tail.append(text)

    def _run_stdout(self):
        """Continuously parse JSON messages from worker stdout until stream EOF or stop."""
        stream = self._proc.stdout if self._proc is not None else None
        if stream is None:
            return
        for line in stream:
            if self._stop.is_set():
                break
            text = line.strip()
            if not text.startswith('{'):
                continue
            try:
                message = json.loads(text)
            except json.JSONDecodeError:
                continue
            self._handle_message(message)

        if not self._stop.is_set():
            if self._stderr_thread is not None:
                self._stderr_thread.join(timeout=0.3)
            with self._lock:
                detail = ' | '.join(self._stderr_tail)
            reason = f'discovery node stopped: {detail}' if detail else 'discovery node stopped'
            self._fail_pending_rpc(reason)
            self._store(empty_snapshot('discovery', reason))

    def _handle_message(self, message):
        """Route one parsed worker JSON message (`graph`, `topic_sample`, `log`, or `reply`)."""
        kind = message.get('kind')
        if not kind:
            # Backward-compatible plain snapshot JSON line.
            self._store(snapshot_from_payload(message))
            return

        payload = message.get('payload')
        if kind == 'graph' and isinstance(payload, dict):
            self._store(snapshot_from_payload(payload))
        elif kind == 'topic_sample' and isinstance(payload, dict):
            with self._lock:
                self._topic_state = payload
            if self._on_topic is not None:
                self._on_topic(payload)
        elif kind == 'log' and isinstance(payload, dict):
            with self._lock:
                self._logs.append(payload)
            if self._on_log is not None:
                self._on_log(payload)
        elif kind == 'reply':
            req_id = message.get('id')
            with self._rpc_lock:
                waiter = self._pending_rpc.pop(req_id, None)
            if waiter is not None:
                event, box = waiter
                box['payload'] = payload
                event.set()


def start_reader(period=1.0, on_graph=None, on_topic=None, on_log=None):
    """Start the long-lived reader matching the host environment."""
    poll = max(0.1, min(2.0, float(period or 1.0) * 0.25))
    if rclpy_available():
        reader = RclpyReader(
            poll_period=poll,
            on_graph=on_graph,
            on_topic=on_topic,
            on_log=on_log,
        )
        reader.start()
        return reader
    reader = DiscoveryStreamReader(
        period=period,
        on_graph=on_graph,
        on_topic=on_topic,
        on_log=on_log,
    )
    reader.start()
    return reader
