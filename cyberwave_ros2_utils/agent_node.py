#!/usr/bin/env python3
"""
agent_node - give a spoken or typed request to Claude, which drives the robot through a ROS 2 skill.

It runs `claude -p` once per request, with only the skill's CLI and the skill's own files allowed, and
keeps one conversation, so "go back" means something. The skill starts the robot stack when a request needs it,
so this node runs on its own, before any stack. Requests come from a ROS topic or, when CYBERWAVE_API_KEY and
CYBERWAVE_TWIN_UUID are set, from the twin's MQTT command topic (`text`, `stop`). Answers go back both ways.

Subscribes:
    agent/prompt    std_msgs/String   a request; the text "stop" never waits for Claude (see below)
Publishes:
    agent/reply     std_msgs/String   Claude's short answer to the last request (latched)
    agent/status    std_msgs/String   idle | thinking | failed (latched)
    agent/show_map  std_msgs/Empty    after an answer to a request that holds a map word (the bridge sends the picture)
MQTT (cyberwave/twin/{uuid}/command in, .../event out):
    text, stop      commands; events agent_reply, agent_status (also every 10 s), command_result
Services (std_srvs/Trigger):
    agent/stop      end the running request, forget the queue and stop the robot with the skill's `stop`

Parameters:
    claude            Claude Code executable ('' = $CLAUDE_BIN, then PATH, then ~/.local/bin, ~/.claude/local)
    skill_dir         folder of the ROS 2 skill ('' = $ROS2_SKILL_DIR, then the first folder of
                      ~/.claude/skills that holds skill_cli)
    skill_cli         the skill's command line program, relative to skill_dir (scripts/ros2_cli.py)
    stop_words        requests that stop the robot at once, without Claude (stop, halt, ...)
    model             Claude model ('' = the default)
    max_budget_usd    spend limit of one request (1.0)
    timeout_s         seconds before a request is ended (300)
    keep_session      continue one conversation between requests (true)
    max_queue         requests that wait while one runs (3)
    instructions      text added to the system prompt
    stack_launch      how to start the robot stack, "<package> <file> [args]" ($CYBERWAVE_STACK_LAUNCH)
    map_words         words that make a request ask for the map picture (['map'], any case)
    mqtt              use the twin's MQTT topics when the Cyberwave variables are set (true)
    accept_sources    command source types obeyed (['tele', 'sim_tele'])
    source_type       source type of the events (edge)
"""
import glob
import json
import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
INSTRUCTIONS = (
    'You control a robot with its ROS 2 skill. The request comes from speech or a text box and can contain '
    'recognition errors. Do the task with the skill, check the result, then answer in at most two short '
    'sentences that a speaker can read aloud. Never turn off a safety check. If a request is unsafe or '
    'unclear, say so in one sentence and do not move the robot. Start every skill command with python3 and the '
    'full CLI path. You may join several commands with ; or &&. Use no variables and no pipes.')
MAX_TEXT = 2000    # characters of one spoken or typed request
STOP_WORDS = ('stop', 'halt', 'freeze', 'emergency stop', 'cancel')
SKILL_CLI = 'scripts/ros2_cli.py'
STOP_REPLY_GAP = 2.0    # s in which a repeated stop gets no second answer


def text_of(data):
    """The request in a `text` command: data.text (or text), trimmed; '' when there is none."""
    body = data.get('data') if isinstance(data.get('data'), dict) else data
    text = body.get('text')
    return text.strip()[:MAX_TEXT] if isinstance(text, str) else ''


def asks_for_map(text, words):
    """Whether the request holds one of the *words* (whole word, any case): then it gets the map picture."""
    return any(re.search(r'\b' + re.escape(w) + r'\b', text, re.I) for w in words if w)


def is_stop(text, words=STOP_WORDS):
    """A request that must act at once, without a model: only the stop words, whatever the case and marks."""
    return re.sub(r'[^\w ]', '', text.casefold()).strip() in {w.casefold() for w in words}


def find_claude(configured='', environ=os.environ, home=os.path.expanduser('~')):
    """The Claude Code executable: the parameter, $CLAUDE_BIN, PATH, the usual user folders, the newest VS Code extension."""
    for candidate in (configured, environ.get('CLAUDE_BIN', '')):
        if candidate:
            return os.path.expanduser(candidate)
    found = shutil.which('claude')
    if found:
        return found
    for path in (os.path.join(home, '.local', 'bin', 'claude'), os.path.join(home, '.claude', 'local', 'claude')):
        if os.access(path, os.X_OK):
            return path
    bundled = [path for path in glob.glob(os.path.join(home, '.vscode*', 'extensions', 'anthropic.claude-code-*',
                                                       'resources', 'native-binary', 'claude')) if os.access(path, os.X_OK)]
    if bundled:   # its folder name has the version, and changes at every update
        return max(bundled, key=lambda path: [int(n) for n in re.findall(r'claude-code-(\d+)\.(\d+)\.(\d+)', path)[0]])
    return 'claude'


def find_skill(configured='', cli=SKILL_CLI, environ=os.environ, home=os.path.expanduser('~')):
    """The folder of the ROS 2 skill: the parameter, $ROS2_SKILL_DIR, else the first skill folder with *cli*; '' if none."""
    for candidate in (configured, environ.get('ROS2_SKILL_DIR', '')):
        if candidate:
            return os.path.expanduser(candidate)
    found = sorted(glob.glob(os.path.join(home, '.claude', 'skills', '*', cli)))
    return os.path.dirname(os.path.dirname(found[0])) if found else ''


def with_stack_launch(instructions, stack_launch, environ=os.environ):
    """The instructions, plus how to start this robot's stack when the settings say so."""
    if not stack_launch.strip():
        return instructions
    settings = os.path.expanduser(environ.get('CYBERWAVE_BRIDGE_ENV', '~/.config/cyberwave.env'))
    return (f'{instructions} When the robot stack is down and the request needs it, start it with the skill command '
            f'launch new {stack_launch.strip()} --env-file {settings} --purpose operate.')


def build_command(claude, skill_dir, prompt, session, resume, model='', budget=1.0, instructions=INSTRUCTIONS,
                  cli_path=SKILL_CLI):
    """The argument list of one request. Only the skill's CLI and the skill's own files can be used."""
    cli = os.path.join(skill_dir, cli_path)
    command = [claude, '-p', prompt, '--output-format', 'json',
               '--tools', 'Bash,Read,Skill',
               '--allowedTools', f'Bash(python3 {cli}:*)', f'Read({skill_dir}/**)', 'Skill',
               '--permission-mode', 'dontAsk',          # anything not allowed is refused, never asked
               '--strict-mcp-config', '--setting-sources', 'user',
               '--max-budget-usd', str(budget),
               '--append-system-prompt', instructions]
    command += ['--resume', session] if resume else ['--session-id', session]
    if model:
        command += ['--model', model]
    return command


def parse_reply(stdout):
    """(text, ok) from the JSON of `claude -p --output-format json`."""
    try:
        data = json.loads(stdout)
    except ValueError:
        return (stdout.strip()[-500:] or 'no answer'), False
    if isinstance(data, list):   # a stream of messages: the last one is the result
        data = next((m for m in reversed(data) if isinstance(m, dict) and m.get('type') == 'result'), {})
    text = str(data.get('result') or '').strip()
    return (text or 'no answer'), bool(text) and not data.get('is_error')


class AgentNode(Node):
    _said_stopped = -STOP_REPLY_GAP   # time of the last 'Stopped.'

    def __init__(self):
        super().__init__('agent_node')
        for name, value in (('claude', ''), ('skill_dir', ''), ('skill_cli', SKILL_CLI), ('stop_words', list(STOP_WORDS)),
                            ('model', ''),
                            ('max_budget_usd', 1.0), ('timeout_s', 300.0), ('keep_session', True),
                            ('max_queue', 3), ('instructions', INSTRUCTIONS), ('mqtt', True),
                            ('stack_launch', os.environ.get('CYBERWAVE_STACK_LAUNCH', '')), ('map_words', ['map']),
                            ('accept_sources', ['tele', 'sim_tele']), ('source_type', 'edge')):
            self.declare_parameter(name, value)
        self._cli_path = self.get_parameter('skill_cli').value
        self._skill = find_skill(self.get_parameter('skill_dir').value, self._cli_path)
        if not self._skill:
            self.get_logger().error('no ROS 2 skill found: set skill_dir or $ROS2_SKILL_DIR')
        self._claude = find_claude(self.get_parameter('claude').value)
        self._session, self._started = str(uuid.uuid4()), False
        self._requests = queue.Queue()
        self._process = None
        self._cancelled = threading.Event()
        self._lock = threading.Lock()
        self._reply = self.create_publisher(String, 'agent/reply', LATCHED)
        self._status = self.create_publisher(String, 'agent/status', LATCHED)
        self._show_map = self.create_publisher(Empty, 'agent/show_map', 10)
        self.create_subscription(String, 'agent/prompt', self._on_prompt, 10)
        self.create_service(Trigger, 'agent/stop', self._on_stop_service)
        self._state = 'idle'
        self._cw, self._topic = None, ''
        self._connect()
        self._set_status('idle')
        self.create_timer(10.0, lambda: self._event('agent_status', {'state': self._state}))
        threading.Thread(target=self._work, daemon=True).start()
        self.get_logger().info(f'ready; Claude is {self._claude}, skill is {self._skill}')

    def _connect(self):
        """Join the twin's MQTT topics when the Cyberwave variables are set."""
        uuid_ = os.environ.get('CYBERWAVE_TWIN_UUID', '')
        if not (self.get_parameter('mqtt').value and uuid_ and os.environ.get('CYBERWAVE_API_KEY')):
            return
        try:
            from cyberwave import Cyberwave   # a pip package, so not needed by the rest of the workspace
            self._cw = Cyberwave(source_type=self.get_parameter('source_type').value)
            self._cw.mqtt.connect()
            self._topic = f'{self._cw.mqtt.topic_prefix}cyberwave/twin/{uuid_}'
            self._cw.mqtt.subscribe(f'{self._topic}/command', self._on_command)
        except Exception as error:   # the ROS topics still work
            self._cw = None
            self.get_logger().error(f'no MQTT: {error}')
            return
        self.get_logger().info(f'listening to the commands of twin {uuid_}')

    def _event(self, event_type, data):
        if self._cw is None:
            return
        try:
            self._cw.mqtt.publish(f'{self._topic}/event', {
                'source_type': self.get_parameter('source_type').value, 'timestamp': time.time(),
                'event_type': event_type, 'source': 'edge_node', 'data': data})
        except Exception as error:
            self.get_logger().warning(f'event {event_type} not sent: {error}', throttle_duration_sec=60.0)

    def _on_command(self, data):
        """A command of the twin: only `text` and `stop`; the bridge handles the others."""
        if not isinstance(data, dict) or data.get('source_type') not in self.get_parameter('accept_sources').value:
            return
        command = data.get('command')
        if command == 'text':
            text = text_of(data)
            if text:
                self._handle(text)
            self._event('command_result', {'command': 'text', 'success': bool(text),
                                           'message': 'sent to agent_node' if text else 'no text in the command'})
        elif command == 'stop':
            self._stop_and_say()

    def _set_status(self, state):
        self._state = state
        self._status.publish(String(data=state))
        self._event('agent_status', {'state': state})

    def _say(self, text):
        self._reply.publish(String(data=text))
        self._event('agent_reply', {'text': text})

    def _on_prompt(self, message):
        self._handle(message.data.strip())

    def _handle(self, text):
        if not text:
            return
        if is_stop(text, self.get_parameter('stop_words').value):
            self._stop_and_say()
            return
        if self._requests.qsize() >= int(self.get_parameter('max_queue').value):
            self._say('Too many requests are waiting. Say stop to clear them.')
            return
        self._requests.put(text)

    def _on_stop_service(self, request, response):
        self._stop_and_say()
        response.success, response.message = True, 'stopped'
        return response

    def _stop_and_say(self):
        """Stop every time, but answer once: one stop can arrive by MQTT and again from the bridge."""
        self._stop_everything()
        now = time.monotonic()
        if now - self._said_stopped > STOP_REPLY_GAP:
            self._said_stopped = now
            self._say('Stopped.')

    def _stop_everything(self):
        """End the request that runs, drop the queue, then zero the velocity with the skill (never waits for Claude)."""
        self._cancelled.set()
        while not self._requests.empty():
            try:
                self._requests.get_nowait()
            except queue.Empty:
                break
        with self._lock:
            process = self._process
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        cli = os.path.join(self._skill, self._cli_path)
        try:
            subprocess.Popen([sys.executable, cli, 'stop'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        except OSError as error:
            self.get_logger().error(f'cannot run the skill stop: {error}')

    def _work(self):
        while rclpy.ok():
            try:
                text = self._requests.get(timeout=0.5)
            except queue.Empty:
                continue
            self._cancelled.clear()
            self._set_status('thinking')
            answer, ok = self._ask(text)
            self._set_status('idle' if ok or self._cancelled.is_set() else 'failed')
            if not self._cancelled.is_set():
                self._say(answer)
                if ok and asks_for_map(text, self.get_parameter('map_words').value):
                    self._show_map.publish(Empty())

    def _ask(self, text):
        keep = bool(self.get_parameter('keep_session').value)
        session = self._session if keep else str(uuid.uuid4())
        command = build_command(find_claude(self.get_parameter('claude').value), self._skill, text, session, keep and self._started,
                                str(self.get_parameter('model').value),
                                float(self.get_parameter('max_budget_usd').value),
                                with_stack_launch(str(self.get_parameter('instructions').value), str(self.get_parameter('stack_launch').value)),
                                self._cli_path)
        self.get_logger().info(f'request: {text}')
        try:
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                       stdin=subprocess.DEVNULL, start_new_session=True)
        except OSError as error:
            return f'Cannot start Claude: {error}', False
        with self._lock:
            self._process = process
        try:
            out, err = process.communicate(timeout=float(self.get_parameter('timeout_s').value))
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate()
            return 'The request took too long and was ended.', False
        finally:
            with self._lock:
                self._process = None
        answer, ok = parse_reply(out)
        if ok:
            self._started = True
        elif keep and self._started and not self._cancelled.is_set():
            self._session, self._started = str(uuid.uuid4()), False   # a lost conversation starts again next time
        if not ok and not self._cancelled.is_set():
            self.get_logger().warning(f'request failed: {(err or out).strip()[-300:]}')
        return answer, ok


def main(args=None):
    rclpy.init(args=args)
    node = AgentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
