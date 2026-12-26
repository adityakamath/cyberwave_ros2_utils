# cyberwave_ros2_utils

**Talk to a ROS 2 robot, and watch what it does in its Cyberwave digital twin.**

A submission for the [Cyberwave Builders Program](https://cyberwave.com/builders), Cohort 3.

You type "explore and map the room" in a chat window. An AI agent uses [ros2-skill](https://github.com/adityakamath/ros2-skill)
to start the robot and drive it. The robot's pose, laser, costmaps and map appear in the Cyberwave environment.
All of this runs on one Raspberry Pi 5. The robot can be a Waveshare UGV Beast or a MuJoCo simulation of it.

![The Cyberwave 3D view with the simulated room, the robot, the laser points and the costmaps](docs/images/cyberwave-3d.png)

## Demo

[![The robot explores the room and builds a map. Click for the full demo video.](docs/images/explore.gif)](docs/video/demo.mp4)

[Watch the demo video](docs/video/demo.mp4) (2:53, no sound). The GIF shows the exploration at 24x speed.

## Run it

The room, the robot twin and the LiDAR twin are in a public Cyberwave environment:
**[WaveShare UGV Explorer](https://cyberwave.com/adityas-workspace-4/envs/waveshare-ugv-beast-with-a-lidar-and-a-depth-camera-autonomo)**

You can look at it without an account. The link does not start the robot: the robot software and the simulation run on
your own Raspberry Pi, and they need your own copy of the environment.

1. Open the link and sign in to Cyberwave.
2. Select **File → Make a copy**. The copy goes to your workspace, with all of its twins.
3. In your copy, copy the UUID of the Waveshare UGV Beast twin and create an API key.
4. Install the software on the Raspberry Pi ([step 3](#3-install-the-software)).
5. Put the API key and the twin UUID in the settings file ([step 4](#4-prepare-cyberwave)).
6. Install and start the services ([step 5](#5-run-it-in-simulation)).
7. Open `http://<robot-ip>:8765` and type "explore and map the room, then return to the start".
8. In your copy, select **Simulate** at the top of the view. The robot moves in this view, not in **Edit**. Show the map
   layers with the eye and pin controls.

## What it does

- Takes requests in plain language: "map the room", "move 1 m forward", "where are you?"
- Starts the robot software when a request needs it.
- Stops at once when you say "stop". Stop words do not go to the model.
- Shows the robot, the laser scan, the Nav2 costmaps and the map in Cyberwave.
- Sends a map picture to the chat, with the robot position and heading.
- Uploads the SLAM map to the Cyberwave environment, where you can download it.
- Simulates the room and the furniture that you place in Cyberwave.

![The Nav2 costmaps around the furniture, in Cyberwave](docs/images/cyberwave-costmap.png)

## In the chat

The agent maps the room, returns to its start and reports what went wrong on the way:

![Chat: the agent reports a saved 37 square metre map and shows it](docs/images/chat-map.png)

It also drives measured distances and answers questions about the robot:

![Chat: a 1 m drive, the ROS 2 topics and sensors, and a camera image description](docs/images/chat-questions.png)

Ask it to drive back to the origin, and it does (6x speed):

![The robot drives back to the origin in the Cyberwave view](docs/images/return.gif)

## How it works

```mermaid
flowchart LR
    U(["Browser"]) <--> CH["agent_chat"]
    subgraph CW["Cyberwave"]
        MQ["MQTT"]
        TW["Twin, environment and maps"]
    end
    subgraph PI["Raspberry Pi 5"]
        AG["agent_node"] --> CL["Claude Code<br/>+ ros2-skill"]
        CL --> ST["ugv_beast_ros2<br/>Nav2, SLAM, EKF"]
        SIM["MuJoCo<br/>or the real robot"] <--> ST
        ST --> BR["cyberwave_bridge<br/>costmap_overlay"]
    end
    CH <--> MQ
    MQ <--> AG
    BR <--> MQ
    BR --> TW
    TW -.->|"room"| SIM
```

One request:

```mermaid
sequenceDiagram
    actor User
    participant Chat
    participant Agent as agent_node
    participant Claude as Claude + ros2-skill
    participant Robot as ROS 2 stack
    User->>Chat: "explore and map the room"
    Chat->>Agent: MQTT "text" command
    Agent->>Claude: run the request
    Claude->>Robot: launch, then explore
    Robot-->>Chat: map picture (through the bridge)
    Claude-->>Agent: answer
    Agent-->>Chat: MQTT "agent_reply" event
```

Claude can run only the skill's command line tool. It cannot run other shell commands or edit files.

## What this experiment showed about ros2-skill

[ros2-skill](https://github.com/adityakamath/ros2-skill) lets an AI agent operate a ROS 2 robot through one command line tool.
This project tests it unattended: the agent gets one sentence from a chat window and must finish the job.

We ran 16 prompts in the simulation. **12 passed, 4 passed with problems and none failed.**

- The robot profile gave the agent the topics, limits and frames without live discovery.
- Closed-loop moves and the obstacle stop made short requests repeatable. "Move 1 m" moved 1.00 m.
- The skill's `explore` command mapped as much as our custom explorer, so we removed the explorer.

The runs also found faults that are now fixed in the skill:

| Fault | Fix |
| --- | --- |
| A geofence was checked on only one command path | It now applies to every motion |
| A mission "pause" did not stop the robot | Pause cancels the goal |
| An old behavior tree could run again | Each tree gets a new file name |
| A tracked robot was called "legged" because of a word in a code comment | Source text alone no longer decides the robot type |
| A profile rescan could match no package, and then refused all moves | It scans the whole workspace instead |

The lesson: an agent is as reliable as the checks in its tools. A command that returns "success" is not proof.

## Reproduce it

### 1. What you need

- A Raspberry Pi 5 (4 GB or more, with swap) with Ubuntu.
- A Cyberwave account with an API key.
- Claude Code with a signed-in account. Requests use your plan or API credits.
- For the real robot only: a Waveshare UGV Beast and a D500 LiDAR.

### 2. Install the D500 LiDAR (real robot only)

Follow the Waveshare documentation for the [UGV Beast](https://www.waveshare.com/wiki/UGV_Beast) and the
[D500 LiDAR kit](https://www.waveshare.com/wiki/D500_LiDAR_Kit).

`ugv_beast_ros2` expects the LiDAR on `/dev/ttyACM0`. If yours appears under another name, change `port_name` in
`beast_bringup/config/laser.yaml`.

### 3. Install the software

Install your ROS 2 distribution. Then create a ROS 2 workspace and put your robot's ROS 2 packages in it.
This project uses ROS 2 Lyrical and [ugv_beast_ros2](https://github.com/adityakamath/ugv_beast_ros2):

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone --recurse-submodules https://github.com/adityakamath/ugv_beast_ros2.git
```

`cyberwave_ros2_utils` must also be in the `ros2_ws/src` folder:

```bash
git clone https://github.com/adityakamath/cyberwave_ros2_utils.git
```

Go to the workspace root, install the dependencies and build:

```bash
source /opt/ros/lyrical/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
pip3 install --user --break-system-packages cyberwave==0.7.6
pip3 install --user --break-system-packages -r src/ugv_beast_ros2/beast_mujoco/requirements.txt
colcon build --symlink-install
```

Source the ROS 2 distribution and the local install before you work:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
```

Install `tmux`, Claude Code and the skill:

```bash
sudo apt install tmux
curl -fsSL https://claude.ai/install.sh | bash
claude                       # sign in once, then exit
git clone https://github.com/adityakamath/ros2-skill ~/.claude/skills/ros2-skill
```

### 4. Prepare Cyberwave

To use the public environment, [make a copy](#run-it) and do steps 4 and 5 of this list. To make your own room:

1. Create an environment. Build a room from basic shapes: walls, boxes and tables. You can also add fixed furniture from the catalog.
2. Add a UGV Beast twin. Put it where the robot starts.
3. In the environment editor, generate the scene map (Maps, Generate from scene) for the twin. Cyberwave needs it to place other maps.
4. Create an API key and copy the twin UUID.
5. Create a settings file that only you can read:

   ```bash
   mkdir -p ~/.config && install -m 600 /dev/null ~/.config/cyberwave.env
   nano ~/.config/cyberwave.env
   ```

   ```bash
   CYBERWAVE_API_KEY=your-key
   CYBERWAVE_TWIN_UUID=your-twin-uuid
   CYBERWAVE_STACK_LAUNCH="beast_bringup beast.launch.py sim:=true mission:=map scene:=cyberwave"
   ```

Do not put this file in a repository.

The simulation builds its world from this environment:

| The room in Cyberwave | The same room in MuJoCo |
| --- | --- |
| ![The room in Cyberwave, seen from above](docs/images/cyberwave-room-top.png) | ![The same room in the MuJoCo simulation](docs/images/sim-room.png) |

### 5. Run it in simulation

![The simulated UGV Beast](docs/images/sim-robot.png)

Install the three services. They start the chat, the agent and the bridge at boot:

```bash
cd ~/ros2_ws/src/cyberwave_ros2_utils
for name in agent chat bridge; do
  sed -e "s|@USER@|$USER|" -e "s|@ROS_DISTRO@|lyrical|" -e "s|@WORKSPACE@|$HOME/ros2_ws|" \
      -e "s|@ENV_FILE@|$HOME/.config/cyberwave.env|" -e "s|@DOMAIN@|0|" -e "s|@RMW@|${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}|" \
      service/cyberwave-$name.service | sudo tee /etc/systemd/system/cyberwave-$name.service >/dev/null
done
sudo systemctl daemon-reload
sudo systemctl enable --now cyberwave-agent cyberwave-chat cyberwave-bridge
```

Open the chat:

- On the robot: `http://127.0.0.1:8765`
- From a device on the same network: `http://<robot-ip>:8765`

The page has no key. Use it only on a network that you trust.

Then ask, for example:

- "Explore and map the room, then return to the start."
- "Move 1 meter forward."
- "Where are you, and what is around you?"
- "Show me the map."
- "Stop."

The agent starts the simulation by itself. The bridge then starts with it.
At the first start, the position of the twin in Cyberwave becomes the origin of the robot's map. It is saved and used again.
To set a new origin, move the twin and delete `~/.config/cyberwave_anchor.json`.

In the Cyberwave 3D view, select **Simulate** (**Live** for the real robot), then show the map layers with the eye and
pin controls.

### 6. Run it on the real robot

Change one line in the settings file, then restart the agent:

```bash
CYBERWAVE_STACK_LAUNCH="beast_bringup beast.launch.py mission:=map"
```

Run this bridge instead of the Cyberwave robot driver, not next to it.

## Future scope

The next step is to control the robot by voice. We will build a voice agent on Cyberwave's browser-based platform and
deploy it to an edge device. It will convert speech to text and send the text to Claude by MQTT. This replaces the chat window.

The UGV Beast has a microphone, so we expect it to be the edge device. The robot side needs no change: the agent already
accepts the MQTT `text` command from any client.

```mermaid
flowchart LR
    M(["Microphone on the<br/>UGV Beast"]) --> V["Cyberwave voice agent<br/>speech to text"] -->|"MQTT text"| A["agent_node<br/>Claude + ros2-skill"]
```

## Status and limits

| Item | State |
| --- | --- |
| Chat, agent, mapping and moves in simulation | Works |
| Pose, maps and costmaps in Cyberwave | Works |
| Laser in the 3D view | Works. It moves with the robot |
| Stack start from the chat, and the automatic map origin | Works. Not yet tested after a reboot |
| Real UGV Beast | Not yet run with this stack |

This software drives a real robot with motors. It is not safety-rated. Keep a person near the robot, with a way to cut power.

## Reference

| Node | What it does |
| --- | --- |
| `agent_chat` | Chat page |
| `agent_node` | Runs a request with Claude and ros2-skill |
| `cyberwave_bridge` | Sends pose, laser and map to Cyberwave, and takes commands from the twin |
| `costmap_overlay` | Draws the Nav2 costmaps in the environment |
| `bridge_supervisor` | Starts and stops the bridge with the robot software |

Any MQTT client can drive the agent. Publish to `cyberwave/twin/<twin uuid>/command`:

```json
{"source_type": "tele", "command": "text", "data": {"text": "where are you?"}, "timestamp": 0}
```

The answer arrives as an `agent_reply` event on `cyberwave/twin/<twin uuid>/event`.

Tests: `python3 -m pytest -q src/cyberwave_ros2_utils/test` from the built workspace.

## Related projects

- [ugv_beast_ros2](https://github.com/adityakamath/ugv_beast_ros2): the ROS 2 stack and the MuJoCo simulation of the UGV Beast.
- [ros2-skill](https://github.com/adityakamath/ros2-skill): the Agent Skill that operates the robot.
- [Cyberwave](https://cyberwave.com): digital twin, environment, maps and MQTT.

## License

Apache License 2.0. See [LICENSE](LICENSE).
