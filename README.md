# xsens_mvn_client_ros2

[![Build](https://github.com/horus-arch/xsens_mvn_client_ros2/actions/workflows/build.yml/badge.svg)](https://github.com/horus-arch/xsens_mvn_client_ros2/actions/workflows/build.yml)
[![Test](https://github.com/horus-arch/xsens_mvn_client_ros2/actions/workflows/test.yml/badge.svg)](https://github.com/horus-arch/xsens_mvn_client_ros2/actions/workflows/test.yml)
[![Lint](https://github.com/horus-arch/xsens_mvn_client_ros2/actions/workflows/lint.yml/badge.svg)](https://github.com/horus-arch/xsens_mvn_client_ros2/actions/workflows/lint.yml)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

ROS 2 node for the **Xsens motion capture suit**, through its software MVN. It uses the library [xsens_mvn_client](https://github.com/horus-arch/xsens_mvn_client) and the messages of [human_msgs](https://github.com/horus-arch/human_msgs).

<p align="center">
  <img src="docs/images/mvn_suit.png" width="420" alt="The case with the sensors of the suit">
</p>

## Features

- Pose, velocity and acceleration of the 23 body segments
- Three angles for each of the 22 joints, as `sensor_msgs/JointState`
- Center of mass
- Sensors of the suit
- Messages as soon as the data arrives
- Trigger service: a marker in the recording of MVN
- Live suit or playback
- Critical and optional kinds of data
- Rate on `/diagnostics`
- Lifecycle node

The node does not offer everything that the library [xsens_mvn_client](https://github.com/horus-arch/xsens_mvn_client) can do, for example the fingers, the ergonomic angles, the points on the body, and start and stop of a recording. That is out of the scope of this package, but [contributions](#contributing) are welcome.

## Architecture

The node is a lifecycle node, and only wraps the library: that does the connection and all calculations. The library calls the node on its own thread, and the data is published there.

```mermaid
flowchart LR
    mvn(["MVN<br/>on Windows"])
    config["config/xsens_mvn.yaml"]
    service(["~/send_trigger"])

    subgraph node["xsens_mvn, a lifecycle node"]
        lifecycle["<b>XsensMvnNode</b><br/>steps of the lifecycle<br/>and the service"]
        client["<b>xsens_mvn_client</b><br/>network · names and signs<br/>time · report"]
        publisher["<b>DataPublisher</b><br/>values to messages"]
        diagnostics["<b>diagnostics</b><br/>report to words"]
        lifecycle --> client
        client -->|"each kind of data"| publisher
        client -->|"report"| diagnostics
    end

    config -->|"parameters"| lifecycle
    service --> lifecycle
    mvn -->|"stream"| client
    client -->|"marker"| mvn
    publisher --> data(["~/segments<br/>~/joint_states<br/>~/center_of_mass<br/>~/inertial"])
    diagnostics --> state(["/diagnostics"])
```

## The folder

| Folder | What goes in |
|---|---|
| `include/xsens_mvn_client_ros2/`, `src/` | the node |
| `parameters/` | [the declaration of all parameters](parameters/xsens_mvn_parameters.yaml) |
| `config/` | the parameter file to copy and change |
| `launch/` | the launch file, which is also the example |
| `test/` | the tests, without and with MVN |
| `docs/` | the pictures |

## Requirements

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [xsens_mvn_client](https://github.com/horus-arch/xsens_mvn_client#requirements)
- [human_msgs](https://github.com/horus-arch/human_msgs)

## Build

In the `src` folder of a workspace:

```bash
vcs import . < xsens_mvn_client_ros2/xsens_mvn_client_ros2.repos
```

In the workspace:

```bash
rosdep install --from-paths src --ignore-src -y
```

```bash
colcon build --packages-up-to xsens_mvn_client_ros2
```

After this first build, there are short commands in the folder of this package, with the workspace sourced: `make build`, `make test`, and `make` alone shows all of them.

## Usage

1. Put both computers in the same network, and let MVN stream to this one: [how to switch it on](https://github.com/horus-arch/xsens_mvn_client#usage). MVN connects to the node, so there is no parameter for its address. With the default parameters the node needs **Linear Segment Kinematics**, **Angular Segment Kinematics**, **Joint Angles** and **Center of Mass**.
2. Start the node:

```bash
ros2 launch xsens_mvn_client_ros2 xsens_mvn.launch.py
```

3. Look at the data:

```bash
ros2 topic echo /sensors/xsens_mvn/joint_states
```

With your own parameters, copy [the parameter file](config/xsens_mvn.yaml), change the copy, and add `config:=$HOME/my_mvn.yaml`.

The launch file does the first two steps of the lifecycle by itself:

| Step | What the node does |
|---|---|
| `configure` | reads the parameters, listens, and waits until MVN sends all that is published |
| `activate` | turns the data on |
| `deactivate` | turns the data off; MVN goes on sending |
| `cleanup` | stops to listen |

When a step fails, the log says what to do, also what to switch on in MVN. Then try it again, here for `configure`:

```bash
ros2 lifecycle set /sensors/xsens_mvn configure
```

The log also says when a warning begins and when it is over, for example that too little data arrives. `/diagnostics` shows how it is now.

### When something is lost

A kind of data that does not come for `lost_timeout` is lost. So is all of it in a pause of MVN, or when the network is gone. With one sensor of the suit off, MVN stops the data of the whole suit too.

What happens then depends on `critical`:

| A kind of data that is lost | What the node does |
|---|---|
| critical | goes through `on_error` to `unconfigured`, and stays there. `configure` and `activate` connect again |
| not critical | warns in the log and on `/diagnostics`; the rest goes on. When nothing is left, it goes to `unconfigured` too |

`critical` is `[all]`, `[none]`, or some of `segments`, `joint_angles`, `center_of_mass` and `sensors`, as far as they are published. To go on after a pause, set `lost_timeout` longer than the pause: the data comes back by itself.

### Parameters

The most important ones. All of them are in [the parameter file](config/xsens_mvn.yaml), with their explanation: check it before the first start. The node reads them in the step `configure`.

| Parameter | Description |
|---|---|
| `port` | the one typed in the Network Streamer of MVN |
| `character` | which person, when MVN streams several |
| `critical` | what must come: `[all]`, `[none]`, or some of `segments`, `joint_angles`, `center_of_mass` and `sensors` |
| `lost_timeout` | after so many seconds without data it is lost |
| `time_source` | the time of the messages: `estimate`, when it was measured, or `arrival`, when it arrived |
| `diagnostics_period` | seconds between two messages on `/diagnostics`. A loss is looked for at the same time |
| `publish_segments`, `publish_joint_states`, `publish_center_of_mass`, `publish_inertial` | what is published. It must be on in MVN too |
| `frame` | name of the fixed frame of MVN, z up |
| `magnetic_unit` | only for `~/inertial`: what 1 of the magnetometer is, in T. With 0 the magnetic field is `NaN` |
| `remote_port`, `remote_address` | the Remote Control of MVN, for `~/send_trigger` |

### Rates

The highest rate depends on the suit and on what the person wears:

| Suit configuration in MVN | Sensors | Xsens Awinda | Xsens Link |
|---|---|---|---|
| Full Body | 17 | 60 Hz | 240 Hz |
| Full Body no hands | 15 | 60 Hz | 240 Hz |
| Upper Body | 11 | 60 Hz | 240 Hz |
| Upper Body no hands | 9 | 100 Hz | 240 Hz |
| Lower Body with Sternum | 8 | 100 Hz | 240 Hz |
| Lower Body | 7 | 100 Hz | 240 Hz |

The rate is chosen in MVN, not here. The numbers are from the [manual of MVN](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_User_Manual.pdf). `/diagnostics` shows the rate that really arrives.

### Topics

| Topic | Description |
|---|---|
| `~/segments` | pose, velocity and acceleration of each segment, in the fixed frame |
| `~/joint_states` | the joint angles, as `right_knee_sagittal`; one that is missing is left out |
| `~/center_of_mass` | position, velocity and acceleration of the center of mass |
| `~/inertial` | what each sensor of the suit measures. Only with `publish_inertial` |
| `/diagnostics` | how each kind of data comes, each `diagnostics_period` while the data is on |

The time in a message is that of the measurement, the same for all topics of one moment. With `time_source: arrival` it is when the data arrived.

The names, the axes and the signs: see [xsens_mvn_client](https://github.com/horus-arch/xsens_mvn_client#axes-and-units). The node publishes no transforms.

### Services

| Service | When | Description |
|---|---|---|
| `~/send_trigger` | after `configure`, while MVN records | puts a marker into the recording that MVN makes. Its text has the time of ROS, so the two recordings can be laid on each other |

```bash
ros2 service call /sensors/xsens_mvn/send_trigger std_srvs/srv/Trigger
```

It needs the **Remote Control** in the preferences of MVN.

> [!IMPORTANT]
> - **The suit is calibrated in MVN.** No program can start that, so there is no service for it.
> - **Several persons:** start one node for each, with its own `name:=` for the launch file, and its own `port` and `character`.

What to do with an error of MVN: see [xsens_mvn_client](https://github.com/horus-arch/xsens_mvn_client#when-something-goes-wrong).

## Tests

The unit tests need no device: a small fake stream simulates the behavior of a real MVN.

| Tests | Needs | What they check |
|---|---|---|
| Unit | nothing | parameters, messages, lifecycle and diagnostics |
| Feature | MVN | lifecycle, topics and the service |
| Performance | MVN | rate, jitter, and the latency of each layer |

The unit tests:

```bash
make test
```

For the other two, let MVN stream: a recording that plays in a loop is enough. They start the node themselves. With your own parameters, add `--ros-args --params-file $HOME/my_mvn.yaml` at the end.

```bash
ros2 run xsens_mvn_client_ros2 feature_test
```

```bash
ros2 run xsens_mvn_client_ros2 performance_test --seconds 60
```

The performance test prints its results, and saves them with all values in `performance_results/`. A failed limit is not always a fault of the software: the network or a busy computer can cause it too.

## Documentation

- **The stream and its values:** [xsens_mvn_client](https://github.com/horus-arch/xsens_mvn_client), with the [manual of Xsens](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_real-time_network_streaming_protocol_specification.pdf)
- **The messages:** [human_msgs](https://github.com/horus-arch/human_msgs)

## Contributing

- Install the tools once, and the checks at each commit once in your clone:

```bash
sudo apt install make clang-format clang-tidy cppcheck pre-commit
```

```bash
pre-commit install
```

- `make format` corrects the format. `make check` runs everything quick: do it before a push.
- Only the unit tests run on GitHub. Before a pull request, run the feature and performance tests with MVN.
- A new feature needs a test.

## License

MIT, see [LICENSE](LICENSE).
