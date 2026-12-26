# The match window

`./b match` opens NUSim with control panels in the window and starts the robot software for you: one NUbots
process per robot, each in its own container, each driving its own robot. You choose a mode, the teams and how the
robots perceive the world from the window; nothing has to be edited by hand.

It builds on three pieces of other people's work, which it needs:

- **Refereed matches with independent robots** (`sim/match`, `module::MatchReferee`, `tools/match.py`): every robot
  has its own controller, sensors, camera and DDS domain, and an automatic referee runs the game.
- **The built-in GameController** (`module::Referee`): the official GameController's rules, operated by hand.
- **Ground truth topics** (`rt/nusim/gt/robot`, `rt/nusim/gt/ball`): where a robot and the ball really are.

## Setting up

Linux only. Do this once.

1. Build [NUbots](https://github.com/NUbots/NUbots) `main`, which has the K1 code (NUbots_K1 is merged into it):

   ```bash
   cd ~/NUbots
   ./b target generic   # the docker image, <you>/nubots:generic, with the Booster SDK
   ./b configure
   ./b build            # bin/nusim/robocup is the role games run
   ```

   The window runs `nusim/robocup` for games, and any role you pick in the Testing Room. If `./b configure` fails
   with `The current CMakeCache.txt directory /home/booster/build/CMakeCache.txt is different than the directory
   /home/nubots/build`, the build volume is from NUbots' image before the merge. Delete it and configure again:
   `docker volume rm nubots_generic_$USER_build`.
2. Build NUSim: `./b configure`, then `./b build`. The GameController both referees use is built into the docker
   image, at the commit pinned in `mujoco/docker/Dockerfile`. With an image from before that, run
   `./b image`, then `./b configure --clean` and `./b build`.

## Running

```bash
./b match --vision-device cpu                # Game mode, 1 v 1, ground truth (see "Load" for the flag)
./b match --game 2 --vision-device cpu       # two a side (up to three)
./b match --mode testing                     # start in the Testing Room
./b match --mode freeplay                    # start in Free Play
./b match --vision                           # Game mode with vision + localisation instead of ground truth
```

Wait for the robots before pressing **Start Match**: the terminal prints `MatchReferee: online: team 125 player 1`
and so on once each robot's NUbots has started and is listening to the GameController. On a game started before
that, the robots don't move.

Closing the window, or Ctrl+C in the terminal, stops the sim and every robot. Each robot's output is in
`mujoco/build-docker/match/robot<id>/log`. Only one match fits on a machine; a second `./b match` refuses to start
unless you pass `--replace`.

Press **Change** at the top left to open the setup: mode, robots a side, each team's codebase, perception and
field. **Apply and Restart** closes the sim and starts it again, with every robot's software, on the new setup.

## The three modes

### Game

A refereed match. Robots start on the touchlines and wait. **Start Match** is the only button you need:

1. **Ready**: the robots walk on to their kick-off positions.
2. **Set**: called once every robot has stood still for a second (or after 45 s). The ball goes to the centre mark.
3. **Playing**: two seconds later. The clock starts.

After that the automatic referee runs the game. It counts goals, calls throw-ins, corners and goal kicks, and
penalises robots; the Referee box says why each time. Every kick-off after a goal goes through the same Ready, Set,
Playing steps. A robot that lies on the ground for 10 seconds is stood back on the touchline and walks on again.
With one robot a side nobody is goalkeeper; with more, each team's second robot is.

When a goal is given, "GOAL!" comes up in the middle of the window and confetti and fireworks go off from the goal
the ball went in. That happens in any mode with a scoreboard, so a goal awarded by hand in the Testing Room gets it
too. It is only for show, drawn by the window and not part of the physics, and isn't in the browser viewer.

You can't move robots or the ball by hand in this mode. Ground truth is on by default.

### Testing Room

You are the referee. The buttons are decisions for the built-in GameController, and each is enabled only when the
rules allow it; nothing is called automatically.

- **Kick-off**: READY, SET, PLAYING, for the team the rules give the kick-off to.
- **Set plays** (left panel): pick corner kick, goal kick, free kick, throw-in or penalty kick for a team. Play stops.
  Click a highlighted spot on the field to put the ball there. **Resume Play** sends the robots to their positions
  and lets that team take the kick. The ball is free for everyone once it has been kicked, or when you press
  **Ball Free**.
- **Penalise / Release a Robot**: press it, then click a robot. It goes to the touchline; do the same again to let it
  back on. Space pauses the sim, which makes a moving robot easier to click.
- Stop Play, Resume Play, goals, Finish Half, Switch Half, Game Stuck, timeouts and Undo.

Each team picks its own NUbots role. You can move robots and the ball by hand: double-click one for arrows and a
ring, or hold Ctrl and drag it. The browser viewer is served too, at `http://127.0.0.1:8080`, with its stadium and
Village Green venues.

### Free Play

Just the simulator: no referee and no robot software started for you. Choose the field and how many robots, then
run a role yourself from a terminal (`./b run <role>` in NUbots). A GameController running on the network is obeyed
if there is one.

Free Play needs the one-time setup above too, because the Setup panel can switch to the other modes. If it hasn't
been done, `./b match` says what is missing and prints the commands to run.

## Perception: vision or ground truth

- **Vision**: the robots find themselves and the ball with their own camera.
- **Ground truth**: the launcher switches NUbots' `input::NUSimGroundTruth` on for every robot. It takes the robot's
  pose and the ball from NUSim's ground truth topics and stands in for vision and localisation, so behaviour can be
  tested on its own. The role has to include that module.

Vision runs through TensorRT in NUbots' image. That TensorRT is too old for RTX 50-series cards, so on those the
launcher runs the vision model on the CPU instead (`--vision-device gpu` overrides this).

## Load

Every robot runs a full NUbots stack, including the Yolo vision model on every camera frame, which matters even with
ground truth (`nusim/robocup` runs Yolo either way).

- **GPU**: on a robot's first run, TensorRT builds an engine for Yolo, and every robot builds its own at once. On a
  12 GB RTX 3060 four of them took all of its memory and froze the desktop. NUbots caches the engine in `trt_cache/`
  in its build volume, but nothing stops the robots building it together, and its TensorRT options set no workspace
  limit. Until that is fixed, run Yolo on the CPU with `--vision-device cpu`.
- **CPU**: with Yolo on the CPU each robot takes about 2.5 cores. A 2 v 2 on 12 threads runs, slowly; 3 v 3 needs
  more. `cameras_fps` in `mujoco/config/match.yaml` (10) sets how often Yolo runs. If `RTF` in the window drops well
  below 1, use fewer robots.
- **Memory**: about 5 GB of RAM per robot.

## Team communication

NUbots' robots tell their teammates where they are and whether they are going for the ball
(`network::RobotCommunication`): UDP on port `10000 + team number`, so 10125 and 10126 here, and each team hears
only its own. Its config broadcasts to the robot network's address, which a match doesn't have, so NUbots' nusim
config sends to the match network's broadcast address from `NUSIM_BROADCAST`, which reaches every robot in the
match.

To see the messages, give every robot a `RobotCommunication.yaml` with `log_level: DEBUG` through `K1SIM_ROBOT_MOUNTS`
(see [Debugging a robot](#debugging-a-robot)); each robot's log then shows `Message received from teammate ID 2
position: ...`.

## Codebases

The codebases a team can play are `teams:` in [`mujoco/config/match.yaml`](../mujoco/config/match.yaml): NUbots,
Nobody (no player: its robots stand on the touchline), rUNSWift (not set up yet), B-Human and HTWK. Each has its
GameController number there, so the window shows the teams' names.

Another team's code is a fork of it with a `nusim/` directory of its own, built once into an image:

    ./b team install bhuman                 # nusim-bhuman: jpptm/NUSim-B-human, B-Human's 2026 code release
    ./b team install htwk                   # nusim-htwk: jpptm/NUSim-HTWK, HTWK's K1 code (its nusim/README.md)
    ./b team install htwk --source ~/NUSim-HTWK   # a local checkout
    ./b match --game 1 --away-codebase HTWK

`./b match` starts every robot the same way, whichever team's code it runs: on the match network, sharing the sim's
IPC namespace, as the calling user, with `/robot/fastdds.xml` (`FASTRTPS_DEFAULT_PROFILES_FILE`, the port profile for
the robot's DDS domain) and this environment. It holds facts about the match only; each codebase turns them into its
own settings, so the launcher never needs to know a codebase's modules or config files:

| variable | |
|---|---|
| `NUSIM_TEAM`, `NUSIM_PLAYER` | GameController team and player number |
| `NUSIM_ROBOT_ID` | the sim's robot id (its ground truth's, and its camera's) |
| `NUSIM_CAMERA` | its camera segment (`MatchCameras::segment`); `<segment>_depth` is its depth, 16-bit mm |
| `NUSIM_START_POSE` | `x y yaw`: where the sim spawns it, in its team's own field frame (metres, radians) |
| `NUSIM_FIELD` | the field it plays on, one of `simulation.yaml`'s `fields` (a match is always `middle`) |
| `NUSIM_ATTACKS_POSITIVE_X` | `true` if its team attacks the +x goal of the sim's world frame, else `false` |
| `NUSIM_BROADCAST` | the match network's broadcast address, for team messages |
| `NUSIM_GROUND_TRUTH` | `true` to use the sim's ground truth (`rt/nusim/gt/*`) in place of its own perception |
| `NUSIM_VISION_DEVICE` | `cpu` or `gpu`: where to run vision (`--vision-device`) |
| `NUSIM_GDB` | set when `K1SIM_TEAM_GDB` is: run under gdb, if the image has it |

NUbots reads the environment in its own `config/nusim/` files, loaded because its containers are named
`nusim<player_id>`. Another team's fork has a `nusim/run.sh`, its image's entrypoint, that starts the player from it,
writing whatever settings its code reads: B-Human's writes its `settings.cfg`, camera config and setup poses. `K1SIM_<INSTALL>_IMAGE` runs another
image, e.g. `K1SIM_BHUMAN_IMAGE=nusim-bhuman-asan` (`./b team install bhuman --asan`).

With B-Human in a match its robots get `LowState` at 500 Hz, as its motion runs at that rate (`low_state_hz`), and
every other robot the usual 50 Hz (`state_every` in the session's roster). With any team but NUbots, robots aren't
held between phases, as they obey the GameController.

HTWK's detector is the sim's ground truth, seen through its camera; the rest of its vision runs on the camera image.
On the robot it walks with Booster's firmware, which the sim doesn't have, so its fork stands in for it
(`nusim/firmware`: Booster's own K1 walk policy, and a get-up policy) and drives the sim in custom mode.

To add a codebase: its fork with `nusim/Dockerfile` (built with the fork as the context) and `nusim/run.sh`, and an
entry in `teams:` (`install`, `image`, `repo`, `ref`, and `low_state_hz` or `docker` flags if it needs them).

## What NUbots needs

All of these are in NUbots `main`.

- `input::NUSimGroundTruth`, in the `nusim` roles.
- `roles/nusim/robocup.role`: `robocup.role` with the camera, walk, kick and get-up modules swapped for the
  simulator's. Everything that decides what to do is unchanged, including `input::GameController` and
  `network::RobotCommunication`.
- Two settings in `Soccer.yaml`, both off for the real robot and on for the nusim platform
  (`module/purpose/Soccer/data/config/nusim/Soccer.yaml`):
  - `firmware_soccer_mode: false`: the simulator has no firmware soccer mode, and a robot put in it stands still.
  - `fall_recovery_from_startup: true`: nobody presses the simulated robot's button, which is what otherwise starts
    fall recovery.

## Debugging a robot

`K1SIM_ROBOT_MOUNTS` swaps config files into every robot, for example a module's yaml with `log_level: DEBUG`:

```bash
K1SIM_ROBOT_MOUNTS="/path/to/FieldPlayer.yaml:config/FieldPlayer.yaml" ./b match --game 2
```

