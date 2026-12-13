# openyam-bench

A 1:1, controllable Isaac Sim digital twin of the **Anvil Robotics bimanual OpenYAM teleop kit**
(two OpenYAM 6-DoF arms on the bimanual bracket, one gripper per arm, three 60 FPS cameras, Quest 3S
teleop, Anvil Devbox 2.0, Wheeled Lift Base), standing in a plain studio room.

Use it to prototype two-handed tasks, record demonstrations (LeRobot format) and train/run robot-learning
policies (ACT, Diffusion Policy, Pi0) before and alongside the real robot.

This snapshot is the version the Jane lineages 13 and 14 ran against. See [CONTRACT.md](CONTRACT.md) for
conventions and the NO LIMITS rule.

| Directory | Contents |
|---|---|
| [`specs/`](specs/) | Spec dossier with sources and confidence levels |
| [`assets/`](assets/) | URDF / MJCF / USD for the arms, grippers, bracket, cameras, Devbox, Quest 3S, lift base |
| [`scenes/`](scenes/) | The composed bench stage |
| [`sim/`](sim/) | Physics tasks (particle-water pour) and demos |
| [`openyam_bench/`](openyam_bench/) | Python control interface (server, SDK, CLI, teleop, recording) |
| [`orb/`](orb/) | OrbLang parts, assemblies and the bench scene |
| [`docs/`](docs/) | Guides |
