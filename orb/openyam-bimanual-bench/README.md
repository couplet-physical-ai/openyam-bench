# openyam-bimanual-bench

The bimanual OpenYAM bench on its own: the Anvil Robotics kit (two OpenYAM arms on the
bimanual bracket, Wheeled Lift Base, Devbox 2.0, three cameras, Quest 3S) with a work table, a
pitcher and a cup in front of it, and a 12 s `wave` timeline that moves all 14 arm joints and both
grippers. It includes `../anvil-openyam` (the sibling folder).

```sh
cd orb/openyam-bimanual-bench
orb validate . && orb plan . && orb apply . --seam all
orb run mujoco . --video wave.mp4           # or on the Isaac box: orb run isaac . --video wave.mp4
```

Layout = the composed stage `scenes/bench` (lift at max: `let lift_height` in bench.orb, 0.542..0.842 m;
table top 0.75 m, x 0.17..0.92; pitcher/cup on the pour anchors). Items (output `bench`, prefix ""): `bench/left_arm`, `bench/right_arm` (articulations,
`follower_l_*` / `follower_r_*` joints), `bench/lift_base`, `bench/bracket`, `bench/devbox`,
`bench/lift_top`, `bench/quest_3s` (`bench/bracket` carries the `cam_top` camera), `table`, `pitcher`, `cup`. The timeline
makes the arms kinematic playback; for physics-driven arms (position drives you command) use the
project without `motion.orb`.

Arms and bracket are generated from openyam-bench's URDF; bracket, lift base, Devbox dims and the
props are provisional: see `../anvil-openyam/README.md`.
