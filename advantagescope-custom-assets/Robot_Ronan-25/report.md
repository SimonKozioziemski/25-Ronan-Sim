# Robot model update: Ronan-25

Built from `25-Ronan-Main.zip` by cad2ascope 0.4.1.

`ascope_origin`'s Z axis pointed down in the export, so cad2ascope turned the robot frame over. Nothing needs to change in Onshape.

## Moving components

| File | Joint | Type | Signal | Rides on | Triangles |
| --- | --- | --- | --- | --- | --- |
| model_0.glb | `j_climb` | revolute | climb | base | 31,954 |
| model_1.glb | `j_elevator_stage1` | prismatic | elevator | base | 14,490 |
| model_2.glb | `j_elevator_stage2` | prismatic | elevator | model_1 | 84,161 |
| model_3.glb | `j_arm` | revolute | arm | model_2 | 27,450 |
| model_4.glb | `j_wrist` | revolute | wrist | model_3 | 68,030 |

Model: 297,304 triangles (budget 300,000), 14.0 MB. Frozen joints: 23.

## Warnings (5)

- Onshape cut 1 closed loop(s) of mates to export a tree (joints named *_loop_closure). Parts held together only through a cut will not move together. If a mechanism comes apart when it moves, fasten all but one joint of its loop in the export configuration (PLAN §4 C4).
- 23 joints can move in Onshape but are frozen where they were exported, because they are not j_ mates (for example planar_14, planar_14_1, planar_14_2, revolute_1_2). That is expected for mates you do not animate. The full list is in manifest.json under frozen_joints.
- j_arm was exported outside its own mate limits. Put the robot in the ascope_zero position before creating the Version (PLAN §4 C6).
- 13 part(s) still have default names (part_1, part_1_1, part_2, part_29, part_3 ...). Give them clear names in Onshape so reports are readable.
- The PhotonVision calibration folder 'assets/photonvision' does not exist, so every camera uses the fallback resolution and field of view. Fix cameras.photonvision_calibrations in the config.
