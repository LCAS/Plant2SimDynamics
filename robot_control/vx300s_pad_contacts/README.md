# VX300S finger contact probe

This Gazebo Classic world plugin implements contact-region sensing and
two-finger pinch classification. With `--harvest-dynamics`, it also detaches
the selected stem joint and attaches that stem to the gripper.

The plugin waits for the Gazebo entity `robot_description` spawned by the
current Interbotix launch, locates its two finger links,
and registers contact filters on their existing CAD mesh collisions. It
transforms each Gazebo contact point into the corresponding finger link frame
and accepts only points in the configured region. No extra collision body is
added. Accepted contacts retain their collision pair, position, normal,
depth, wrench, and timestamp in Gazebo transport topics
`~/vx300s_pad_contacts/left` and `~/vx300s_pad_contacts/right`.

The launcher's `--pad-contacts` option builds the plugin under
`/tmp/plant2sim-vx300s-pad-contacts-build` and adds it to the generated world.
It also installs visual-only green and magenta region sheets for inspection.
The region coordinates and CAD/mesh provenance are in
`../vx300s_pad_regions.json`.
Use `--harvest-dynamics` to enable joint detachment after a valid pinch.

The launcher supplies a conservative list of eligible stem links from the
generated plant's box collisions and parent joints. The classifier requires
both pads on the same stem link, near the same position along it, with the
stem centerline between them and no opening motion. Both pads must report
contacts, but force magnitude and direction are currently diagnostic only and
do not gate acceptance. The classifier waits for a continuous
simulation-time dwell before reporting an accepted pinch. Force measurements
and rejection reasons are published
on `~/vx300s_pad_contacts/pinch` and printed to the terminal.

To test without ROS or the full plant, run:

```bash
python3 robot_control/vx300s_pad_contacts/run_probe.py
```

The test places a small stem between closed CAD fingers and checks that both
regions report collision identity, position, normal, and force. A second run
touches a finger's side and checks that the point is rejected.

```bash
python3 robot_control/vx300s_pad_contacts/run_pinch_probe.py
```

This second test anchors a stem between the two CAD fingers and verifies that
the world plugin reports a sustained pinch after the configured dwell. It also
places separate stems against the two pads and verifies they are rejected.
