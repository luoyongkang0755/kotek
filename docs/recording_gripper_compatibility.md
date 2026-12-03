# Width-interface-compatible simulation recordings

The original successful two-box bags contain independent `joint7`/`joint8`
targets with nonzero midpoint. The maximum commanded midpoint in pick_place_03
was 9.55 mm. Station's `/joint_ctrl_single` encodes only total opening, so its
simulation adapter necessarily emits symmetric targets and cannot reproduce
that extra degree of freedom. The original bag is intact and quarantined from
hardware use; see `data/recording_pick_place_03/` for source and replay results.

A new opt-in `symmetric_gripper_commands` bridge parameter normalizes outgoing
finger targets to `(+width/2,-width/2)`, preserving opening, all arm targets and
the original closure target. It never normalizes achieved feedback or changes
USD, gains, materials, magnetic force, deadman or e-stop behavior. It is false
in the ordinary demo profile; only `isaac_bridge_capture.yaml` enables it.

Use `bridge_config:=isaac_bridge_capture.yaml` when creating a recording for the
single-width interface. Both original task success and independent replay must
still be checked: this removes a proven command-contract difference but does
not by itself establish the cause of every contact/replay failure. The gripper
contact/friction history is in `grasp_fix_report.md` and
`wall_mount_contact_placement.md`; those settings are deliberately unchanged.

Pure conversion and thin-wrapper tests verify preserved opening, unchanged arm
coordinates, explicit opt-in, reversed name order and rejection of incomplete
or invalid pairs. The audit must additionally report zero commanded midpoint
for a new capture before it is considered interface-compatible.

Recording 04 meets that command-interface condition, but its independent replay
failed after the first placement. It is not approved for real-arm use. See
[the recording and validation report](pick_place_04_validation.md) for evidence.
