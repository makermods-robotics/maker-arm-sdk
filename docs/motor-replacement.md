# Replacing a motor

1. Support and fully depower the arm.
2. Install the correct model: `RS00` on J1 and J4–J7; on J2/J3 `RS02` (v1) or `RS10P` (v2).
3. Prepare the replacement (done once, before it joins the arm):
   - it must be in MIT mode: the SDK only speaks MIT, and `scan` never finds a motor in RobStride's
     own protocol. If it ships in that protocol, switch it to MIT with RobStride's Motor Studio, then
     power-cycle it;
   - set its CAN ID to the joint's ID (1–7) with `maker-arm set-id --from OLD --to ID` while it is the
     only motor on the bus answering on OLD (or with RobStride's Motor Studio).
4. Install the linkage and put the arm in the zero pose (folded against the base, gripper fully
   closed).
5. Run `maker-arm zero --motor ID`.
6. Run `maker-arm scan`, followed by `maker-arm check --motor ID`.
7. Verify direction and small motion before returning to teleoperation.

Do not use the engineering endpoint capture merely because a motor was replaced; the mechanical
limits belong to the arm model, not to an individual encoder.
