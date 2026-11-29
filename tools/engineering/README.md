# Engineering tools

For developing an arm revision, not for end users. Writing captured ranges or mappings into a
production profile without mechanical validation can make the arm unsafe.

- `calibration/`: follower limit capture and Star mapping calibration; see its README.
- `gen_urdf.py`, `build_gripper_urdf.py`, `revise_gripper_assets.py`: URDF generation and gripper
  asset revision from hand-measured geometry; no hardware access.
