# RobotCup tasks

RobotCup is a 13-DoF biped with a waist yaw joint. The policy action and
joint observation order is:

```text
left_hip_pitch_joint, left_hip_roll_joint, left_hip_yaw_joint,
left_knee_joint, left_ankle_pitch_joint, left_ankle_roll_joint,
right_hip_pitch_joint, right_hip_roll_joint, right_hip_yaw_joint,
right_knee_joint, right_ankle_pitch_joint, right_ankle_roll_joint,
waist_yaw_joint
```

The Mini task loads `assets/usd/ROBOTCUP_MINI`, whose collision geometry is
the lower-cost box-based model. The Full task loads `assets/usd/ROBOTCUP_FULL`,
whose collision geometry is the complete mesh model. Both tasks use the same
flat-ground MDP and PPO configuration.

Training and Play task IDs are:

```text
Isaac-RobotCupMini-Blind-Flat-v0
Isaac-RobotCupMini-Blind-Flat-Play-v0
Isaac-RobotCupFull-Blind-Flat-v0
Isaac-RobotCupFull-Blind-Flat-Play-v0
```

The source models are copied from `robocup_description/robotcupmini` and
`robocup_description/robotcup`. Their supplied mass and inertia data are kept
unchanged. The source delivery notes record that the mass overrides do not yet
have regenerated COM/inertia data; validate dynamics before hardware use.

