# KUKA KR 16 R1610 manipulator

This two-phase MATLAB project studies how six joint angles determine the pose of an industrial robot arm, how to recover joint configurations from a target pose, and how joint motion relates to velocity and torque.

[Watch the recorded motion](KR16.mp4) · [Read the partial English report](KUKA_KR16_Partial.pdf) · [Set up MATLAB](REQUIREMENTS.md)

## Start with a forward-kinematics example

Run `Phase1_Forward_Main` in MATLAB. Enter each of the following six values separately in radians when prompted.

```matlab
pi/4
-pi/2
0
0
pi/4
0
```

The script plots the frame origins in millimetres and prints the homogeneous transform `Tend`. The example matches the script's fixed plot title. The title stays the same when you enter other configurations.

## What to explore

| Question | MATLAB entry point |
| --- | --- |
| How do the modified Denavit–Hartenberg transforms compose? | [Forward kinematics](Phase1_Forward_Main.m) |
| Which positions can the arm reach? | [Workspace](Phase1_Forward_WorkspaceKukaKr16.m) and [point cloud](Phase1_Forward_WorkspaceKukaKr16Pointcloud.m) |
| Which joint angles produce a target pose? | [Inverse kinematics](Phase1_Inverse_Main.m), [Euler angles and quaternions](Phase1_Inverse_EulerQuater.m), [fixed angles](Phase1_Inverse_FixedAnglesMethod.m) |
| How do joint rates map to end-effector motion? | [Jacobian](Phase2_Jacobian_Main.m) and [parametric derivation](Phase2_JacobianParametric_Main.m) |
| How are the equations of motion formulated? | [Newton–Euler](Phase2_Dynamics_EulerNewton.m) and [Lagrange](Phase2_Dynamics_Lagrange.m) |

The Peter Corke scripts provide companion calculations for [forward kinematics](Phase1_Forward_PeterCorke.m), [inverse kinematics](Phase1_Inverse_petercorke.m) and the [Jacobian](Phase2_Jacobian_Petercorke.m). See the [reproduction guide](REQUIREMENTS.md) for units, frame conventions and checks.

## Project files

- [Simulation.zip](Simulation.zip) preserves the MATLAB code tree, Simulink models, Simscape data scripts and STEP geometry. The 14 top-level MATLAB scripts are also available directly in this repository.
- [CAD.zip](CAD.zip) contains the SolidWorks and Creo files plus IGES and STL geometry.
- [Animations.zip](Animations.zip) contains recorded videos and a GIF. The [large original GIF](KR16.gif) is available separately.
- The [English report](KUKA_KR16_Partial.pdf) contains 24 recovered pages through numbered page 19. Later chapters listed in its contents are missing. The source files cover additional topics beyond those pages.

The scripts are preserved as supplied. The examples and recordings document coursework. Independent MATLAB and Simscape runs and numerical error measurements are still pending.
