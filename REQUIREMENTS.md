# Running the KR 16 coursework

## Software by task

- MATLAB and Symbolic Math Toolbox for symbolic expressions and variable-precision arithmetic (`syms`, `vpa`).
- Peter Corke’s Robotics Toolbox for MATLAB for the comparison and animation scripts using `Link` and `SerialLink`. Follow the toolbox installation instructions for your release and run its startup script if required.
- Simulink for the SLX files. The imported robot assembly also requires Simscape and Simscape Multibody.
- Compatible CAD software is optional for viewing the mechanical files. Exact authoring releases are unconfirmed.

## MATLAB

Use a fresh session because scripts clear the workspace. Set the current folder to the repository root and check the relevant dependencies.

```matlab
ver
which vpa
which Link
which SerialLink
Phase1_Forward_Main
```

Enter six angles in radians. Save Tend before starting another script. The main inverse script uses a hard-coded target. Edit a working copy of its T_total assignment to test another pose. Convert only the translation column from millimetres to metres for this script. Preserve the rotation matrix and homogeneous bottom row.

## Simulation

Extract Simulation.zip with its directory tree intact. In MATLAB, change to MatlabCodes/Phase2_Dynamics_simscape and open kuka_kr16_assembly.slx. Keep the STEP files and assembly data scripts together. Check the model callbacks and referenced geometry paths before simulation. Several similarly named data files are retained. Use the one referenced by the model. The separate Simulink model is MatlabCodes/Phase2_Dynamics_Simulink/ali.slx. Inspect its workspace dependencies before running it.

## Checking results

1. Use identical joint inputs and modified DH conventions in the forward and toolbox scripts. Keep the base and tool offsets consistent. The eight transform entries include the six active joints.
2. Check inverse solutions by recomputing the target pose. Multiple joint configurations can give the same pose. Compare translation and orientation separately.
3. Check precision before assigning tolerances. The forward script uses vpa with two significant digits and rounds the final transform. Use higher precision in a separate copy for quantitative tests.
4. For dynamics comparisons, match masses, inertias, gravity, units and trajectories across models. No independent execution or agreement threshold is claimed.

Generated Simulink caches, build directories and editor backups were excluded from the repackaged simulation files.
