# crazyflie_description

Description files of the Crazyflie 2.x.

## Files

* `urdf/crazyflie_description.urdf`: visual only template used by the Crazyswarm2 servers, which
  replace `$NAME` with the name of each robot.
* `urdf/crazyflie.urdf.xacro`: full model for simulators (Gazebo, MuJoCo, ...) and visualization.
  It has a body and four propellers on continuous joints, with masses, inertias and collision
  geometry. The `crazyflie` macro it uses is defined in `urdf/crazyflie.xacro`, so that it can be
  included in other descriptions.

Generate a URDF from the xacro file with:

```bash
xacro $(ros2 pkg prefix --share crazyflie_description)/urdf/crazyflie.urdf.xacro > crazyflie.urdf
```

The `prefix` argument is prepended to every link and joint name, for instance
`prefix:=cf231_` gives `cf231_base_footprint`, `cf231_base_link`, `cf231_m1_prop`, ...

The root link is `base_footprint`, a massless frame the body (`base_link`) is attached to. The
propellers `m1_prop` to `m4_prop` are numbered like the motors, clockwise from the front right one.
Propeller collisions use STL meshes, so that the model also loads in MuJoCo. MuJoCo needs the
`meshdir` of its compiler set to the `urdf` directory of this package, and `strippath="true"` to
drop the `package://` prefix of the mesh paths.

## Attribution

The full model (`urdf/crazyflie.xacro`) and the meshes `cf2_assembly.dae`,
`cf2_assembly_with_props.dae`, `cw_prop.dae`, `ccw_prop.dae`, `cw_prop.stl`, `ccw_prop.stl` and
`cf2_assembly.stl` come from Bitcraze's
[crazyflie-simulation](https://github.com/bitcraze/crazyflie-simulation), under the following
license:

```
MIT License

Copyright (c) 2022 Bitcraze

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
