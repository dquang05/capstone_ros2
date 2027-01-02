# Licensing and third-party notices

## Original project content

Original project code, configuration, documentation, and author-created assets
are licensed under the [MIT License](LICENSE), Copyright (c) 2026 quangtran,
except where a file carries a different notice. The author confirms that the
STL meshes in `src/amr_description/meshes/visual/` are their own designs and
includes them under the same MIT terms.

## Inherited ROS/ament test templates

Each of the five `ament_python` packages contains these Apache-2.0 files:

| Package-relative file | Original copyright |
|---|---|
| `test/test_copyright.py` | 2015 Open Source Robotics Foundation, Inc. |
| `test/test_pep257.py` | 2015 Open Source Robotics Foundation, Inc. |
| `test/test_flake8.py` | 2017 Open Source Robotics Foundation, Inc. |

Original copyright and Apache headers remain in these files. Local changes
to `test_flake8.py` in 2026 simplify assertion formatting. The complete [Apache-2.0 license](LICENSES/Apache-2.0.txt)
is included here and copied into each package as `LICENSE.Apache-2.0`.

The Python packages declare MIT for original content and Apache-2.0 for
the inherited templates. The `MIT AND Apache-2.0` setup metadata describes
that combination. Each Python package installs both license texts and its
`NOTICE` into its package-share directory.
The C++ `amr_bt_nodes` package declares MIT and its plugin source carries an
MIT SPDX identifier. The workspace [MIT License](LICENSE) covers that source.

## External dependencies

ROS 2, Gazebo, Nav2, BehaviorTree.CPP, SLAM Toolbox, robot_localization, and
Python analysis libraries retain their respective upstream licenses.
