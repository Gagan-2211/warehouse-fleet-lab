# Attribution and license provenance

## License declarations

The original validated source has five ROS package manifests: `fleet_control`, `wdl_core`, `wdl_docking`, `wdl_msgs`, and `wdl_perception`. Each declares `Apache-2.0`. The unmodified license text is supplied in [LICENSES/Apache-2.0.txt](../LICENSES/Apache-2.0.txt). Their existing manifests and source-package identities have been retained.

The original archive did not include a top-level license or notice establishing a license for all other files. This public-ready preparation does not assign a blanket license, invent a copyright owner, or change the package declarations. Project-wide licensing remains an explicit owner decision. Public visibility alone is not represented here as an additional permission grant. No assertion of legal clearance is made by this source audit.

## Model / asset provenance

- `world/scripts/shapes.py` and `world/scripts/build_world.py` generate warehouse geometry, labels, textured floor, occupancy map and floor diagram from `world/config/layout.yaml`. The bundled generated OBJ/MTL/PNG assets are the outputs of the included procedural generators.
- `scripts/make_run.py` generates simplified simulated robot meshes and world models. Its comments identify published PAL PMB-2 parameters as inspiration. The project is unaffiliated with PAL Robotics; no vendor driver stack, downloaded vendor CAD or vendor robot mesh is bundled.
- The generators render text using the separately installed Liberation Sans font through Pillow. No font files are distributed in this source export.
- The `wdl_*` implementation is reused from the project's earlier docking lab. Its 22 source files match the retained package manifest exactly. No external pretrained weights or third-party learned model files are included.
- The browser images in `docs/images/` are captures of the project's simulated fleet dashboard during an actual validated native run. The floor plan is generated from this project's layout, not a photograph or private facility map.

## External dependencies

ROS 2, Nav2, Gazebo Classic, Eigen3, OpenCV, NumPy, SciPy, PyYAML, Pillow and other optional utilities are installed separately and retain their own respective licenses. This repository does not bundle their installed binaries or redistribute external font packages. Consult each upstream project's version-matched documentation and license.
