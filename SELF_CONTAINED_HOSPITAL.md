# Hospital World: all runtime assets inside the workspace

## Policy
- `~/Downloads/d_hospital_world` is an input source **only for one-time import**. It is not used at runtime.
- No symlinks from the workspace to the external AWS checkout.
- Import only referenced Hospital World models and their nested dependencies; keep each `model.sdf`, `model.config`, `meshes`, `materials`, textures, model-local LICENSE and metadata together.
- `src/mecanum_simulation/worlds/hospital.world` and `src/mecanum_simulation/models/hospital/<ModelName>/` are the canonical paths.
- `CMakeLists.txt` in the provided workspace already installs `worlds` and `models` to `share/mecanum_simulation`.
- The patch also includes `world_base.launch.py` and the in-package `mecanum_safe_cmd_relay.py` from the earlier V2 fix; back up these files before overwriting if you have edited them locally.
- Keep third-party `LICENSE` / `NOTICE` and verify the per-model use and attribution requirements before publishing to GitHub.

## Import once (on the Ubuntu machine where AWS assets were downloaded)

```bash
cd ~/Projects/mecanum_robot_ws
python3 scripts/simulation/import_hospital_assets.py \
  --source "$HOME/Downloads/d_hospital_world" \
  --workspace "$PWD"
python3 scripts/simulation/import_hospital_assets.py --workspace "$PWD" --check
```

If `models/hospital/<ModelName>/` was previously copied and you need a fresh import, add `--refresh-models` (this overwrites edits inside those model folders). Legacy symlinks created by the old importer at `models/<ModelName>` are removed only if they point into the provided AWS checkout.

## Build and launch

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mecanum_simulation
source scripts/setup/sim_env.sh
ros2 launch mecanum_simulation hospital.launch.py \
  spawn_robot:=true use_relay:=true rviz:=true \
  x:=0 y:=2 z:=0.25
```

To verify no outside-workspace dependency, *after importing*, rename the Downloads checkout and run the launch again:

```bash
mv ~/Downloads/d_hospital_world ~/Downloads/d_hospital_world_DISABLED
# launch and visually check that all models/meshes/textures appear
mv ~/Downloads/d_hospital_world_DISABLED ~/Downloads/d_hospital_world
```

Do not remove the AWS checkout permanently until you have verified the results. `--symlink-install` is a ROS 2 development convenience using in-workspace `src`/`install`; for a standalone install in another location, use a normal `colcon build` and ship the package source plus vendored assets.

## Check repository before push

```bash
cd ~/Projects/mecanum_robot_ws
find src/mecanum_simulation/models/hospital -type l -print
find src/mecanum_simulation/models -maxdepth 1 -type l -print
find src/mecanum_simulation/models/hospital -type f | wc -l
git status --short
```

Remember: the patch ZIP contains **integration code only**; hospital 3D meshes/textures live on the user's Ubuntu machine and are copied by the importer. Uploading only this patch does not make the GitHub repository self-contained; commit the imported model directories too, subject to GitHub size limits and licenses.
