#!/usr/bin/env python3
import os
import subprocess
import sys
import yaml

# Simple script to save the current /map with a relative image path in map_pkg/maps (source folder)
# Usage: ros2 run map_pkg save_map.py <map_name>

if len(sys.argv) < 2:
    print("Usage: save_map.py <map_name>")
    sys.exit(1)

map_name = sys.argv[1]

# Save in the source folder of the package (if LOCONAV_DIR is set), otherwise in the install share folder
if os.environ.get("LOCONAV_DIR"):
    maps_dir = os.path.join(os.environ["LOCONAV_DIR"], "map_pkg", "maps")
else:
    from ament_index_python.packages import get_package_share_directory
    maps_dir = os.path.join(get_package_share_directory("map_pkg"), "maps")
os.makedirs(maps_dir, exist_ok=True)
os.chdir(maps_dir)

# Save the map (files will be created inside 'maps/')
subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", map_name,
                "--ros-args", "-p", "use_sim_time:=true", "-p", "map_subscribe_transient_local:=true"])

# Read the YAML file and modify image path
yaml_file = map_name + ".yaml"
with open(yaml_file) as f:
    data = yaml.safe_load(f)
data["image"] = map_name + ".pgm"
with open(yaml_file, "w") as f:
    yaml.dump(data, f)

print("✅ Map saved in:", maps_dir)
print("   YAML:", yaml_file)
print("   Image path set to:", data["image"])
