"""
Isaac Sim standalone script: Load Nova Carter in warehouse,
publish stereo camera topics via ROS2 bridge.

Based on the official carter_stereo.py example from Isaac Sim 4.5.0.

Published topics (from Carter warehouse navigation USD OmniGraph):
  /front_stereo_camera/left/image_raw      sensor_msgs/Image
  /front_stereo_camera/right/image_raw     sensor_msgs/Image
  /front_stereo_camera/left/camera_info    sensor_msgs/CameraInfo
  /front_stereo_camera/right/camera_info   sensor_msgs/CameraInfo
  /chassis/odom                            nav_msgs/Odometry
  /tf                                      tf2_msgs/TFMessage
  /clock                                   rosgraph_msgs/Clock
"""
import argparse
import sys

parser = argparse.ArgumentParser(description="Carter stereo SLAM scene")
parser.add_argument("--headless", action="store_true",
                    help="Run without GUI (headless mode)")
args, unknown = parser.parse_known_args()

from isaacsim import SimulationApp

CONFIG = {
    "renderer": "RaytracedLighting",
    "headless": args.headless,
    "width": 1280,
    "height": 720,
    "window_width": 1920,
    "window_height": 1080,
    "anti_aliasing": 0,
}
simulation_app = SimulationApp(CONFIG)

# --- Imports after SimulationApp init ---
import carb
import omni
import omni.graph.core as og
from isaacsim.core.api import SimulationContext
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.storage.native import get_assets_root_path

# Enable ROS2 bridge extension (Isaac Sim 4.5+)
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

# Locate NVIDIA assets root (Nucleus server)
assets_root_path = get_assets_root_path()
if assets_root_path is None:
    carb.log_error("Could not find Isaac Sim assets folder. "
                   "Check Nucleus connection or OMNI_SERVER env var.")
    simulation_app.close()
    sys.exit(1)

usd_path = assets_root_path + "/Isaac/Samples/ROS2/Scenario/carter_warehouse_navigation.usd"

print(f"[INFO] Loading stage: {usd_path}")
omni.usd.get_context().open_stage(usd_path, None)

# Wait for stage to fully load
simulation_app.update()
simulation_app.update()

print("[INFO] Waiting for stage to load...")
while is_stage_loading():
    simulation_app.update()
print("[INFO] Stage loaded successfully")

# Create simulation context
sim_context = SimulationContext(stage_units_in_meters=1.0)

# Enable stereo camera render products via OmniGraph
ros_cameras_graph_path = "/World/Nova_Carter_ROS/front_hawk"
try:
    og.Controller.set(
        og.Controller.attribute(
            ros_cameras_graph_path + "/left_camera_render_product.inputs:enabled"),
        True)
    og.Controller.set(
        og.Controller.attribute(
            ros_cameras_graph_path + "/right_camera_render_product.inputs:enabled"),
        True)
    print("[INFO] Stereo camera render products enabled")
except Exception as e:
    print(f"[WARN] Could not enable camera render products: {e}")
    print("[INFO] Cameras may still work if enabled by default in the USD")

sim_context.play()
sim_context.step()

# Warm up: run a few frames to let physics and rendering settle
print("[INFO] Warming up simulation...")
for frame in range(60):
    sim_context.step()

print("[INFO] Simulation running. ROS2 topics are now being published.")
print("[INFO] Press Ctrl+C or close the GUI window to stop.")

# Main simulation loop
step = 0
try:
    while simulation_app.is_running():
        sim_context.step(render=True)
        step += 1
        if step % 500 == 0:
            print(f"[INFO] Simulation step: {step}")
except KeyboardInterrupt:
    print("\n[INFO] Keyboard interrupt received, shutting down...")

sim_context.stop()
simulation_app.close()
print("[INFO] Isaac Sim closed.")
