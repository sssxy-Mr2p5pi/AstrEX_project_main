# Source this file after the Jazzy setup, before starting the Gazebo worker.
# JETMAX_GZ_PREFIX is the optional root of a privately extracted apt prefix.
jetmax_gz_ros_prefix=${JETMAX_GZ_PREFIX:+$JETMAX_GZ_PREFIX/opt/ros/jazzy}
jetmax_gz_ros_prefix=${jetmax_gz_ros_prefix:-/opt/ros/jazzy}
for jetmax_vendor in /opt/ros/jazzy/opt/gz*_vendor /opt/ros/jazzy/opt/sdformat_vendor "$jetmax_gz_ros_prefix"/opt/*_vendor; do
    [ -d "$jetmax_vendor/lib" ] && export LD_LIBRARY_PATH="$jetmax_vendor/lib:${LD_LIBRARY_PATH:-}"
    [ -d "$jetmax_vendor/lib/python" ] && export PYTHONPATH="$jetmax_vendor/lib/python:${PYTHONPATH:-}"
    [ -d "$jetmax_vendor/share/gz" ] && export GZ_CONFIG_PATH="$jetmax_vendor/share/gz:${GZ_CONFIG_PATH:-}"
done
if [ -n "${JETMAX_GZ_PREFIX:-}" ]; then
    export LD_LIBRARY_PATH="$JETMAX_GZ_PREFIX/usr/lib/x86_64-linux-gnu:$jetmax_gz_ros_prefix/lib:$LD_LIBRARY_PATH"
    export PYTHONPATH="$JETMAX_GZ_PREFIX/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="$jetmax_gz_ros_prefix/opt/gz_sim_vendor/lib/gz-sim-8/plugins:$jetmax_gz_ros_prefix/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$jetmax_gz_ros_prefix/opt/gz_sim_vendor/share/gz/gz-sim8:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_PHYSICS_ENGINE_PATH="$jetmax_gz_ros_prefix/opt/gz_physics_vendor/lib/gz-physics-7/engine-plugins"
export GZ_SIM_PHYSICS_ENGINE_PATH="$GZ_PHYSICS_ENGINE_PATH"
export GZ_RENDERING_ENGINE_PATH="$jetmax_gz_ros_prefix/opt/gz_rendering_vendor/lib/gz-rendering-8/engine-plugins"
export GZ_SIM_RENDER_ENGINE_PATH="$GZ_RENDERING_ENGINE_PATH"
export GZ_RENDERING_PLUGIN_PATH="$GZ_RENDERING_ENGINE_PATH"
export GZ_SIM_SERVER_CONFIG_PATH="$jetmax_gz_ros_prefix/opt/gz_sim_vendor/share/gz/gz-sim8/server.config"
export GZ_RENDERING_RESOURCE_PATH="$jetmax_gz_ros_prefix/opt/gz_rendering_vendor/share/gz/gz-rendering8"
export OGRE2_RESOURCE_PATH="$jetmax_gz_ros_prefix/opt/gz_ogre_next_vendor/lib/OGRE-Next"
export LD_LIBRARY_PATH="$OGRE2_RESOURCE_PATH:$LD_LIBRARY_PATH"
export GZ_IP=127.0.0.1
unset jetmax_vendor jetmax_gz_ros_prefix
