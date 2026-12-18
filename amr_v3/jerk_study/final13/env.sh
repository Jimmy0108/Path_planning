# Source in a shell used only for the isolated experiment.
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${AMR_DOMAIN:-171}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PWD/build:$PWD/.deps:$PYTHONPATH"
export MPLBACKEND=Agg
export ROS_LOG_DIR="$PWD/logs/ros"
unset FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI FASTDDS_DEFAULT_PROFILES_FILE
ulimit -c 0
