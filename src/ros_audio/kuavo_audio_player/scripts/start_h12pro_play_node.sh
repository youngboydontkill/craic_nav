#!/bin/bash

source /opt/ros/noetic/setup.bash
source $KUAVO_ROS_APPLICATION_WS_PATH/devel/setup.bash
KUAVO_AUDIO_PLAYER_DIR=$(rospack find kuavo_audio_player)

cd $KUAVO_AUDIO_PLAYER_DIR
echo "KUAVO_ROS_APPLICATION_WS_PATH: $KUAVO_ROS_APPLICATION_WS_PATH"
echo "KUAVO_AUDIO_PLAYER_DIR: $KUAVO_AUDIO_PLAYER_DIR"
echo "ROS_MASTER_URI: $ROS_MASTER_URI"
echo "ROS_IP: $ROS_IP"

sudo alsa force-reload

handle_exit() {
    echo "Stopping all nodes..."
    pkill -P $$ 
    exit 0
}

check_node() {
    if rosnode list | grep -q "/humanoid_plan_arm_trajectory_node"; then
        echo "Node /humanoid_plan_arm_trajectory_node is running."
        return 0 
    else
        echo "Node /humanoid_plan_arm_trajectory_node is not running."
        return 1 
    fi
}


get_joystick_type() {
    joystick_type=$(rosparam get /joystick_type)
    echo "Joystick type: $joystick_type"
}


trap "handle_exit" SIGTERM SIGINT SIGHUP SIGQUIT

nodes_started=false

while true; do
    if check_node; then
        get_joystick_type
        if [ "$joystick_type" == "h12" ] && [ "$nodes_started" == false ]; then
            roslaunch kuavo_audio_player play_music.launch &
            nodes_started=true 
        elif [ "$joystick_type" != "h12" ] && [ "$nodes_started" == true ]; then
            echo "Joystick type is not h12. Stopping nodes..."
            pkill -f "play_music.launch"
            nodes_started=false 
        fi
    fi
    sleep 1 
done
