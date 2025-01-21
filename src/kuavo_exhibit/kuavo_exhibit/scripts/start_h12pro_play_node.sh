#!/bin/bash

cd /home/kuavo/wuhao/kuavo_ros_application
source /opt/ros/noetic/setup.bash  
source ~/wuhao/kuavo_ros_application/devel/setup.bash      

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
            rosrun kuavo_exhibit arm_trajectory_bezier_process.py &
            nodes_started=true 
        elif [ "$joystick_type" != "h12" ] && [ "$nodes_started" == true ]; then
            echo "Joystick type is not h12. Stopping nodes..."
            pkill -f "play_music.launch"
            pkill -f "arm_trajectory_bezier_process.py"
            nodes_started=false 
        fi
    fi
    sleep 1 
done
