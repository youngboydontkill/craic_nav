#!/bin/bash

sudo cp /home/kuavo/wuhao/kuavo_ros_application/src/kuavo_exhibit/kuavo_exhibit/services/start_h12pro_play_node.service /etc/systemd/system/
sudo systemctl daemon-reload

read -p "Do you want to enable h12pro play service to start on boot? (y/n): " enable_response
case $enable_response in
    [Yy]* )
        sudo systemctl enable start_h12pro_play_node.service
        echo "Service enabled successfully"
        ;;
    * )
        echo "Skipping service enable"
        ;;
esac

read -p "Do you want to start h12pro play service now? (y/n): " start_response
case $start_response in
    [Yy]* )
        sudo systemctl start start_h12pro_play_node.service
        echo "Service started successfully"
        ;;
    * )
        echo "Skipping service start"
        ;;
esac

echo
echo "Note: Some changes (udev rules and service autostart) will take effect after system reboot."
read -p "Do you want to reboot the system now? (y/n): " reboot_response
case $reboot_response in
    [Yy]* )
        echo "System will reboot in 5 seconds..."
        sleep 5
        sudo reboot
        ;;
    * )
        echo "Skipping reboot. Please remember to reboot later for the changes to take full effect."
        ;;
esac