# Sardines
Have one robot map a room then search for a red square somewhere in the room.
        ============================================================
        			            Step 1 - Mapping
        ============================================================
This Code only works with JAZZY and on a turtlebot3
No packages or external code needed 
First download the code into the src folder 
Then run:
colcon Build
source /opt/ros/humble/setup.bash
source ~/.bashrc
The make a fastDDS server but running
Ifcongif to get the ip address of you computer then run
fastdds discovery -i 0 -l IPADDRESS_OF_HOST_PC -p 11811 where IPADDRESS_OF_HOST_PC is your pc address
After this in every terminal you must run 
export ROS_DISCOVERY_SERVER=IPADDRESS_OF_HOST_PC:11811
export TURTLEBOT3_MODEL=burger
Once you have do this now we will connect to the robot
First grab a working robot with a camera 
Then grab a full charge battery making sure not to damage the wires 
run:
Ssh ubuntu@<ROBOT_IP_ADDRESS> the password is ubuntu 
Then in a separate terminal run SLAM:
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
If running in simulation which it to true 
Then in a separate terminal run
ros2 run data_reader autonomous_mapper
The robot should spin around at first and create the map

        
        
save the files to desktop named 'cube_detection_map.yaml' and 'map.pgm'
        ============================================================
        			            Step 2 - Searching
        ============================================================
Setup:
 - no downloads
 - 'cube_detection_map.yaml' and 'map.grm' files on desktop
 - download 'cube_detector.py' and 'searching.py' to package
 - add console scripts to 'setup.py'
 - set up 5 terminals on the same 'ROS_DOMAIN_ID' and 'ROS_DISCOVERY_SERVER':
	Terminal 1:
		set up fastdds
		
	Terminal 2: (cube detection camera)
		ubuntu - 'ros2 run image_tools cam2image'
		
	Terminal 3: (cube detection publishing)
		run 'cube_detector.py' with console script
		
	Terminal 4: (searching turtlebot launch)
		ubuntu - 'ros2 launch turtlebot3_bringup rviz2.launch.py'
		
	Terminal 5: (searching driver)
		run 'searching.py' with console script
        
