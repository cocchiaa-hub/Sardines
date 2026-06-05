# Sardines
Have one robot map a room then search for a red square somewhere in the room.
        ============================================================
        			            Step 1 - Mapping
        ============================================================
        
        
        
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
        
