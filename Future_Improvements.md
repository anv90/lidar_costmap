# Future Improvements for LSEV Safety Systems

## Changing the LiDAR Sensor

If a different kind of LiDAR sensor is desired, or if the system needs to be upgraded to 2 LiDAR Sensors, this is easily done. The new LiDAR sensors will need to have a ROS driver that publishes messages to the scan topic in ROS, so that nav2 can pull from that data to create the costmap. 

## Integrating with the Collision Decision Making Block

- The local costmap can be integrated with the nav2 collision decision making block by using the costmap, the planned path, and the car's current position as input.
- We might need to just integrate the params.yaml into the planner server for nav2, and leave this block as a standalone just for testing purposes. 


## Integrating with the Woodpecker

- Once the LiDAR sensor is integrated with the Woodpecker LSEV, the footprint parameter in local_costmap_parameters.yaml needs to be changed to the actual footprint of the car.
- The mounting offset needs to be changed to the actual position of the LiDAR
- the inflation radius should be adjusted as needed to provide a more accurate costmap while testing with the LSEV
- currently only a 3m x 3m block to see obstacles, but it can be revised to a larger radius as needed. 

