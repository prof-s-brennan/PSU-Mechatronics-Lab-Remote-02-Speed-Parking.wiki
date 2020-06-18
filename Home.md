Welcome to the PSU-Mechatronics-Lab-Remote-02-Speed-Parking Wiki
This is the code repository for the Mechatronics Speed Parking robot
![RobotWallFollowing](https://github.com/prof-s-brennan/PSU-Mechatronics-Lab-Remote-03-Wall-Following/blob/master/RobotWallFollowing.png)

# Overview
This code runs a simulation of a wall following robot using MATLAB code. This is a script that simulates a 2-wheel robot within a test course. The robot is equipped with one distance sensor whose reading emulates the behavior of an actual IR sensor (the GP2Y0A Sharp Sensor, specifically). The simulation loops through a time vector, and at each time lets the user calculate a turn and speed torque to send to the left and right motors respectively. It then sends these commands to a kinematic simulator that predicts the robot motion and the IR reading. If the robot hits a wall, the IR readings become NaN values which causes the code to stop. While driving, the position of the robot is tracked (the center point between the two tires). If the center is within a distance of user-definable "gates", the gates turn from red to green. If all gates turn green, the simulation ends and the run time is recorded.

The student objective is to program a wall-following algorithm such that all the gates are completed as fast as possible.

The code is separated into several scripts and functions explained below.
* script_simRobotWallFollowing.m - this is the main script of the code. Run this one for main functionality.
* fcn_simRobot.m - the function which does the one-step simulation of the robot (this function contains the functions listed below, so that we can make p-code of this capability to "lock" editing out of that part of code).
* fcn_simRobot.m - The main kinematic simulation and drawing tool (also embedded as subfunction in simRobot)
* fcn_drawRobot.m - Drawing the robot's outline and tire movement
* fcn_findSensorHit- Finding the location of where a sensor hits surrounding walls
* fcn_emulateIRSensorDistance - a function that emulates the IR distance reading (also embedded as subfunction in simRobot)

# The main code - script_simRobotWallFollowing.m
This code is relatively simple and implements a PID controller. Students are expected to edit code in 2, maybe 3 locations. The two main locations are a section where students can change the sensor location on the robot:

```Matlab
% STUDENTS: change the following 3 lines of code to put your sensor where
% you want to!
sensorx      = 4;  % Units are cm from midpoint between wheels
sensory      = 4;  % Units are cm from midpoint between wheels
sensor_angle_in_degrees = -40;  % Units are degrees
% Note: for angles, 0 degrees is pointing straight forward, angles are
% measured in typical CCW direction
```
and a section where the PID control is implemented:

```Matlab
% STUDENTS: Put your algorithm here to drive the robot toward the wall
    % and trying to stop. You get to change the torque based on previous
    % IR_distance reading, and using this and some smarts, try to get the
    % robot to park as close as you can to the wall at x = 300.

    % turn_command = 0.5;  % Positive commands turn to the left
    speed_command = 0.3; % This is the open-loop forward torque that sets speed

    Kp = 0.001;  % The proportional gain
    Ki = 0.000;  % The integral gain
    Kd = 0.000;  % The derivative gain
    
    ref = 90;   % The IR reading to use as a setpoint
    error = ref - IR_distance; % Calculate the error
    error_sum = error_sum + error*delta_t;
    error_dot = (IR_distance - IR_distance_old)/delta_t;
    
    % PID control on steering
    turn_command = Kp*error + Ki*error_sum + Kd*error_dot;   % Calculate the turn command
    
    % Simple control on speed
    if error<0 % Slow the robot down if about to hit something?
        speed_command = 0.1;
    end    
```

Once students get the above sections working, they may increase the speed limits by editing the following code. But this is optional.

```Matlab
% STUDENTS: change the following 3 lines of code to put your sensor where
% you want to!
sensorx      = 4;  % Units are cm from midpoint between wheels
sensory      = 4;  % Units are cm from midpoint between wheels
sensor_angle_in_degrees = -40;  % Units are degrees
% Note: for angles, 0 degrees is pointing straight forward, angles are
% measured in typical CCW direction
```
# The main kinematic simulation and drawing tool - fcn_simRobot.m
This code is generally hidden from students using pcode, not necessarily to hide it but to keep students from accidentally breaking it by editing it. It contains all the functions below as subfunctions within.

The main portion of this code is a Euler simulation of robot motion:

``` Matlab
% Define sum of torques
torque_coulomb_L = 0.01; % Assume small percent of torque is colomb
torque_coulomb_R = 0.01; % Assume small percent of torque is colomb
max_speed = 20; % Units are cm/second
max_rotational_velocity = (max_speed / (robot.wheel_length/2)); % Max rotational speed of motor, in rad/sec

% Left motor calculations from torque to angular acceleration
J_L = .02;
damping_L = 1 / max_rotational_velocity; % Assume 100% of torque (1) is required to get to max velocity
torque_friction_L = torque_coulomb_L * sign(robot.omega_L)   + robot.omega_L*damping_L;
torque_net_L = torque_L - torque_friction_L;
rot_accel_L = torque_net_L / J_L;

% Left motor calculations from torque to angular acceleration
J_R = .02;
damping_R = 1.05 / max_rotational_velocity; % Assume 100% of torque (1) is required to get to max velocity
torque_friction_R = torque_coulomb_R * sign(robot.omega_R)  + robot.omega_R*damping_R;
torque_net_R = torque_R - torque_friction_R;
rot_accel_R = torque_net_R / J_R;

% From sum(Torque) = rotational_inertia * angular_acceleration
robot.omega_L = robot.omega_L + rot_accel_L*robot.delta_t;  % Units are cm/s
robot.omega_R = robot.omega_R + rot_accel_R*robot.delta_t;  % Units are cm/s

% Linear velocities
robot.v_L = robot.omega_L*robot.wheel_length/2;
robot.v_R = robot.omega_R*robot.wheel_length/2;

% Total velocity
V = (robot.v_L + robot.v_R)/2;
robot.omega_Robot = (robot.v_R - robot.v_L)/robot.width;

% Update the robot based on kinematics
robot.l_wheelangle = robot.l_wheelangle + robot.omega_L*robot.delta_t; % Agular speed of left wheel (rad/sec)
robot.r_wheelangle = robot.r_wheelangle + robot.omega_R*robot.delta_t;  % Angular speed of wheel (rad/sec)
robot.theta = robot.theta + robot.omega_Robot*robot.delta_t; % Angular speed of robot (rad/sec)
robot.position_x = robot.position_x + V*cos(robot.theta)*robot.delta_t;
robot.position_y = robot.position_y + V*sin(robot.theta)*robot.delta_t;

```

# Drawing the robot's outline and tire movement - fcn_drawRobot
The subfunction fcn_drawRobot(robot) draws the robot on the screen, including animation of the tire's rotations.
A related script, script_test_fcn_drawRobot, is included that tests only this function. It also draws the sensor path and surrounding obstacles / arena around the robot.

![fcn_drawRobot](https://github.com/prof-s-brennan/PSU-Mechatronics-Lab-Remote-03-Wall-Following/blob/master/fcn_drawRobot.png)

![fcn_drawRobot_showingArena.png](https://github.com/prof-s-brennan/PSU-Mechatronics-Lab-Remote-03-Wall-Following/blob/master/fcn_drawRobot_showingArena.png)

# Finding the location of where a sensor hits surrounding walls - fcn_findSensorHit
The raw distance from a sensor to a surrounding wall is determined by a function call: 
[distance,location] = fcn_findSensorHit(wall_start,wall_end,sensor_vector)  

A test script, script_fcn_findSensorHit.m, is included that tests only this function.

NOTE: in the case of multiple wall hits, only the first wall hit (nearest) is returned.

# Emulation of an IR sensor - fcn_emulateIRSensorDistance
The emulation of the IR sensor is achieved by a simple interpolation approach, via a function call: 
IR_distance = fcn_emulateIRSensorDistance(distance)

A test script, script_test_fcn_emulateIRSensorDistance.m, is included that tests only this function.

The result is an IR sensor reading that is noisy, like the original sensor.
![fcn_emulateIRSensorDistance.png](https://github.com/prof-s-brennan/PSU-Mechatronics-Lab-Remote-03-Wall-Following/blob/master/fcn_emulateIRSensorDistance.png)

