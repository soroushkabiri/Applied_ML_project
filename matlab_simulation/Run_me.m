clc;clear all;
for jj=1:1
%define goal and obstacles position
goal_position=[30,38]/1.4;
number_of_obstacle=8;
max_v_obs=0.5;
for i=1:number_of_obstacle
    position_obs(i,:)=[rand*40-5,rand*40-5];
end
length=2;
width=2;
mass=10;
position=[length/2,width/2];
velocity=[0,0];
accelaration=[0,0];
orientation=0;
angularvelocity=0;
angularaccelaration=0;
t=0;
dt=0.1;
miuv=0.3;
%defining rectangular object class
rec_object_1=RectangularRigidBody(length, width, mass,position,velocity,accelaration,orientation,angularvelocity,angularaccelaration,t,dt,miuv);
%initialize the relative position of robots to center of mass of rec_objec
%the robots will connect to objects on its perimeter
numberof_robots=10;
radius_robots=0.1;
relative_position_robotstoobject_initial_1=rec_object_1.attachment_points(numberof_robots,radius_robots);

%defining leader robot class
max_v_leader=2;
max_omega_leader=pi/50;
integral_error_v = [0,0];
integral_error_omega = 0;
previous_error_v = [0,0];
previous_error_omega = 0;
leader_1=leaderRobot(max_v_leader,max_omega_leader,integral_error_v, ...
                integral_error_omega,previous_error_v,previous_error_omega);

%defining trad APF constants
k_att = 5; % Attractive potential gain
k_rep_p = 200; % Repulsive potential gain for relative position
k_rep_v = 200; % Repulsive potential gain for relative velocity
k_rep=200;
d0 = 4;%safety distance that activate repulsive force
%defining gain of transforming trad_APF forces to velocity (linear and
%angular)
Kp_force=6; Ki_force=0; Kd_force=0; Kp_torque=2; Ki_torque=0; Kd_torque=0;

%initial followers_force
initial_followers_force_1=repmat(2*rand(1,2)-1,numberof_robots-1,1); %we use number of robots-1 cause we have one leader
%create followers class
followers_1=followerRobot(initial_followers_force_1);

%for making obstacles dynamic we let them have random velocity then
    %update their position
for i=1:number_of_obstacle
        velocity_obs(i, :) = [rand * max_v_obs - max_v_obs/2, rand * max_v_obs - max_v_obs/2]; % Random small velocity
end

count_dynamic_APF_collision=0;

% Initialize video writer

save_folder_video='C:\Users\usetr\Desktop\ML_Khodayegan\ML_Project_402209467\matlab_simulation\simulation_videos';% change on local device
filename_video = fullfile(save_folder_video, sprintf('simulation_video_%d.mp4', jj));

videoFile = VideoWriter(filename_video, 'MPEG-4');
open(videoFile);
duration=22;
num_steps=duration/dt;
    fig=figure('Visible','off');

    for i=1:num_steps
    if norm(rec_object_1.position-goal_position)>1 
        [leader_1,leader_force_1,leader_torque_1] = leader_1.apply_Force_torque_leader_dynamic_APF(rec_object_1.position,rec_object_1.velocity,rec_object_1.angularvelocity,goal_position,position_obs,k_att,k_rep_p,k_rep_v,d0,dt,Kp_force, Ki_force, Kd_force, Kp_torque, Ki_torque, Kd_torque,velocity_obs);
        followers_robot_force_1=followers_1.followers_force;
        rec_object_1=rec_object_1.moveObject(followers_robot_force_1,leader_force_1,leader_torque_1,relative_position_robotstoobject_initial_1);
        followers_1=followers_1.Force_Consensus(mass,dt,rec_object_1.velocity,rec_object_1.acceleration,numberof_robots,miuv);
        leader_force_1_s(i,:)=leader_force_1;
        leader_torque_1_s(i,:)=leader_torque_1;
        followers_robot_force_1_s(i,:,:)=followers_robot_force_1;
        re_object_1_position_s(i,:)=rec_object_1.position;   
         
    
    for i=1:number_of_obstacle
        if norm(position_obs(i,:)-rec_object_1.position)<rec_object_1.length/2
            count_dynamic_APF_collision=count_dynamic_APF_collision+1;
        end
    end


    %correct the obstacles if they get out of the desired boundary
    for k = 1:number_of_obstacle
        if position_obs(k, 1) < -5 || position_obs(k, 1) > 50
            velocity_obs(k, 1) = -velocity_obs(k, 1);
        end
        if position_obs(k, 2) < -5 || position_obs(k, 2) > 50
            velocity_obs(k, 2) = -velocity_obs(k, 2);
        end
    end
    position_obs = position_obs + velocity_obs * dt;
   
    if i==floor(num_steps/5)
        for j=1:number_of_obstacle
        
            velocity_obs(j, :) = [rand * max_v_obs - max_v_obs/2, rand * max_v_obs -max_v_obs/2]; % Random small velocity

        end
    elseif i==floor(2*num_steps/5)
        for j=1:number_of_obstacle
        
            velocity_obs(j, :) = [rand * max_v_obs- max_v_obs/2, rand * max_v_obs - max_v_obs/2]; % Random small velocity

        end
    elseif i==floor(3*num_steps/5)
        for j=1:number_of_obstacle
        
            velocity_obs(j, :) = [rand * max_v_obs - max_v_obs/2, rand * max_v_obs - max_v_obs/2]; % Random small velocity

        end
    elseif i==floor(4*num_steps/5)
        for j=1:number_of_obstacle
        
            velocity_obs(j, :) = [rand * max_v_obs - max_v_obs/2, rand * max_v_obs - max_v_obs/2]; % Random small velocity

        end
    end

    elseif norm(rec_object_1.position-goal_position)<1
        leader_force_1_s(i,:)=[0,0];
        leader_torque_1_s(i,:)=0;

    end


    % plot for Dynamic APF Object
    cla;
    hold on
    x = 2*[-rec_object_1.length/2, rec_object_1.length/2, rec_object_1.length/2, -rec_object_1.length/2]; % X-coordinates of the rectangle
    y = 2*[-rec_object_1.width/2, -rec_object_1.width/2, rec_object_1.width/2, rec_object_1.width/2];    % Y-coordinates of the rectangle
    %rotation matrix
    rot_matrix_1=[cos(rec_object_1.orientation),-sin(rec_object_1.orientation);sin(rec_object_1.orientation),cos(rec_object_1.orientation)];
    rotated_coords_1 = rot_matrix_1 * [x;y];
    rotated_coords_1=rotated_coords_1';
    x_rot_1 = rotated_coords_1(:,1) + rec_object_1.position(1); 
    y_rot_1 = rotated_coords_1(:,2) + rec_object_1.position(2);
    % Plot the rectangle
    fill(x_rot_1, y_rot_1, 'b', 'EdgeColor', 'k', 'LineWidth', 2); % Use fill for a solid rectangle
    hold on;
    for i = 1:size(relative_position_robotstoobject_initial_1, 1) 
        temp_1 = 2*rot_matrix_1 * (relative_position_robotstoobject_initial_1(i, :)');
        robot_pos_1 = temp_1' + rec_object_1.position; 
        if i == 1 
            rectangle('Position', [robot_pos_1(1) - 0.2, robot_pos_1(2) - 0.2, 0.4, 0.4], 'Curvature', [1, 1], 'FaceColor', 'r', 'EdgeColor', 'k', 'LineWidth', 2); 
        else
            rectangle('Position', [robot_pos_1(1) - 0.2, robot_pos_1(2) - 0.2, 0.4, 0.4], 'Curvature', [1, 1], 'FaceColor', 'g', 'EdgeColor', 'k', 'LineWidth', 2); 
        end
    end
    plot(goal_position(1), goal_position(2), 'go', 'MarkerSize', 15, 'LineWidth', 2,'MarkerFaceColor', 'g'); % Goal
    plot(position_obs(:,1), position_obs(:,2), 'rx', 'MarkerSize',8, 'LineWidth', 1.5);
    % Obstacles
    grid off;
    %xlabel('X (cm)');
    %ylabel('Y (cm)');
    xlim([-5, 40]); ylim([-5, 40]);
    %title('Dynamic APF')


    % Capture the current frame
    frame = getframe(gcf); % Capture the figure window
    writeVideo(videoFile, frame); % Write the frame to the video file

    %pause(0.01); % Pause for smooth animation
    
    
    end
    close(videoFile);

    count_dynamic_APF_collision_each(jj)=count_dynamic_APF_collision;

    leader_features = [leader_force_1_s, leader_torque_1_s];

    % Define column names
    header = {'Leader_Force_X', 'Leader_Force_Y', 'Leader_Torque'};

    % Convert the matrix to a table with headers
    leader_table = array2table(leader_features, 'VariableNames', header);

    % Generate a unique filename

    save_folder='C:\Users\usetr\Desktop\ML_Khodayegan\ML_Project_402209467\matlab_simulation\leader_feature';%change if it needs
    filename = fullfile(save_folder, sprintf('leader_feature_%d.xlsx', jj));

    % Save as an Excel file
    writetable(leader_table, filename);

    % Display confirmation message
    fprintf('✅ %s saved successfully!\n', filename);

end
 count_dynamic_APF_collision_each_each=sum(count_dynamic_APF_collision>0);

