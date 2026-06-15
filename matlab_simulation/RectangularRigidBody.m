classdef RectangularRigidBody
    properties
        length (1,1) double          % Length of the rectangular rigid body (m)
        width  (1,1) double          % Width of the rectangular rigid body (m)
        mass   (1,1) double          % Mass of the rigid body (kg)
        momentOfInertia (1,1) double % Moment of inertia about the center (kg·m²)
        position_initial (1,2) double        % Position of the object [x, y] (m)
        position (1,2)  double
        velocity (1,2) double        % Velocity of the object [vx, vy] (m/s)
        acceleration (1,2) double    % Acceleration of the object [ax, ay] (m/s²)
        orientation  % orientation of the object (rad)
        angularvelocity %angularvelocity of the object [teta_dot] (rad/s)
        angularaccelaration %angularaccelaration teta_dot_dot(rad/s^2)
        t
        dt
        miuv
 
    end
    
    methods
        function obj = RectangularRigidBody(length, width, mass,position,velocity,accelaration,orientation,angularvelocity,angularaccelaration,t,dt,miuv)
            % Constructor to initialize the rectangular rigid body
            obj.length = length;
            obj.width = width;
            obj.mass = mass;
            obj.position_initial = [obj.length/2,obj.width/2];  % Initial position of the object [x,y]
            if t==0
                obj.position= [obj.length/2,obj.width/2];
            else
                obj.position=position;
            end

            obj.velocity = velocity;  % Initial velocity of the object
            obj.acceleration = accelaration;  % Initial acceleration
            % Moment of inertia for a rectangular rigid body about the center
            obj.momentOfInertia = (1/12) * mass * (length^2 + width^2);
            obj.orientation=orientation; % Initial orientation of object rad
            obj.angularvelocity=angularvelocity; %initial angularvelocity (rad/s)
            obj.angularaccelaration=angularaccelaration; %angularaccelaration teta_dot_dot(rad/s^2)
            obj.t=t;
            obj.dt=dt;
            obj.miuv=miuv;



        end

        function relative_position_robotstoobject_initial=attachment_points(obj,numberof_robots,radius_robots)
            % numberof_robots=total number of leader and followers 
            %this is the radius of robots that will use to dividing perimeter of object to specify attachment point of robots
            %attachment_points_robots is the vector that shows attachment points of robots (x_attach_i,y_attach_i) to object dimension=[2,numberofrobots].
            %note that the first attachment point is for leader 


            % Calculate the total perimeter
            perimeter = 2 * (obj.length + obj.width);
            % Minimum distance constraint
            min_distance = 3*radius_robots;
            % Initialize positions array
            attachment_points_robots = zeros(numberof_robots,2);
            % Initialize a counter for the number of placed robots
            num_placed = 0;
            % Loop until all positions are found
            while num_placed < numberof_robots
                % Generate a random position along the perimeter
                random_distance = rand * perimeter;
                if random_distance <= obj.length
                    % Bottom side
                    x = random_distance;
                    y = 0;
                elseif random_distance <= obj.length + obj.width
                    % Right side
                    x = obj.length;
                    y = random_distance - obj.length;
                elseif random_distance <= 2 * obj.length + obj.width
                    % Top side
                    x = 2 * obj.length + obj.width - random_distance;
                    y = obj.width;
                else
                    % Left side
                    x = 0;
                    y = perimeter - random_distance;
                end
                % Check if the new point is at least 2r away from all placed points
                if num_placed == 0 || all(sqrt((attachment_points_robots(1:num_placed,1) - x).^2 + (attachment_points_robots(1:num_placed,2) - y).^2) >= min_distance)
                    % Add the point to the list of positions
                    num_placed = num_placed + 1;
                    attachment_points_robots(num_placed,:) = [x, y];
                    %now wo have to find relative position of attachment points of
                    %robot to center of rectangle object
                    relative_position_robotstoobject_initial(num_placed,:)=[x-obj.position_initial(1),y-obj.position_initial(2)];

                end
            end
        end
    
        
        function obj = moveObject(obj, followers_force,leader_force,leader_torque,relative_position_robotstoobject_initial)


            rot_matrix=[cos(obj.orientation),-sin(obj.orientation);sin(obj.orientation),cos(obj.orientation)];
            for i=1:size(relative_position_robotstoobject_initial,1)
                temp=rot_matrix*(relative_position_robotstoobject_initial(i,:)');
                relative_position_robotstoobject(i,:)=temp';
            end

            % Move the object by applying a force to the object
            % The object will move based on the force applied
            % this is translational dynamics and rotational dynamics

            % Step 1: Calculate the object's acceleration
            obj.acceleration = (sum(followers_force,1)+leader_force-obj.miuv*obj.velocity)/obj.mass;  % Acceleration vector [ax, ay]
            torque=0;
            for i=1:size(relative_position_robotstoobject_initial,1)
                if i==1
                    torque=torque+sum(cross([relative_position_robotstoobject(1,:),0],[leader_force,0]))+leader_torque;
                else
                    torque=torque+sum(cross([relative_position_robotstoobject(i,:),0],[followers_force(i-1,:),0]));
                end
            end
            %inserting friction effect in torque
            torque=torque-(obj.miuv/obj.mass)*obj.momentOfInertia*obj.angularvelocity;
            obj.angularaccelaration=torque/obj.momentOfInertia;


            % Step 2: Update the object's velocity
            obj.velocity = obj.velocity + obj.acceleration * obj.dt;  % Velocity update
            obj.angularvelocity = obj.angularvelocity + obj.angularaccelaration * obj.dt;  % Velocity update


            
            % Step 3: Update the object's position
            obj.position = obj.position + obj.velocity * obj.dt;  % Position update
            obj.orientation = obj.orientation + obj.angularvelocity * obj.dt;  % orientation update



            obj.t=obj.t+obj.dt;
        end
        %%%%%%%%%%%%
        function plotBody(obj,relative_position_robotstoobject_initial,goal_position,position_obs)
            clf; % Clear figure
            hold on
            % Method to plot the rectangular rigid body for visualization
            x = [-obj.length/2, obj.length/2, obj.length/2, -obj.length/2]; % X-coordinates of the rectangle
            y = [-obj.width/2, -obj.width/2, obj.width/2, obj.width/2];    % Y-coordinates of the rectangle
            
            %rotation matrix
            rot_matrix=[cos(obj.orientation),-sin(obj.orientation);sin(obj.orientation),cos(obj.orientation)];

            rotated_coords = rot_matrix * [x;y];
            rotated_coords=rotated_coords';

            x_rot = rotated_coords(:,1) + obj.position(1); 
            y_rot = rotated_coords(:,2) + obj.position(2);


            % Plot the rectangle
            fill(x_rot, y_rot, 'b', 'EdgeColor', 'k', 'LineWidth', 2); % Use fill for a solid rectangle
            hold on;
            for i = 1:size(relative_position_robotstoobject_initial, 1)
                temp = rot_matrix * (relative_position_robotstoobject_initial(i, :)');
                robot_pos = temp' + obj.position; 
                if i == 1 
                    rectangle('Position', [robot_pos(1) - 0.1, robot_pos(2) - 0.1, 0.2, 0.2], 'Curvature', [1, 1], 'FaceColor', 'r', 'EdgeColor', 'k', 'LineWidth', 2); 
                else
                    rectangle('Position', [robot_pos(1) - 0.1, robot_pos(2) - 0.1, 0.2, 0.2], 'Curvature', [1, 1], 'FaceColor', 'g', 'EdgeColor', 'k', 'LineWidth', 2); 
                end
            end
            plot(goal_position(1), goal_position(2), 'go', 'MarkerSize', 5, 'LineWidth', 1); % Goal
            plot(position_obs(:,1), position_obs(:,2), 'rx', 'MarkerSize',5, 'LineWidth', 1);
            % Obstacles
            grid on;
      
            title('Rectangular Rigid Body');
            xlabel('X (m)');
            ylabel('Y (m)');
            xlim([-5, 50]); ylim([-5, 50]);
            drawnow;
            
            % Annotate the mass and moment of inertia
            %text(obj.position(1), obj.position(2), sprintf('Mass: %.2f kg\nInertia: %.2f kg·m²', obj.mass, obj.momentOfInertia), ...
                % 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
                 %'BackgroundColor', 'w', 'EdgeColor', 'k');%%%%%%%%%
        end
    end
end
