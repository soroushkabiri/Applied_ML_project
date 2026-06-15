classdef CircularRigidBody
    properties
        radius (1,1) double          % Radius of the circular rigid body (m)
        mass   (1,1) double          % Mass of the rigid body (kg)
        momentOfInertia (1,1) double % Moment of inertia about the center (kg·m²)
    end
    
    methods
        function obj = CircularRigidBody(radius, mass)
            % Constructor to initialize the circular rigid body
            obj.radius = radius;
            obj.mass = mass;
            obj.momentOfInertia = 0.5 * mass * radius^2; % Moment of inertia for a solid disk
        end
        
        function plotBody(obj)
            % Method to plot the circular rigid body for visualization
            theta = linspace(0, 2*pi, 100); % Angle for the circle
            x = obj.radius * cos(theta);    % X-coordinates of the circle
            y = obj.radius * sin(theta);    % Y-coordinates of the circle
            
            % Plot the circle
            figure;
            plot(x, y, 'b-', 'LineWidth', 2);
            axis equal; % Equal scaling for both axes
            grid on;
            title('Circular Rigid Body');
            xlabel('X (m)');
            ylabel('Y (m)');
            
            % Annotate the mass and moment of inertia
            text(0, 0, sprintf('Mass: %.2f kg\nInertia: %.2f kg·m²', obj.mass, obj.momentOfInertia), ...
                 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
                 'BackgroundColor', 'w', 'EdgeColor', 'k');
        end
    end
end
