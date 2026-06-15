classdef leaderRobot
    properties
        max_v_leader
        max_omega_leader
        % For PID control
        integral_error_v = 0;
        integral_error_omega = 0;
        previous_error_v = 0;
        previous_error_omega = 0;
    end
    
    methods
        function obj = leaderRobot(max_v_leader,max_omega_leader)
            % Constructor to initialize robot parameters
            obj.max_v_leader=max_v_leader;
            obj.max_omega_leader=max_omega_leader;
        end
        
        function [leader_force,leader_torque] = apply_Force_torque_leader_trad_APF(obj,position_rectang,velocity_rectang,angular_velocity_rectang,goal_position,position_obs,k_att,k_rep,d0,dt,Kp_force, Ki_force, Kd_force, Kp_torque, Ki_torque, Kd_torque)
            [v_d,omega_d] =trad_APF_velocity_control(position_rectang, goal_position, position_obs, k_att, k_rep, d0,obj.max_v_leader,obj.max_omega_leader,dt);

           % leader_force=K_force*(v_d-velocity_rectang);
            %leader_torque=K_torque*(omega_d-angular_velocity_rectang); 
            % Compute errors
            error_v = v_d - velocity_rectang;
            error_omega = omega_d - angular_velocity_rectang;
            % Update integral errors
            obj.integral_error_v = obj.integral_error_v + error_v * dt;
            obj.integral_error_omega = obj.integral_error_omega + error_omega * dt;
            % Compute derivative errors
            derivative_error_v = (error_v - obj.previous_error_v) / dt;
            derivative_error_omega = (error_omega - obj.previous_error_omega) / dt;

             % PID force and torque
            leader_force = Kp_force * error_v + Ki_force * obj.integral_error_v + Kd_force * derivative_error_v;
            leader_torque = Kp_torque * error_omega + Ki_torque * obj.integral_error_omega + Kd_torque * derivative_error_omega;
            % Update previous errors
            obj.previous_error_v = error_v;
            obj.previous_error_omega = error_omega;  
            
        end
        function [leader_force,leader_torque] = apply_Force_torque_leader_dynamic_APF(obj,position_rectang,velocity_rectang,angular_velocity_rectang,goal_position,position_obs,k_att,k_rep_p,k_rep_v,d0,dt,Kp_force, Ki_force, Kd_force, Kp_torque, Ki_torque, Kd_torque,velocity_obs)
            [v_d,omega_d] =dynamic_APF_velocity_control(position_rectang, goal_position, position_obs, k_att, k_rep_p,k_rep_v, d0,obj.max_v_leader,obj.max_omega_leader,dt,velocity_obs,velocity_rectang);
            %leader_force=K_force*(v_d-velocity_rectang);
            %leader_torque=K_torque*(omega_d-angular_velocity_rectang);
             % Compute errors
            error_v = v_d - velocity_rectang;
            error_omega = omega_d - angular_velocity_rectang;
            % Update integral errors
            obj.integral_error_v = obj.integral_error_v + error_v * dt;
            obj.integral_error_omega = obj.integral_error_omega + error_omega * dt;
            % Compute derivative errors
            derivative_error_v = (error_v - obj.previous_error_v) / dt;
            derivative_error_omega = (error_omega - obj.previous_error_omega) / dt;

             % PID force and torque
            leader_force = Kp_force * error_v + Ki_force * obj.integral_error_v + Kd_force * derivative_error_v;
            leader_torque = Kp_torque * error_omega + Ki_torque * obj.integral_error_omega + Kd_torque * derivative_error_omega;
            % Update previous errors
            obj.previous_error_v = error_v;
            obj.previous_error_omega = error_omega;  
            

                     
        end
    end
end
