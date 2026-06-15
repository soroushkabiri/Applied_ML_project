function [v_d,omega_d] =dynamic_APF_velocity_control(leader_position, goal_position, position_obs, k_att, k_rep_p,k_rep_v, d0,max_v_leader,max_omega_leader,dt,velocity_obs,leader_velocity)
    
    F_att = attractive_potential(leader_position, goal_position, k_att);
                
    F_rep = dynamic_repulsive_potential(leader_position, position_obs, k_rep_p,k_rep_v, d0,max_omega_leader,velocity_obs,leader_velocity);
         
    % Total force
    F_total = F_att + F_rep;
    % Convert resultant force to velocity commands
    theta_d = atan2(F_total(2), F_total(1));
    % Desired heading angle
    v_d = F_total/10;
    if norm(v_d) > max_v_leader 
        v_d = v_d / norm(v_d) * max_v_leader;
    end
    % Linear velocity 
    current_theta = atan2(leader_position(2), leader_position(1));
    % Current heading angle 
    omega_d = (theta_d - current_theta)/dt;
    % Angular velocity
    % Ensure the angular velocity is within range
    omega_d = sign(omega_d) * min(abs(omega_d), max_omega_leader);
       
end
