function F_t = dynamic_repulsive_potential(leader_position, position_obs, k_rep_p,k_rep_v, r_safe_min,max_omega_leader,velocity_obs,leader_velocity)
    % Calculate the repulsive potential and force for multiple obstacles
    % Number of obstacles
    num_obs = size(position_obs, 1);

    % Initialize repulsive force from relative position and relative
    % velocity
    F_rep_p = [0, 0];
    F_rep_v = [0, 0];
    %defining constants that will be used in r_safe
    kv=2;
    ka=1;
    for i = 1:num_obs
        % Calculate the difference vector of position and velocity for each obstacle
        p_relative =position_obs(i,:)-leader_position;
        velocity_relative=leader_velocity-velocity_obs(i,:);
        % Calculate the distance for each obstacle
        dist_relative = norm(p_relative);
        %****note the difference of relativity between prel and vrel****
        delta=acos(dot(p_relative,velocity_relative)/(norm(p_relative)*norm(velocity_relative)));
        r_var_safe=(kv/(ka+max_omega_leader))*norm(velocity_relative)*cos(delta);

        %calculating r_safe. if delta is greater than pi/2 then obstacle is
        %not very dangerous
        if cos(delta)<0
            r_safe=r_safe_min;
        else
            r_safe=r_safe_min+r_var_safe;
        end
        

        %now we define threat level of obstacles
        if cos(delta)>0
            TH_level=(1/dist_relative-1/r_safe)*norm(velocity_relative)*cos(delta);
        else
            TH_level=0;%with this correction the urge of repulsive force to an obstacle that go away from robot disappear
        end     
              
        
        if (dist_relative < r_safe)  && (cos(delta)>0) 
            % Update repulsive_position force
            F_rep_p=F_rep_p+k_rep_p*TH_level*-p_relative/(dist_relative);
            F_rep_v=F_rep_v+k_rep_v*TH_level*((-p_relative/dist_relative)*(1/cos(delta))+velocity_relative/norm(velocity_relative));
        else
            F_rep_p=F_rep_p+0;
            F_rep_v=F_rep_v+0;
        end
    end
    F_t=F_rep_p+F_rep_v;
end