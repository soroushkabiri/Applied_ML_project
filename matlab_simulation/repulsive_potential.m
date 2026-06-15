function F_rep = repulsive_potential(leader_position, position_obs, k_rep, d0)
    % Calculate the repulsive potential and force for multiple obstacles
    % Number of obstacles
    num_obs = size(position_obs, 1);

    % Initialize repulsive potential and force
    U_rep = 0;
    F_rep = [0, 0];
    
    for i = 1:num_obs
        % Calculate the difference vector for each obstacle
        diff = leader_position - position_obs(i,:);
        
        % Calculate the distance for each obstacle
        dist = norm(diff);
        
        if dist <= d0
            % Update repulsive potential
            U_rep = U_rep + 0.5 * k_rep * (1/dist - 1/d0)^2;
            
            % Update repulsive force
            F_rep = F_rep + k_rep * (1/dist - 1/d0) * (1/dist^2) * (diff / dist);
        end
    end
end
