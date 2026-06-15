function F_att = attractive_potential(leader_position, goal_position, k_att)
    % Calculate the attractive potential and force of leader
    diff = leader_position - goal_position;
    U_att = 0.5 * k_att * norm(diff)^2;
    F_att = -k_att * diff;
end