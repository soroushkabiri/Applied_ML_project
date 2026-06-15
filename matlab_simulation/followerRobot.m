classdef followerRobot
    properties
        followers_force
    end
    
    methods
        function obj = followerRobot(followers_force)
            % Constructor to initialize robot parameters
            obj.followers_force = followers_force;  % follower robot force in the present time step
        end
        
        
        function obj = Force_Consensus(obj,M_rectang,dt,rectang_velocity,rectang_accel,N_tot_lead_foll,miuv)
            % using force consensus to update follower robot force on
            % object
            % force is a 2D vector [fx, fy] applied at the attachment point
            
            % consensus protocol
            %Fdot_i=M_rectang*rectang_accel+miuv*rectang_vel-N*Fi  N=total
            %number of robots (followers+leader)
            obj.followers_force=obj.followers_force+dt.*(repmat(M_rectang.*rectang_accel,N_tot_lead_foll-1,1)+repmat(miuv*rectang_velocity,N_tot_lead_foll-1,1)-N_tot_lead_foll.*obj.followers_force);    
        end
    end
end




