% function [v, omega, E] = controller(POS_d, POS)
function [v, E] = sim_controller(POS_d, POS)
    % Parames
    % omega_max = 0.3;
    v_max = 0.3;

    % Position errors
    ex = POS_d(1) - POS(1);
    ey = POS_d(2) - POS(2);

    % % Compute desired heading angle using atan2
    % theta_d = atan2(ey, ex); 
    % 
    % Compute angle error and normalize it to [-pi, pi]
    % etheta = atan2(sin(theta_d - POS(3)), cos(theta_d - POS(3)));

    % P-gains
    p_x = 3.7;
    % p_omega = 0.5;

    % Compute velocity based on Euclidean distance
    v_val = p_x * sqrt(ex^2 + ey^2);

    % Compute angular velocity with bounded control
    % omega_val = etheta * p_omega;
    % omega = sign(omega_val) * min(abs(omega_val), omega_max); 

    % Apply stop condition if turning too much
    % if abs(omega) > 0.95 * omega_max
        % v = 0;
        % v = min(v_val, v_max);
    % else
        % v = min(v_val, v_max);
        % if abs(v) < 0.8 * v_max
        %     omega = 0;
        % end
    % end
    v = min(v_val, v_max);
    E = [ex, ey];
    % E = [ex, ey, etheta];
end
