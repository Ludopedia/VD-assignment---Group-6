function    [s, sign_Fx] = calc_slip(Vx, omega_R)
%
%   This function calculates the tyre slip which is necessary for
%   determining the tyre-forces. This function has to be adjusted to the
%   tyre-model used. 
% 
%   Vx = longitudinal vehicle velocity
%   omega_R = omega*r_w
%
%   s = tyre slip (between 0 and 1)
%   sign_Fx = sign for resulting force due to tyre slip (-1 or 1)

%error('Add equations for slip here')

if abs(Vx) >= abs(omega_R) && Vx ~=0 % 
    
      % Braking: vehicle moves faster than the wheel circumference speed
    s = (abs(Vx) - abs(omega_R)) / abs(Vx);

    sign_Fx = -sign(Vx);

elseif abs(omega_R) > abs(Vx)
    
    % Driving: wheel circumference speed exceeds vehicle speed
    s = (abs(omega_R) - abs(Vx)) / abs(omega_R);

    sign_Fx = sign(omega_R);
    
else % Vx = omega_R = 0
       
    % Both velocities are zero
    s = 0;

    sign_Fx = 0;
    
end

end