function [V_fr, V_fl, V_rr, V_rl] = get_wheel_velocities(vehicle_param, inputs, X, k)

V_fr = zeros(3, 1);
V_fl = zeros(3, 1);
V_rr = zeros(3, 1);
V_rl = zeros(3, 1);

phi = X(3);
delta = inputs.delta(k);
dofs = vehicle_param.n_dofs;

% Vehicle velocities in local vehicle frame
V_long =  X(dofs+1)*cos(phi) + X(dofs+2)*sin(phi);
V_lat  = -X(dofs+1)*sin(phi) + X(dofs+2)*cos(phi);

% Front wheel velocities in front wheel frame (rotated by steering angle delta)
V_fr(1) =  (V_long + X(dofs+3)*vehicle_param.tf/2)*cos(delta) + (V_lat + X(dofs+3)*vehicle_param.a)*sin(delta); % longitudinal -> -tf/2
V_fr(2) = -(V_long + X(dofs+3)*vehicle_param.tf/2)*sin(delta) + (V_lat + X(dofs+3)*vehicle_param.a)*cos(delta); % lateral
V_fr(3) = atan2(V_fr(2), V_fr(1)); % slip angle (beta_f)

V_fl(1) =  (V_long - X(dofs+3)*vehicle_param.tf/2)*cos(delta) + (V_lat + X(dofs+3)*vehicle_param.a)*sin(delta); % longitudinal -> -tf/2
V_fl(2) = -(V_long - X(dofs+3)*vehicle_param.tf/2)*sin(delta) + (V_lat + X(dofs+3)*vehicle_param.a)*cos(delta); % lateral
V_fl(3) = atan2(V_fl(2), V_fl(1)); % slip angle (beta_f)

% Rear wheel velocities in rear wheel frames (aligned with vehicle frame)
V_rr(1) = V_long + vehicle_param.tr/2*X(dofs+3); % longitudinal -> -tr/2
V_rr(2) = V_lat - X(dofs+3)*vehicle_param.b;  % lateral
V_rr(3) = atan2(V_rr(2), V_rr(1));         % slip angle (beta_r)

V_rl(1) = V_long - vehicle_param.tr/2*X(dofs+3);  % longitudinal -> +tr/2
V_rl(2) = V_lat - X(dofs+3)*vehicle_param.b;  % lateral
V_rl(3) = atan2(V_rl(2), V_rl(1));         % slip angle (beta_r)

end