function tc = compute_time_constants(vehicle_param, V)
% compute_time_constants  Characteristic time scales of the vehicle model and
%                         linearised stability analysis with/without relaxation.
%
%   tc = compute_time_constants(vehicle_param, V)
%
%   V = forward speed about which the model is linearised [m/s]
%
% All results are for small perturbations about straight-ahead driving at
% speed V (linear tyres, no saturation). They indicate orders of magnitude;
% in the limit-handling regime the effective stiffnesses are lower and the
% body dynamics slower.

%% Parameters
m   = vehicle_param.M;            % vehicle mass [kg]
Iz  = vehicle_param.Izz;          % yaw inertia [kgm^2]
a   = vehicle_param.a;            % COG - front axle [m]
b   = vehicle_param.b;            % COG - rear axle [m]
Cf  = 2*vehicle_param.Cy_f;       % front axle cornering stiffness [N/rad]
Cr  = 2*vehicle_param.Cy_r;       % rear axle cornering stiffness [N/rad]
Cx  = vehicle_param.Cx_r;         % longitudinal slip stiffness, one rear tyre [N]
Iw  = vehicle_param.I_w;          % wheel inertia [kgm^2]
rw  = vehicle_param.r_w;          % wheel radius [m]
tr  = vehicle_param.tr;           % rear track width [m]
sig = vehicle_param.sigma_y;      % relaxation length [m]
K   = vehicle_param.K_tv;         % TV yaw-rate feedback gain [Nm/(rad/s)]
u   = V;

%% 1. Relaxation delay
tc.sigma_c = sig/u;                                   % [s]

%% 2. Body motion (linear single-track model, no TV, no relaxation)
tc.tau_v = m*u/(Cf + Cr);                             % lateral motion [s]
tc.tau_r = Iz*u/(a^2*Cf + b^2*Cr);                    % yaw motion [s]
A_body = [-(Cf+Cr)/(m*u),       -(a*Cf-b*Cr)/(m*u) - u;
          -(a*Cf-b*Cr)/(Iz*u),  -(a^2*Cf+b^2*Cr)/(Iz*u)];
tc.eig_body = eig(A_body);

%% 3. Wheel spin and longitudinal slip
tc.tau_w  = Iw*u/(rw^2*Cx);                           % wheel-slip time constant [s]
tc.zeta_w = 0.5*sqrt(tc.tau_w/tc.sigma_c);            % damping, wheel loop + relaxation [-]
tc.wn_w   = 1/sqrt(tc.tau_w*tc.sigma_c);              % natural frequency [rad/s]

%% 4. Torque vectoring
% The torque command dT = K*(r_ref - r) is algebraic: it has no time constant
% of its own. It acts on the yaw motion through the wheel (tau_w) and the
% longitudinal force build-up (sigma_c). Unsaturated, it adds the yaw damping
% K*tr/rw [Nm/(rad/s)] to the tyre yaw damping (a^2*Cf + b^2*Cr)/u.
tc.yaw_damping_tyres = (a^2*Cf + b^2*Cr)/u;
tc.yaw_damping_TV    = K*tr/rw;
tc.tau_r_TV          = Iz/(tc.yaw_damping_tyres + tc.yaw_damping_TV);   % [s]

%% 5. Linearised closed-loop model: eigenvalues for the four cases
cases = {0, false; 0, true; K, false; K, true};
names = {'no TV, no relaxation', 'no TV, relaxation', ...
         sprintf('TV (K = %g), no relaxation', K), sprintf('TV (K = %g), relaxation', K)};
tc.eig_cases = cell(4,1);
for c = 1:4
    tc.eig_cases{c} = eig(linear_model(cases{c,1}, cases{c,2}));
end

%% Print
fprintf('\n===== Characteristic time scales at V = %.1f m/s =====\n', u);
fprintf('Relaxation delay          sigma_c = sigma/V          = %6.1f ms\n', 1e3*tc.sigma_c);
fprintf('Body lateral motion       tau_v = m u/(Cf+Cr)        = %6.1f ms\n', 1e3*tc.tau_v);
fprintf('Body yaw motion           tau_r = Iz u/(a^2Cf+b^2Cr) = %6.1f ms\n', 1e3*tc.tau_r);
fprintf('Body eigenvalues (no TV)  %s  ->  time constants %s ms\n', ...
        mat2str(round(real(tc.eig_body).',2)), mat2str(round(-1e3./real(tc.eig_body).',1)));
fprintf('Wheel slip                tau_w = Iw u/(rw^2 Cx)     = %6.1f ms\n', 1e3*tc.tau_w);
fprintf('Wheel loop + relaxation   zeta = %.2f, f_n = %.1f Hz\n', tc.zeta_w, tc.wn_w/(2*pi));
fprintf('Yaw damping: tyres %.0f, TV %.0f Nm/(rad/s) -> yaw time constant with TV = %.1f ms\n', ...
        tc.yaw_damping_tyres, tc.yaw_damping_TV, 1e3*tc.tau_r_TV);
fprintf('\nLinearised closed-loop eigenvalues (oscillatory modes: damping ratio, frequency):\n');
for c = 1:4
    ev = tc.eig_cases{c};
    fprintf('  %-32s', names{c});
    for e = ev(imag(ev) >= 0).'
        if abs(imag(e)) < 1e-6
            fprintf('  %7.1f', real(e));
        else
            fprintf('  %6.1f%+6.1fi (zeta=%.2f, %.1f Hz)', real(e), imag(e), ...
                    -real(e)/abs(e), abs(e)/(2*pi));
        end
    end
    fprintf('\n');
end
fprintf('(Linearised about straight-ahead driving; indicative only for the nonlinear manoeuvre.)\n\n');

%% ---- Linearised model: lateral + yaw body motion, rear wheel speed difference,
%       optional first-order lag (relaxation) on Fy (front/rear axle) and on dFx.
    function A = linear_model(Kc, relax)
        % dw  = half the difference of the rear wheel speeds (right - left) [rad/s]
        % dFx = half the difference of the rear longitudinal forces [N]
        % ds  = (rw*dw - r*tr/2)/u   difference in longitudinal slip
        if ~relax
            % x = [v; r; dw]
            A = [-(Cf+Cr)/(m*u),      -(a*Cf-b*Cr)/(m*u) - u,                         0;
                 -(a*Cf-b*Cr)/(Iz*u), (-(a^2*Cf+b^2*Cr)/u - Cx*tr^2/(2*u))/Iz,        Cx*rw*tr/(u*Iz);
                  0,                  (-Kc + rw*Cx*tr/(2*u))/Iw,                     -rw^2*Cx/(u*Iw)];
        else
            % x = [v; r; Fyf; Fyr; dw; dFx]
            k = u/sig;
            A = [ 0,          -u,             1/m,  1/m,  0,          0;
                  0,           0,             a/Iz, -b/Iz, 0,         tr/Iz;
                 -k*Cf/u,     -k*Cf*a/u,      -k,    0,    0,          0;
                 -k*Cr/u,      k*Cr*b/u,       0,   -k,    0,          0;
                  0,          -Kc/Iw,          0,    0,    0,         -rw/Iw;
                  0,          -k*Cx*tr/(2*u),  0,    0,    k*Cx*rw/u, -k];
        end
    end
end