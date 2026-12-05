%% SmartDrive - Open Loop PMSM Simulation

clear;
clc;
close all;

motor_parameters;

%% Initial conditions
% x = [id; iq; wm; theta_e]

x0 = [0; 0; 0; 0];

%% Simulation

tspan = [0 1];

[t, x] = ode45(@(t,x) ...
    pmsm_model(t,x,motor), tspan, x0);

%% State variables

id = x(:,1);
iq = x(:,2);
wm = x(:,3);
theta_e = x(:,4);

%% Speed conversion: rad/s to RPM

rpm = wm * 60/(2*pi);

%% Electromagnetic torque

Te = 1.5 * motor.p .* ...
    (motor.psi .* iq + ...
    (motor.Ld-motor.Lq).*id.*iq);

%% Load torque

TL = 0.15 * (t >= 0.5);

%% Visualization

figure('Name','SmartDrive - PMSM Model');

subplot(2,2,1);
plot(t,id,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Current (A)');
title('Direct Current id');

subplot(2,2,2);
plot(t,iq,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Current (A)');
title('Quadrature Current iq');

subplot(2,2,3);
plot(t,rpm,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Speed (RPM)');
title('Motor Speed');

subplot(2,2,4);
plot(t,Te,'LineWidth',1.5);
hold on;
plot(t,TL,'--','LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Torque (Nm)');
legend('Motor torque','Load torque');
title('Electromagnetic Torque');

%% Nonlinear PMSM model

function dx = pmsm_model(t,x,m)

    id = x(1);
    iq = x(2);
    wm = x(3);

    we = m.p * wm;

    % Applied dq voltages
    vd = 0;
    vq = 10 * min(t/0.15,1);

    % Mechanical disturbance
    TL = 0.15 * (t >= 0.5);

    % Electrical dynamics
    did = (vd - m.Rs*id ...
        + we*m.Lq*iq)/m.Ld;

    diq = (vq - m.Rs*iq ...
        - we*(m.Ld*id+m.psi))/m.Lq;

    % Electromagnetic torque
    Te = 1.5*m.p*(m.psi*iq ...
        +(m.Ld-m.Lq)*id*iq);

    % Mechanical dynamics
    dwm = (Te-TL-m.B*wm)/m.J;

    dtheta = we;

    dx = [did; diq; dwm; dtheta];

end