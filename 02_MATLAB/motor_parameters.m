%% SmartDrive - PMSM Parameters

motor.Rs = 0.5;
motor.Ld = 1.5e-3;
motor.Lq = 1.5e-3;
motor.psi = 0.018;

motor.J = 1e-4;
motor.B = 1e-4;
motor.p = 4;

motor.Vdc = 24;

motor.Kt = 1.5 * motor.p * motor.psi;

disp('PMSM parameters loaded successfully');