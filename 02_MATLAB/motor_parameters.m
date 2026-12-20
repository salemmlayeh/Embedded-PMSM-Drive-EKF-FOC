%% FOC Controller Parameters

foc.fsw = 20e3;
foc.Ts = 1/foc.fsw;

foc.fc_current = 500;
foc.wc_current = 2*pi*foc.fc_current;

foc.Kpd = motor.Ld*foc.wc_current;
foc.Kid = motor.Rs*foc.wc_current;

foc.Kpq = motor.Lq*foc.wc_current;
foc.Kiq = motor.Rs*foc.wc_current;

foc.Vmax = motor.Vdc/2;

foc.Id_ref = 0;
foc.Iq_ref = 1;