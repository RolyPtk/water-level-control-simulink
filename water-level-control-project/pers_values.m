clc; clear;

% variab initiale / date 
k1 = 0.624;
k2 = -0.015;
k3 = -0.0006;
k = 0.032; %given
k11 = k2^2 + 4*(k-k3)*k1;
k12 = 8*(k-k3);
k13 = 2*(k-k3);
keta = 8*1e-5;
S = 332.5;
C = 6.8; %given
ua0 = 5.2; %givn

% identificare
q0 = 27.26;
q1 = 30.33;
ua1 = ua0 / 10 + ua0;
h0 = 16.07;
h1 = 19.89;
delta_h = h1 - h0; %dif dintre h intre 0-5.2V si h intre 5.2-5.72V
delta_ua = ua1 - ua0; %dif de tensiuni in regimul de functionare
delta_q = q1 - q0;
kp = delta_h / (3 * delta_ua);
h_tp = h0 + 0.63 * delta_h;
Tp = 150; % aproximat din figura
Hp = tf(kp,[Tp 1]);

% control PI - clasica
T0 = Tp/4;
H0 = tf(1,[T0 1]);
Hr = minreal( (1/Hp) * H0 / (1 - H0));
P = 1.75;
I = P / Tp;

% control avansat - feedforward

To=Tp/4;
Kr=Tp/kp/To;
Ti=Tp;
k_comp = delta_h/delta_q*delta_ua/delta_h;

%% cascade

% inner

P_inner = 0.0711;
Tp_inner = 0.42;
I_inner = P_inner / Tp_inner;

% extern

Tp = 420;
P_extern = 21.09;
I_extern = P_extern / Tp;


%% controller propriu

mpcobj = mpc(Hp,0.1);
mpcobj.Model.Nominal.U = ua0;
mpcobj.Model.Nominal.Y = h0;
