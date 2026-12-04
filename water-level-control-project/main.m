clc;

% given
k1 = 0.624;
k2 = -0.015;
k3 = -0.0006;
k = 0.035;
k11 = k2^2 + 4*(k-k3)*k1;
k12 = 8*(k-k3);
k13 = 2*(k-k3);
keta = 8*1e-5;
C = 9;

% initial op. point
ua0 = 5;
h0 = 10.5;
q0 = 29.2;
um0 = ua0 * 2.2; %2.2 din amplifier

% process iden.
h1 = 13;
delta_h = 2.5; %dif dintre h intre 0-5V si h intre 5-5.5V
delta_ua = 0.5; %dif de tensiuni in regimul de functionare (5-5.5V)
kp = delta_h / (3 * delta_ua);
h_tp = h0 + 0.63 * delta_h;
Tp = 160;
Hp = tf(kp,[Tp 1]);

% PI control
T0 = Tp/4;
H0 = tf(1,[T0 1]);

P = 2.395;
I = P / Tp;
S = 332.5;
kp1 = 9.2;

% Cascade control variables

qe0 = 29.2;

%inner
kp_inner = 10.2;
Tp_inner = 0.7325;
T_inner = 0.73;
tr_inner = 4;
T0_inner = tr_inner /4;
kr_inner = Tp_inner / kp_inner / T0_inner;
Ti_inner = Tp_inner;
P_inner = 0.07699
I_inner = 0.0947

%outer
kp_external = 0.26;
Tp_external = 260;
tr_external = 160;
Ti_external = Tp_external;
T0_external = tr_external / 4;
kr_external = Tp_external / (kp_external * T0_external);
P_external = 25.92
I_external = 0.0960
