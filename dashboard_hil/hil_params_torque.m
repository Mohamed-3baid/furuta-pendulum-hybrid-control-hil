%% ===== 1. بارامترات الذراع والبندول (من الـ CAD) =====
g  = 9.81;
L0 = 0.14823;   J0 = 0.0003507;
m1 = 0.044509;  l1 = 0.1071;   J1 = 0.00012715;
b0 = 0.003;     b1 = 0.0001;
theta1_up = 0;
%% ===== 2. بيانات موتور JGA25-370 (200 RPM) =====
V_rated    = 12;                 % الجهد المقنن للموتور (V)
V_supply   = 12;                 % جهد التغذية الفعلي للدرايفر (V)
w_nl       = 200 * 2*pi / 60;    % السرعة بدون حمل (rad/s)
tau_stall  = 0.30;               % عزم التوقف عند V_rated (N.m) (~3 kg.cm)
gear_N     = 30;                 % نسبة التروس (تقريبية)
Jm_rotor   = 1e-6;               % قصور الدوّار (kg.m^2)
Tm_meas    = [];                 % لو قست ثابت زمن الذراع لوحدها (ثانية)، اكتبه هنا

%% ===== 3. بارامترات الـ HIL والمعايرة =====
Ts_hil       = 0.005;            % 200 Hz للـ Arduino Mega
PPR_motor    = 1960;
PPR_pend     = 2400;
pwm_deadzone = 10;               %LQR-> 10      PP-> 3       PID-> 
 
%% ===== 4. مصفوفات الـ State-Space (المدخل = العزم tau_cmd) =====
% بيدخل فيها تخميد الـ Back-EMF (b_m) وقصور الجيربوكس المنعكس (Jm_rotor * gear_N^2)
b_m    = tau_stall / w_nl;
b0_tot = b0 + b_m;

if isempty(Tm_meas)
    J0_tot = J0 + Jm_rotor * gear_N^2;
else
    J0_tot = b0_tot * Tm_meas;
end

J0_hat = J0_tot + m1 * L0^2;
J1_hat = J1 + m1 * l1^2;
H      = m1 * L0 * l1;
D      = J0_hat * J1_hat - H^2;

A = [0, 0, 1, 0;
     0, 0, 0, 1;
     0, (H*m1*g*l1)/D,      -(J1_hat*b0_tot)/D, -(H*b1)/D;
     0, (J0_hat*m1*g*l1)/D, -(H*b0_tot)/D,      -(J0_hat*b1)/D];

B = [0; 0; J1_hat/D; H/D];       % المدخل = العزم (N.m)

sys_pend = minreal(tf(ss(A, B, [0 1 0 0], 0)));
ol_poles = pole(sys_pend)

%% ===== 5. تصميم الكنترولر (استخدم K_lqr في Simulink) =====
% LQR (الأنعم والأكثر استقراراً على الهاردوير)
Q         = diag([10.0, 20, 1.2, 0.02]);   % شدّينا إرجاع الذراع للضعف
R         = 500;
K_lqr     = lqr(A, B, Q, R)

% Pole Placement (للمقارنة فقط - أعنف شوية على الهاردوير)
p_pp = eig(A - B*K_lqr) * 1.05;
K_pp = place(A, B, p_pp)

%% ===== 6. معامل تحويل العزم -> PWM =====
K_tau2pwm_calc = (255 - pwm_deadzone) / (tau_stall * V_supply / V_rated);
K_tau2pwm      = 350;            % بداية هادية لتقليل الرجفة (ارفعها لـ 700 لو الذراع بطيء)

%% ===== إضافة PID وتوافق زمن التفاضل للـ HIL =====


Kp    = 1.4;     Ki = 0.1;    Kd = 0.15;   % PID على البندول
K_th  = -0.10;   K_dth = -0.08;            % PD على الذراع (نفس إشارة K_lqr)
K_pid = [Kp, Ki, Kd, K_th, K_dth]