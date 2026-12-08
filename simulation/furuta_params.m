g = 9.81;

L0 = 0.14823;
J0 = 0.0003507;

m1 = 0.044509;
l1 = 0.1071;
J1 = 0.00012715;

b0 = 0.003;
b1 = 0.0001;

tau_max = 0.2;
angle_limit = 45 * pi / 180;

theta1_down = -0.1765;
theta1_up = pi + theta1_down;

J0_hat = J0 + m1 * L0^2;
J1_hat = J1 + m1 * l1^2;
H = m1 * L0 * l1;
D = J0_hat * J1_hat - H^2;

A = [0, 0, 1, 0;
     0, 0, 0, 1;
     0, (H * m1 * g * l1) / D, -(J1_hat * b0) / D, -(H * b1) / D;
     0, (J0_hat * m1 * g * l1) / D, -(H * b0) / D, -(J0_hat * b1) / D];

B = [0; 0; J1_hat / D; H / D];

sys_pend = minreal(tf(ss(A, B, [0 1 0 0], 0)));
ol_poles = pole(sys_pend)

p_pid = [-120, -8, -0.5];
c_pid = poly(p_pid) * D;
Kd = (c_pid(2) - (J0_hat * b1 + J1_hat * b0)) / H;
Kp = (c_pid(3) - b0 * b1 + J0_hat * m1 * g * l1) / H;
Ki = (c_pid(4) + b0 * m1 * g * l1) / H;

K_pid = [Kp, Ki, Kd];

% استبدل سطر p_pp وسطر K_pp في سكريبت البيانات بالتالي:
p_pp = [-0.9+1.1j, -0.9-1.1j, -10, -16];
K_pp = place(A, B, p_pp);

Q = diag([0.05, 20, 0.05, 0.5]);
R = 100;
K_lqr = lqr(A, B, Q, R);
%% HIL Hardware Placeholders (تتعاير لما الهاردوير يجهز)
Ts_hil       = 0.005;   % 200 Hz للـ Arduino Mega
PPR_motor    = 1000;    % يتعدل بعد عدّ نبضات لفة كاملة للموتور (4x Quadrature)
PPR_pend     = 2400;    % يتعدل حسب دقة إنكودر البندول (مثلاً 600 PPR * 4 = 2400)
K_tau2pwm    = 1200;    % معامل تحويل العزم إلى PWM (يتعاير عملياً)
pwm_deadzone = 25;      % أقل PWM يبدأ عنده الموتور يتحرك (يتعاير عملياً) 
