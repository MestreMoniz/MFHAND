clc; clear; close all; memory;

%% ========================================================
% CARREGAR DADOS
% =========================================================
% Estes dados continuam disponíveis para comparação e/ou futuras validações.
load('datasets_arx.mat')

u     = double(u(:));
y_pos = double(y_pos(:));
y_vel = double(y_vel(:));

%% ========================================================
% OBJETIVO GLOBAL DO SCRIPT
% =========================================================
% 1) Construir um modelo discreto de posição sem atraso explícito.
% 2) A partir dele, obter um modelo estruturado de velocidade.
% 3) Construir e verificar um observador que usa apenas posição medida.
% 4) Manter os testes já existentes aos modelos de posição e velocidade:
%    - relay na posição
%    - simulação em malha fechada no modelo de posição
%    - relay na velocidade
%    - simulação em malha fechada no modelo de velocidade
% 5) Acrescentar controlo em cascata:
%    posição -> referência de velocidade -> PWM
%    comparando duas soluções para a velocidade de feedback:
%    - observador
%    - diferença discreta p(k)-p(k-1)/Ts

%% ========================================================
% 1. CONSTRUIR G_pos A PARTIR DO MODELO ARX IDENTIFICADO
% =========================================================
load('arx312.mat')

Ts = 0.02;

% Extrair numerador e denominador do ARX identificado.
[num_arx, den_arx] = tfdata(arx312, 'v');

% Atraso identificado no ARX.
nk = 2;

% Remover o atraso explícito do numerador.
num_eff = num_arx(nk+1:end);

% Manter apenas o denominador dinâmico de 3ª ordem.
den_eff = den_arx(1,1:4);

% Modelo de posição sem atraso explícito.
G_pos = tf(num_eff, den_eff, Ts);

disp("Modelo de posição sem atraso explícito:")
G_pos

%% ========================================================
% 2. EXTRAIR COEFICIENTES E OBTER G_vel
% =========================================================
% O denominador de G_pos fica na forma:
% A_pos(z) = z^3 + A1*z^2 + A2*z + A3
A1 = den_eff(2);
A2 = den_eff(3);
A3 = den_eff(4);

% O numerador ficou na forma B_pos*z.
% Como o MATLAB usa potências descendentes de z, o coeficiente de z é
% o primeiro elemento do vetor num_eff.
B_pos = num_eff(1);

% Relação teórica usada:
% G_pos(z) = [(b2*Ts)/(z-1)] * [(b1*z)/(z^2 + a1*z + a2)]
%
% Expandindo o denominador:
% (z-1)(z^2 + a1*z + a2)
% = z^3 + (a1-1)z^2 + (a2-a1)z - a2
%
% Igualando a:
% z^3 + A1*z^2 + A2*z + A3
%
% obtemos:
% A1 = a1 - 1
% A2 = a2 - a1
% A3 = -a2

a2 = -A3;
a1 = A1 + 1;

disp("Verificação de consistência: A2 original vs (a2-a1)")
disp([A2, (a2 - a1)])

% =========================================================
% CÁLCULO DO GANHO ESTÁTICO DO MODELO DE VELOCIDADE
% =========================================================
% Ganho físico medido experimentalmente:
% K = v/u
% com velocidade média medida num ensaio 0 -> 23.
delta_h = 23 - 0;      % passos
delta_t = 1.578;       % s
v_media = delta_h / delta_t;

u_static = 210;
K_static = v_media / u_static;

% Para z = 1:
% G_vel(1) = b1 / (1 + a1 + a2) = K_static
b1 = K_static * (1 + a1 + a2);

% Do numerador de G_pos:
% B_pos = b1*b2*Ts
b2 = B_pos / (b1 * Ts);

num_vel = [b1 0];
den_vel = [1 a1 a2];
G_vel = tf(num_vel, den_vel, Ts);

disp("Modelo de velocidade obtido:")
G_vel

%% ========================================================
% 3. MODELO ESTRUTURADO POSIÇÃO + VELOCIDADE PARA OBSERVADOR
% =========================================================
% Estados escolhidos:
% x1 = posição atual
% x2 = velocidade atual
% x3 = velocidade anterior
%
% Dinâmica:
% pos(k+1) = pos(k) + b2*Ts*vel(k)
% vel(k+1) = -a1*vel(k) - a2*vel(k-1) + b1*u(k)
% vel_old(k+1) = vel(k)

Aobs = [1,      b2*Ts,   0;
        0,      -a1,    -a2;
        0,       1,      0];

Bobs = [0;
        b1;
        0];

Cobs = [1 0 0];   % só medimos posição
Cvel = [0 1 0];   % velocidade real do modelo estruturado
Dobs = 0;

disp("Matriz A do modelo estruturado / observador:")
disp(Aobs)
disp("Matriz B do modelo estruturado / observador:")
disp(Bobs)
disp("Matriz C (posição medida):")
disp(Cobs)

%% ========================================================
% 4. VERIFICAÇÃO DE OBSERVABILIDADE
% =========================================================
O = obsv(Aobs, Cobs);

fprintf('\n===== VERIFICAÇÃO DE OBSERVABILIDADE =====\n');
disp('Matriz de observabilidade O:')
disp(O)

fprintf('rank(O)         = %d\n', rank(O));
fprintf('rank(O,1e-12)   = %d\n', rank(O, 1e-12));
fprintf('det(O)          = %.12e\n', det(O));
fprintf('cond(O)         = %.12e\n', cond(O));

if rank(O) < size(Aobs,1)
    warning('O sistema aparece como não observável na forma atual.');
else
    disp('Sistema observável na forma atual.');
end

%% ========================================================
% 5. ESCALA NUMÉRICA (OPCIONAL)
% =========================================================
% Se o sistema estiver muito mal condicionado, podemos escalar estados.
Tscale = diag([1, 50, 50]);

Aobs_s = Tscale * Aobs / Tscale;
Bobs_s = Tscale * Bobs;
Cobs_s = Cobs / Tscale;

O_s = obsv(Aobs_s, Cobs_s);

fprintf('\n===== VERIFICAÇÃO DE OBSERVABILIDADE (ESCALADA) =====\n');
fprintf('rank(O_s)       = %d\n', rank(O_s));
fprintf('rank(O_s,1e-12) = %d\n', rank(O_s, 1e-12));
fprintf('det(O_s)        = %.12e\n', det(O_s));
fprintf('cond(O_s)       = %.12e\n', cond(O_s));

%% ========================================================
% 6. GANHO DO OBSERVADOR
% =========================================================
% Polos do observador dentro do círculo unitário.
% Escolha moderada para não tornar o observador demasiado agressivo.
polos_obs = [0.0375 0.0875 0.2430];

usar_escala = false;
if rank(O) < size(Aobs,1) || cond(O) > 1e8
    usar_escala = true;
end

if usar_escala
    disp('A usar versão escalada do sistema para calcular L...');
    L_s = place(Aobs_s', Cobs_s', polos_obs)';
    L = Tscale \ L_s;
else
    disp('A usar versão não escalada do sistema para calcular L...');
    L = place(Aobs', Cobs', polos_obs)';
end

disp('Ganho do observador L:')
disp(L)

%% ========================================================
% 7. RELAY NO MODELO DE POSIÇÃO
% =========================================================
close all;

d = 210;            % amplitude do relay
epsilon_pos = 1.0;  % histerese em unidades de posição
ref_pos_relay = 20;
Tsim_relay_pos = 10;

res_relay_pos = relay_tuning_from_model(G_pos, Ts, Tsim_relay_pos, ref_pos_relay, d, epsilon_pos, 5.0);

ganhos_pos = res_relay_pos.ganhos;
tabela_pos_relay = res_relay_pos.tabela;

fprintf('\n===== RELAY - MODELO DE POSIÇÃO =====\n');
fprintf('ref = %.4f\n', ref_pos_relay);
fprintf('d = %.4f\n', d);
fprintf('epsilon = %.4f\n', epsilon_pos);
fprintf('a = %.6f\n', res_relay_pos.a);
fprintf('2a = %.6f\n', res_relay_pos.amplitude_2a);
fprintf('Pu = %.6f s\n', res_relay_pos.Pu);
fprintf('Ku = %.6f\n', res_relay_pos.Ku);

disp(tabela_pos_relay)

%% ========================================================
% 8. SIMULAÇÃO EM MALHA FECHADA NO MODELO DE POSIÇÃO
% =========================================================
G_model = G_pos;

sys_ss = ss(G_model);
[Acl, Bcl, Ccl, Dcl] = ssdata(sys_ss);

if any(abs(Dcl) > 1e-12)
    warning('O modelo de posição tem D ~= 0.');
end

referencias_pos = [0 10 20 5 15 20 0];
tempo_por_ref = 5;

Tsim_cl = tempo_por_ref * numel(referencias_pos);
t_cl = (0:Ts:Tsim_cl-Ts)';
N_cl = numel(t_cl);

r_cl = zeros(N_cl,1);
for ii = 1:numel(referencias_pos)
    idx = t_cl >= (ii-1)*tempo_por_ref & t_cl < ii*tempo_por_ref;
    r_cl(idx) = referencias_pos(ii);
end

b_ref = 1;
Nf = 10;
umin = -255;
umax = 255;

% Controlador P (posição)
paramP_pos.modo = 'P';
paramP_pos.Kp   = ganhos_pos.Kp_P;
paramP_pos.Ti   = Inf;
paramP_pos.Td   = 0;
paramP_pos.Ts   = Ts;
paramP_pos.N    = Nf;
paramP_pos.b    = b_ref;
paramP_pos.umin = umin;
paramP_pos.umax = umax;

% Controlador PI (posição)
paramPI_pos.modo = 'PI';
paramPI_pos.Kp   = ganhos_pos.Kp_PI;
paramPI_pos.Ti   = ganhos_pos.Ti_PI;
paramPI_pos.Td   = 0;
paramPI_pos.Ts   = Ts;
paramPI_pos.N    = Nf;
paramPI_pos.b    = b_ref;
paramPI_pos.umin = umin;
paramPI_pos.umax = umax;

% Controlador PID (posição)
paramPID_pos.modo = 'PID';
paramPID_pos.Kp   = ganhos_pos.Kp_PID;
paramPID_pos.Ti   = ganhos_pos.Ti_PID;
paramPID_pos.Td   = ganhos_pos.Td_PID;
paramPID_pos.Ts   = Ts;
paramPID_pos.N    = Nf;
paramPID_pos.b    = b_ref;
paramPID_pos.umin = umin;
paramPID_pos.umax = umax;

[yP_pos, uP_pos]     = simular_malha_universal(Acl, Bcl, Ccl, Dcl, r_cl, paramP_pos);
[yPI_pos, uPI_pos]   = simular_malha_universal(Acl, Bcl, Ccl, Dcl, r_cl, paramPI_pos);
[yPID_pos, uPID_pos] = simular_malha_universal(Acl, Bcl, Ccl, Dcl, r_cl, paramPID_pos);

fprintf('\n===== CONTROLOS USADOS - MODELO DE POSIÇÃO =====\n');
fprintf('\n[P]\nKp = %.6f\n', paramP_pos.Kp);
fprintf('\n[PI]\nKp = %.6f\nTi = %.6f\n', paramPI_pos.Kp, paramPI_pos.Ti);
fprintf('\n[PID]\nKp = %.6f\nTi = %.6f\nTd = %.6f\n', paramPID_pos.Kp, paramPID_pos.Ti, paramPID_pos.Td);

plot_controlador_individual(t_cl, r_cl, yP_pos,   uP_pos,   'Controlador P - Posição',   'Saída Posição');
plot_controlador_individual(t_cl, r_cl, yPI_pos,  uPI_pos,  'Controlador PI - Posição',  'Saída Posição');
plot_controlador_individual(t_cl, r_cl, yPID_pos, uPID_pos, 'Controlador PID - Posição', 'Saída Posição');

met_P_pos   = calcular_metricas(r_cl, yP_pos,   uP_pos,   Ts);
met_PI_pos  = calcular_metricas(r_cl, yPI_pos,  uPI_pos,  Ts);
met_PID_pos = calcular_metricas(r_cl, yPID_pos, uPID_pos, Ts);

tabela_metricas_pos = table( ...
    ["P"; "PI"; "PID"], ...
    [met_P_pos.RMSE;   met_PI_pos.RMSE;   met_PID_pos.RMSE], ...
    [met_P_pos.Ju;     met_PI_pos.Ju;     met_PID_pos.Ju], ...
    [met_P_pos.J_ITSE; met_PI_pos.J_ITSE; met_PID_pos.J_ITSE], ...
    [met_P_pos.J_du;   met_PI_pos.J_du;   met_PID_pos.J_du], ...
    'VariableNames', {'Controlador','RMSE','Ju','J_ITSE','J_du'} ...
);

fprintf('\n===== TABELA DE MÉTRICAS - POSIÇÃO =====\n');
disp(tabela_metricas_pos);
writetable(tabela_metricas_pos, 'metricas_controladores_posicao.csv');

%% ========================================================
% 9. RELAY NO MODELO DE VELOCIDADE
% =========================================================
close all;

ref_vel_relay = 4.0;   % referência de velocidade em passos/s
epsilon_vel = 1.0;     % histerese em unidades de velocidade
Tsim_relay_vel = 10;
d_vel = 150;

res_relay_vel = relay_tuning_from_model(G_vel, Ts, Tsim_relay_vel, ref_vel_relay, d_vel, epsilon_vel, 5.0);

ganhos_vel = res_relay_vel.ganhos;
tabela_vel_relay = res_relay_vel.tabela;

fprintf('\n===== RELAY - MODELO DE VELOCIDADE =====\n');
fprintf('ref = %.4f\n', ref_vel_relay);
fprintf('d = %.4f\n', d_vel);
fprintf('epsilon = %.4f\n', epsilon_vel);
fprintf('a = %.6f\n', res_relay_vel.a);
fprintf('2a = %.6f\n', res_relay_vel.amplitude_2a);
fprintf('Pu = %.6f s\n', res_relay_vel.Pu);
fprintf('Ku = %.6f\n', res_relay_vel.Ku);

disp(tabela_vel_relay)

%% ========================================================
% 10. SIMULAÇÃO EM MALHA FECHADA NO MODELO DE VELOCIDADE
% =========================================================
G_model = G_vel;

sys_ss = ss(G_model);
[Acl, Bcl, Ccl, Dcl] = ssdata(sys_ss);

if any(abs(Dcl) > 1e-12)
    warning('O modelo de velocidade tem D ~= 0.');
end

referencias_vel = [0 2 4 6 4 2 0];

Tsim_cl = tempo_por_ref * numel(referencias_vel);
t_cl = (0:Ts:Tsim_cl-Ts)';
N_cl = numel(t_cl);

r_cl = zeros(N_cl,1);
for ii = 1:numel(referencias_vel)
    idx = t_cl >= (ii-1)*tempo_por_ref & t_cl < ii*tempo_por_ref;
    r_cl(idx) = referencias_vel(ii);
end

% Controlador P (velocidade)
paramP_vel.modo = 'P';
paramP_vel.Kp   = ganhos_vel.Kp_P;
paramP_vel.Ti   = Inf;
paramP_vel.Td   = 0;
paramP_vel.Ts   = Ts;
paramP_vel.N    = Nf;
paramP_vel.b    = b_ref;
paramP_vel.umin = umin;
paramP_vel.umax = umax;

% Controlador PI (velocidade)
paramPI_vel.modo = 'PI';
paramPI_vel.Kp   = ganhos_vel.Kp_PI;
paramPI_vel.Ti   = ganhos_vel.Ti_PI;
paramPI_vel.Td   = 0;
paramPI_vel.Ts   = Ts;
paramPI_vel.N    = Nf;
paramPI_vel.b    = b_ref;
paramPI_vel.umin = umin;
paramPI_vel.umax = umax;

% Controlador PID (velocidade)
paramPID_vel.modo = 'PID';
paramPID_vel.Kp   = ganhos_vel.Kp_PID;
paramPID_vel.Ti   = ganhos_vel.Ti_PID;
paramPID_vel.Td   = ganhos_vel.Td_PID;
paramPID_vel.Ts   = Ts;
paramPID_vel.N    = Nf;
paramPID_vel.b    = b_ref;
paramPID_vel.umin = umin;
paramPID_vel.umax = umax;

[yP_vel, uP_vel]     = simular_malha_universal(Acl, Bcl, Ccl, Dcl, r_cl, paramP_vel);
[yPI_vel, uPI_vel]   = simular_malha_universal(Acl, Bcl, Ccl, Dcl, r_cl, paramPI_vel);
[yPID_vel, uPID_vel] = simular_malha_universal(Acl, Bcl, Ccl, Dcl, r_cl, paramPID_vel);

fprintf('\n===== CONTROLOS USADOS - MODELO DE VELOCIDADE =====\n');
fprintf('\n[P]\nKp = %.6f\n', paramP_vel.Kp);
fprintf('\n[PI]\nKp = %.6f\nTi = %.6f\n', paramPI_vel.Kp, paramPI_vel.Ti);
fprintf('\n[PID]\nKp = %.6f\nTi = %.6f\nTd = %.6f\n', paramPID_vel.Kp, paramPID_vel.Ti, paramPID_vel.Td);

plot_controlador_individual(t_cl, r_cl, yP_vel,   uP_vel,   'Controlador P - Velocidade',   'Saída Velocidade');
plot_controlador_individual(t_cl, r_cl, yPI_vel,  uPI_vel,  'Controlador PI - Velocidade',  'Saída Velocidade');
plot_controlador_individual(t_cl, r_cl, yPID_vel, uPID_vel, 'Controlador PID - Velocidade', 'Saída Velocidade');

met_P_vel   = calcular_metricas(r_cl, yP_vel,   uP_vel,   Ts);
met_PI_vel  = calcular_metricas(r_cl, yPI_vel,  uPI_vel,  Ts);
met_PID_vel = calcular_metricas(r_cl, yPID_vel, uPID_vel, Ts);

tabela_metricas_vel = table( ...
    ["P"; "PI"; "PID"], ...
    [met_P_vel.RMSE;   met_PI_vel.RMSE;   met_PID_vel.RMSE], ...
    [met_P_vel.Ju;     met_PI_vel.Ju;     met_PID_vel.Ju], ...
    [met_P_vel.J_ITSE; met_PI_vel.J_ITSE; met_PID_vel.J_ITSE], ...
    [met_P_vel.J_du;   met_PI_vel.J_du;   met_PID_vel.J_du], ...
    'VariableNames', {'Controlador','RMSE','Ju','J_ITSE','J_du'} ...
);

fprintf('\n===== TABELA DE MÉTRICAS - VELOCIDADE =====\n');
disp(tabela_metricas_vel);
writetable(tabela_metricas_vel, 'metricas_controladores_velocidade.csv');


%% ========================================================
% 11. VALIDAÇÃO DO OBSERVADOR VS DIFERENÇA DISCRETA
% =========================================================
% Aqui a planta real da simulação é G_pos.
% O observador usa o modelo estruturado (Aobs,Bobs,Cobs).
%
% A comparação é feita entre duas formas de estimar a velocidade
% para o anel interno:
%   1) observador
%   2) diferença discreta da posição
%
% O PWM final calculado pelos anéis em cascata entra sempre
% na mesma planta real: G_pos.

% ---------------------------------------------------------
% Planta real da cascata = modelo de posição G_pos
% ---------------------------------------------------------

close all;


sys_pos_casc = ss(G_pos);
[Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc] = ssdata(sys_pos_casc);

if any(abs(Dpl_casc) > 1e-12)
    warning('A planta da cascata tem D ~= 0. O código assume preferencialmente D = 0.');
end

% ---------------------------------------------------------
% Referência de posição para a cascata
% ---------------------------------------------------------
t_casc = (0:Ts:(tempo_por_ref*numel(referencias_pos))-Ts)';
N_casc = numel(t_casc);

r_pos = zeros(N_casc,1);
for ii = 1:numel(referencias_pos)
    idx = t_casc >= (ii-1)*tempo_por_ref & t_casc < ii*tempo_por_ref;
    r_pos(idx) = referencias_pos(ii);
end

% ---------------------------------------------------------
% Controlador de posição (P)
% saída = referência de velocidade
% saturação em unidades de velocidade
% ---------------------------------------------------------
paramPos_casc.modo = 'P';
paramPos_casc.Kp   = 117.933549;
paramPos_casc.Ti   = Inf;
paramPos_casc.Td   = 0;
paramPos_casc.Ts   = Ts;
paramPos_casc.N    = 10;
paramPos_casc.b    = 1;
paramPos_casc.umin = -18.5;
paramPos_casc.umax =  18.5;

% ---------------------------------------------------------
% Controlador de velocidade (PI)
% saída = PWM
% saturação em PWM
% ---------------------------------------------------------
paramVel_casc.modo = 'PI';
paramVel_casc.Kp   = 3.784976;
paramVel_casc.Ti   = 0.066667;
paramVel_casc.Td   = 0;
paramVel_casc.Ts   = Ts;
paramVel_casc.N    = 10;
paramVel_casc.b    = 1;
paramVel_casc.umin = -255;
paramVel_casc.umax =  255;

% ---------------------------------------------------------
% Simulação com observador
% usa o L já calculado anteriormente no script
% ---------------------------------------------------------
res_obs_cmp = simular_cascata_observador( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, L, Ts);

% ---------------------------------------------------------
% Simulação com diferença discreta
% ---------------------------------------------------------
res_diff_cmp = simular_cascata_derivada( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, Ts);

% ---------------------------------------------------------
% Métricas da estimação da velocidade
% comparação contra a velocidade do modelo estruturado
% ---------------------------------------------------------
rmse_vel_obs  = sqrt(mean((res_obs_cmp.vel_model  - res_obs_cmp.vel_hat_obs ).^2));
rmse_vel_diff = sqrt(mean((res_diff_cmp.vel_model - res_diff_cmp.vel_hat_diff).^2));

tabela_estimacao = table( ...
    ["Observador"; "Derivada discreta"], ...
    [rmse_vel_obs; rmse_vel_diff], ...
    'VariableNames', {'Metodo','RMSE_vel'} ...
);

fprintf('\n===== MÉTRICAS DE ESTIMAÇÃO DA VELOCIDADE =====\n');
disp(tabela_estimacao)

% ---------------------------------------------------------
% Métricas globais da cascata sobre a posição
% ---------------------------------------------------------
met_obs  = calcular_metricas(r_pos, res_obs_cmp.pos_true,  res_obs_cmp.u,  Ts);
met_diff = calcular_metricas(r_pos, res_diff_cmp.pos_true, res_diff_cmp.u, Ts);

tabela_cascata = table( ...
    ["Com observador"; "Com derivada discreta"], ...
    [met_obs.RMSE;   met_diff.RMSE], ...
    [met_obs.Ju;     met_diff.Ju], ...
    [met_obs.J_ITSE; met_diff.J_ITSE], ...
    [met_obs.J_du;   met_diff.J_du], ...
    'VariableNames', {'Metodo','RMSE','Ju','J_ITSE','J_du'} ...
);

fprintf('\n===== MÉTRICAS DE CONTROLO EM CASCATA =====\n');
disp(tabela_cascata)

writetable(tabela_estimacao, 'metricas_estimacao_velocidade.csv');
writetable(tabela_cascata,   'metricas_cascata_observador_vs_derivada.csv');

% ---------------------------------------------------------
% Gráficos de debug
% ---------------------------------------------------------
figure('Name','Debug - observador vs derivada','Color','w');
tiledlayout(4,1,'TileSpacing','compact','Padding','compact');

nexttile;
plot(t_casc, r_pos, 'k--', 'LineWidth', 1.5); hold on;
plot(t_casc, res_obs_cmp.pos_true, 'LineWidth', 1.4);
plot(t_casc, res_obs_cmp.pos_meas, ':', 'LineWidth', 1.2);
plot(t_casc, res_obs_cmp.pos_hat, '--', 'LineWidth', 1.2);
grid on;
xlabel('Tempo (s)');
ylabel('Posição');
title('Posição: referência, real, medida e estimada');
legend('Ref.', 'Posição real', 'Posição medida', 'Posição estimada', 'Location', 'best');

nexttile;
plot(t_casc, res_obs_cmp.vel_model, 'k', 'LineWidth', 1.5); hold on;
plot(t_casc, res_obs_cmp.vel_hat_obs, '--', 'LineWidth', 1.4);
plot(t_casc, res_diff_cmp.vel_hat_diff, ':', 'LineWidth', 1.4);
grid on;
xlabel('Tempo (s)');
ylabel('Velocidade');
title('Comparação das estimativas de velocidade');
legend('Velocidade do modelo estruturado', 'Observador', 'Diferença discreta', 'Location', 'best');

nexttile;
plot(t_casc, res_obs_cmp.ref_vel, 'k--', 'LineWidth', 1.3); hold on;
plot(t_casc, res_obs_cmp.vel_hat_obs, 'LineWidth', 1.3);
plot(t_casc, res_obs_cmp.erro_vel, 'LineWidth', 1.1);
grid on;
xlabel('Tempo (s)');
ylabel('Sinais');
title('Ref. velocidade, velocidade estimada e erro do anel interno');
legend('ref vel', 'vel\_hat', 'erro vel', 'Location', 'best');

nexttile;
plot(t_casc, res_obs_cmp.innov, 'LineWidth', 1.2);
grid on;
xlabel('Tempo (s)');
ylabel('Inovação');
title('Inovação do observador: y - Cxhat');

figure('Name','Comparação final da cascata','Color','w');
tiledlayout(3,1,'TileSpacing','compact','Padding','compact');

nexttile;
plot(t_casc, r_pos, 'k--', 'LineWidth', 1.5); hold on;
plot(t_casc, res_obs_cmp.pos_true, 'LineWidth', 1.4);
plot(t_casc, res_diff_cmp.pos_true, 'LineWidth', 1.4);
grid on;
xlabel('Tempo (s)');
ylabel('Posição');
title('Seguimento da posição');
legend('Ref.', 'Com observador', 'Com derivada discreta', 'Location', 'best');

nexttile;
plot(t_casc, res_obs_cmp.ref_vel, 'LineWidth', 1.3); hold on;
plot(t_casc, res_diff_cmp.ref_vel, 'LineWidth', 1.3);
grid on;
xlabel('Tempo (s)');
ylabel('Ref. velocidade');
title('Referência de velocidade gerada pelo anel externo');
legend('Com observador', 'Com derivada discreta', 'Location', 'best');

nexttile;
plot(t_casc, res_obs_cmp.u, 'LineWidth', 1.3); hold on;
plot(t_casc, res_diff_cmp.u, 'LineWidth', 1.3);
grid on;
xlabel('Tempo (s)');
ylabel('u(k)');
title('Comparação da ação de controlo');
legend('Com observador', 'Com derivada discreta', 'Location', 'best');


%% ========================================================
% 13. OTIMIZAÇÃO DOS POLOS DO OBSERVADOR COM PATTERNSEARCH
% =========================================================
% Colocar esta secção depois da secção 11, para reutilizar:
%   Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc
%   Aobs, Bobs, Cobs, Cvel
%   r_pos
%   paramPos_casc, paramVel_casc
%   met_obs, rmse_vel_obs (se já existirem)
%
% Não é imposta ordem entre polos.
% Apenas é imposta separação mínima entre quaisquer dois polos.

% ---------------------------------------------------------
% Ponto inicial
% ---------------------------------------------------------
x0 = [0.10 0.20 0.35];

% ---------------------------------------------------------
% Limites dos polos
% ---------------------------------------------------------
lb = [0.02 0.02 0.02];
ub = [0.95 0.95 0.95];

% ---------------------------------------------------------
% Métricas de referência para normalização do custo
% Se já existirem resultados da secção 11, usa-os.
% Caso contrário, usa valores default.
% ---------------------------------------------------------
refs_ps = struct();

if exist('met_obs', 'var') && exist('rmse_vel_obs', 'var')
    refs_ps.RMSE     = max(met_obs.RMSE,     1e-6);
    refs_ps.Ju       = max(met_obs.Ju,       1e-6);
    refs_ps.J_ITSE   = max(met_obs.J_ITSE,   1e-6);
    refs_ps.J_du     = max(met_obs.J_du,     1e-6);
    refs_ps.RMSE_vel = max(rmse_vel_obs,     1e-6);
else
    refs_ps.RMSE     = 6.0;
    refs_ps.Ju       = 3.0e4;
    refs_ps.J_ITSE   = 80.0;
    refs_ps.J_du     = 500.0;
    refs_ps.RMSE_vel = 5.0;
end

% ---------------------------------------------------------
% Contexto para a OutputFcn
% ---------------------------------------------------------
ps_ctx.Apl_casc      = Apl_casc;
ps_ctx.Bpl_casc      = Bpl_casc;
ps_ctx.Cpl_casc      = Cpl_casc;
ps_ctx.Dpl_casc      = Dpl_casc;
ps_ctx.Aobs          = Aobs;
ps_ctx.Bobs          = Bobs;
ps_ctx.Cobs          = Cobs;
ps_ctx.Cvel          = Cvel;
ps_ctx.r_pos         = r_pos;
ps_ctx.paramPos_casc = paramPos_casc;
ps_ctx.paramVel_casc = paramVel_casc;
ps_ctx.Ts            = Ts;
ps_ctx.refs_ps       = refs_ps;

setappdata(0, 'ps_context', ps_ctx);

% limpar histórico anterior
if evalin('base', 'exist(''hist_polos_patternsearch'', ''var'')')
    evalin('base', 'clear hist_polos_patternsearch');
end

% ---------------------------------------------------------
% Opções do solver
% ---------------------------------------------------------
opts_ps = optimoptions('patternsearch', ...
    'Display', 'iter', ...
    'UseCompletePoll', true, ...
    'UseCompleteSearch', false, ...
    'MeshTolerance',  1e-4, ...
    'StepTolerance', 1e-5, ...
    'InitialMeshSize', 0.05, ...
    'FunctionTolerance', 1e-4, ...
    'MaxIterations', 100, ...
    'MaxFunctionEvaluations', 1000, ...
    'PollMethod', 'gpspositivebasis2n', ...
    'OutputFcn', @outfun_patternsearch_polos, ...
    'PlotFcn', {@psplotbestf, @psplotfuncount, @psplotmeshsize});

% ---------------------------------------------------------
% Função objetivo
% ---------------------------------------------------------
objfun = @(p) custo_polos_observador_ps( ...
    p, ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, Ts, refs_ps);

% ---------------------------------------------------------
% Restrições não lineares:
% apenas separação mínima entre quaisquer dois polos
% ---------------------------------------------------------
nonlcon = @(p) restricoes_polos_sem_ordem_ps(p);

% ---------------------------------------------------------
% Correr patternsearch
% ---------------------------------------------------------
[p_opt, J_opt, exitflag_ps, output_ps] = patternsearch( ...
    objfun, x0, ...
    [], [], [], [], ...
    lb, ub, ...
    nonlcon, ...
    opts_ps);

fprintf('\n===== RESULTADO FINAL DO PATTERNSEARCH =====\n');
fprintf('Polos ótimos = [%.4f %.4f %.4f]\n', p_opt(1), p_opt(2), p_opt(3));
fprintf('Custo ótimo  = %.6f\n', J_opt);
fprintf('Exitflag     = %d\n', exitflag_ps);
disp(output_ps)

% ---------------------------------------------------------
% Ganho final do observador
% ---------------------------------------------------------
L_opt = place(Aobs', Cobs', p_opt)';

disp('Ganho final do observador:')
disp(L_opt)

% ---------------------------------------------------------
% Simulação final com os polos ótimos
% ---------------------------------------------------------
res_opt = simular_cascata_observador( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, L_opt, Ts);

met_opt = calcular_metricas(r_pos, res_opt.pos_true, res_opt.u, Ts);
rmse_vel_opt = sqrt(mean((res_opt.vel_model - res_opt.vel_hat_obs).^2));

fprintf('\n===== MÉTRICAS COM POLOS OTIMIZADOS =====\n');
fprintf('RMSE     = %.6f\n', met_opt.RMSE);
fprintf('Ju       = %.6f\n', met_opt.Ju);
fprintf('J_ITSE   = %.6f\n', met_opt.J_ITSE);
fprintf('J_du     = %.6f\n', met_opt.J_du);
fprintf('RMSE_vel = %.6f\n', rmse_vel_opt);

if evalin('base', 'exist(''hist_polos_patternsearch'', ''var'')')
    H = evalin('base', 'hist_polos_patternsearch');

    if isempty(H)
        warning('O histórico do patternsearch está vazio. Não há dados para converter em tabela.');
    else
        H = H(:);   % força vetor coluna
        T_hist = struct2table(H);

        fprintf('\n===== HISTÓRICO DO PATTERNSEARCH =====\n');
        disp(T_hist)

        writetable(T_hist, 'historico_patternsearch_polos.csv');

        % =====================================================
        % GRÁFICO 1 - EVOLUÇÃO DO CUSTO E DOS POLOS
        % =====================================================
        figure('Name','Patternsearch - Evolução do custo e polos','Color','w');
        tiledlayout(4,1,'TileSpacing','compact','Padding','compact');

        nexttile;
        plot(T_hist.iter, T_hist.fval, 'LineWidth', 1.4);
        grid on;
        ylabel('Custo');
        title('Evolução do custo');

        nexttile;
        plot(T_hist.iter, T_hist.p1, 'LineWidth', 1.4);
        grid on;
        ylabel('p1');
        title('Evolução de p1');

        nexttile;
        plot(T_hist.iter, T_hist.p2, 'LineWidth', 1.4);
        grid on;
        ylabel('p2');
        title('Evolução de p2');

        nexttile;
        plot(T_hist.iter, T_hist.p3, 'LineWidth', 1.4);
        grid on;
        ylabel('p3');
        xlabel('Iteração');
        title('Evolução de p3');

        % =====================================================
        % GRÁFICO 2 - EVOLUÇÃO DAS MÉTRICAS
        % =====================================================
        figure('Name','Patternsearch - Evolução das métricas','Color','w');
        tiledlayout(3,2,'TileSpacing','compact','Padding','compact');

        nexttile;
        plot(T_hist.iter, T_hist.RMSE, 'LineWidth', 1.4);
        grid on;
        xlabel('Iteração');
        ylabel('RMSE');
        title('Evolução do RMSE');

        nexttile;
        plot(T_hist.iter, T_hist.Ju, 'LineWidth', 1.4);
        grid on;
        xlabel('Iteração');
        ylabel('Ju');
        title('Evolução de Ju');

        nexttile;
        plot(T_hist.iter, T_hist.J_ITSE, 'LineWidth', 1.4);
        grid on;
        xlabel('Iteração');
        ylabel('J_ITSE');
        title('Evolução de J_ITSE');

        nexttile;
        plot(T_hist.iter, T_hist.J_du, 'LineWidth', 1.4);
        grid on;
        xlabel('Iteração');
        ylabel('J_du');
        title('Evolução de J_du');

        nexttile;
        plot(T_hist.iter, T_hist.RMSE_vel, 'LineWidth', 1.4);
        grid on;
        xlabel('Iteração');
        ylabel('RMSE vel');
        title('Evolução de RMSE_vel');

        nexttile;
        plot(T_hist.iter, T_hist.fval, 'LineWidth', 1.4); hold on;
        plot(T_hist.iter, T_hist.RMSE, '--', 'LineWidth', 1.2);
        plot(T_hist.iter, T_hist.J_ITSE, ':', 'LineWidth', 1.2);
        grid on;
        xlabel('Iteração');
        ylabel('Valores');
        title('Custo, RMSE e J_ITSE');
        legend('Custo','RMSE','J_ITSE','Location','best');

        % =====================================================
        % GRÁFICO 3 - MÉTRICAS EM FUNÇÃO DO CUSTO
        % =====================================================
        figure('Name','Patternsearch - Métricas vs custo','Color','w');
        tiledlayout(3,2,'TileSpacing','compact','Padding','compact');

        nexttile;
        scatter(T_hist.fval, T_hist.RMSE, 35, 'filled');
        grid on;
        xlabel('Custo');
        ylabel('RMSE');
        title('RMSE vs custo');

        nexttile;
        scatter(T_hist.fval, T_hist.Ju, 35, 'filled');
        grid on;
        xlabel('Custo');
        ylabel('Ju');
        title('Ju vs custo');

        nexttile;
        scatter(T_hist.fval, T_hist.J_ITSE, 35, 'filled');
        grid on;
        xlabel('Custo');
        ylabel('J_ITSE');
        title('J_ITSE vs custo');

        nexttile;
        scatter(T_hist.fval, T_hist.J_du, 35, 'filled');
        grid on;
        xlabel('Custo');
        ylabel('J_du');
        title('J_du vs custo');

        nexttile;
        scatter(T_hist.fval, T_hist.RMSE_vel, 35, 'filled');
        grid on;
        xlabel('Custo');
        ylabel('RMSE vel');
        title('RMSE_vel vs custo');

        nexttile;
        scatter(T_hist.p1 + T_hist.p2 + T_hist.p3, T_hist.fval, 35, 'filled');
        grid on;
        xlabel('Soma dos polos');
        ylabel('Custo');
        title('Custo vs soma dos polos');
    end
end


%% ========================================================
% FUNÇÕES LOCAIS
% =========================================================

function res = relay_tuning_from_model(G, Ts, Tsim, ref, d, epsilon, t_ignore)
% =========================================================
% Simula um relay com histerese sobre um modelo discreto G,
% extrai Ku e Pu e devolve também uma tabela de sintonia.
% =========================================================
    N = round(Tsim / Ts);
    [num, den] = tfdata(G, 'v');

    na = length(den) - 1;
    nb = length(num);

    y = zeros(N,1);
    u_sim = zeros(N,1);
    e = zeros(N,1);
    relay_state = 1;

    for k = max(na, nb)+1:N
        e(k) = ref - y(k-1);

        if e(k) > epsilon
            relay_state = 1;
        elseif e(k) < -epsilon
            relay_state = -1;
        end

        u_sim(k) = relay_state * d;

        yk = 0;
        for i = 1:na
            yk = yk - den(i+1) * y(k-i);
        end
        for j = 1:nb
            yk = yk + num(j) * u_sim(k-j+1);
        end
        y(k) = yk;
    end

    t = (0:N-1)' * Ts;
    idx = t > t_ignore;

    t2 = t(idx);
    y2 = y(idx);
    u2 = u_sim(idx);

    y_c = y2 - ref;

    [pks, locs_p] = findpeaks(y_c);
    [val, locs_v] = findpeaks(-y_c);

    if isempty(pks) || isempty(val)
        error('Não foram detetadas oscilações suficientes para relay tuning.');
    end

    a = 0.5 * (mean(abs(pks)) + mean(abs(val)));
    amplitude_2a = 2*a;

    trocas = find(diff(sign(u2)) ~= 0) + 1;
    if length(trocas) < 3
        error('Não há trocas suficientes na ação de controlo para calcular Pu.');
    end

    trocas_eq = trocas(1:2:end);
    if length(trocas_eq) < 2
        error('Não há transições equivalentes suficientes para calcular Pu.');
    end

    Pu = mean(diff(t2(trocas_eq)));

    if a <= epsilon
        error('A amplitude medida a = %.4f é <= epsilon = %.4f.', a, epsilon);
    end

    Ku = (4*d) / (pi * sqrt(a^2 - epsilon^2));

    ganhos.Kp_P = 0.5 * Ku;

    ganhos.Kp_PI = 0.45 * Ku;
    ganhos.Ti_PI = Pu / 1.2;
    ganhos.Ki_PI = ganhos.Kp_PI / ganhos.Ti_PI;

    ganhos.Kp_PID = 0.6 * Ku;
    ganhos.Ti_PID = Pu / 2.0;
    ganhos.Td_PID = Pu / 8.0;
    ganhos.Ki_PID = ganhos.Kp_PID / ganhos.Ti_PID;
    ganhos.Kd_PID = ganhos.Kp_PID * ganhos.Td_PID;

    ganhos.Kp_mod_orig = 0.6 * Ku;
    ganhos.Ti_mod_orig = Pu / 2.0;
    ganhos.Td_mod_orig = Pu / 8.0;
    ganhos.Ki_mod_orig = ganhos.Kp_mod_orig / ganhos.Ti_mod_orig;
    ganhos.Kd_mod_orig = ganhos.Kp_mod_orig * ganhos.Td_mod_orig;

    ganhos.Kp_mod_little = 0.33 * Ku;
    ganhos.Ti_mod_little = Pu / 2.0;
    ganhos.Td_mod_little = Pu / 3.0;
    ganhos.Ki_mod_little = ganhos.Kp_mod_little / ganhos.Ti_mod_little;
    ganhos.Kd_mod_little = ganhos.Kp_mod_little * ganhos.Td_mod_little;

    ganhos.Kp_mod_no = 0.2 * Ku;
    ganhos.Ti_mod_no = Pu / 2.0;
    ganhos.Td_mod_no = Pu / 3.0;
    ganhos.Ki_mod_no = ganhos.Kp_mod_no / ganhos.Ti_mod_no;
    ganhos.Kd_mod_no = ganhos.Kp_mod_no * ganhos.Td_mod_no;

    tabela = table( ...
        ["ZN P"; "ZN PI"; "ZN PID"; "Mod PID Orig"; "Mod PID Little"; "Mod PID No"], ...
        [ganhos.Kp_P; ganhos.Kp_PI; ganhos.Kp_PID; ganhos.Kp_mod_orig; ganhos.Kp_mod_little; ganhos.Kp_mod_no], ...
        [NaN; ganhos.Ki_PI; ganhos.Ki_PID; ganhos.Ki_mod_orig; ganhos.Ki_mod_little; ganhos.Ki_mod_no], ...
        [NaN; NaN; ganhos.Kd_PID; ganhos.Kd_mod_orig; ganhos.Kd_mod_little; ganhos.Kd_mod_no], ...
        'VariableNames', {'Metodo','Kp','Ki','Kd'} ...
    );

    % gráficos do relay
    figure('Name','Relay - saída','Color','w');
    plot(t2, y2, 'LineWidth', 1.5); hold on;
    yline(ref, '--', 'LineWidth', 1.5);
    grid on;
    xlabel('Tempo (s)');
    ylabel('Saída');
    title('Resposta com Relay');
    legend('Saída', 'Referência', 'Location', 'best');

    figure('Name','Relay - controlo','Color','w');
    stairs(t2, u2, 'LineWidth', 1.5);
    grid on;
    xlabel('Tempo (s)');
    ylabel('u(k)');
    title('Ação de controlo (relay)');

    figure('Name','Relay - oscilações centradas','Color','w');
    plot(t2, y_c, 'LineWidth', 1.2); hold on;
    plot(t2(locs_p), y_c(locs_p), 'o');
    plot(t2(locs_v), y_c(locs_v), 'o');
    yline(a, ':');
    yline(-a, ':');
    grid on;
    xlabel('Tempo (s)');
    ylabel('y-ref');
    title('Oscilações em torno da referência');
    legend('Erro centrado', 'Picos', 'Vales', 'Location', 'best');

    res.a = a;
    res.amplitude_2a = amplitude_2a;
    res.Pu = Pu;
    res.Ku = Ku;
    res.ganhos = ganhos;
    res.tabela = tabela;
end

function [y, u] = simular_malha_universal(A, B, C, D, r, params)
% =========================================================
% Simulação simples em malha fechada com um único controlador.
% =========================================================
    N = numel(r);
    nx = size(A,1);

    x = zeros(nx,1);
    y = zeros(N,1);
    u = zeros(N,1);

    estado.I = 0;
    estado.D = 0;
    estado.y_old = 0;

    u_prev = 0;

    for k = 1:N
        y(k) = C*x + D*u_prev;
        [u(k), estado] = pid_universal_astrom(r(k), y(k), estado, params);
        x = A*x + B*u(k);
        u_prev = u(k);
    end
end

function plot_controlador_individual(t, r, y, u, nome_fig, label_y)
% =========================================================
% Figura com dois subplots:
% 1) referência + saída
% 2) ação de controlo
% =========================================================
    lw_ref = 1.8;
    lw_y   = 1.5;
    lw_u   = 1.3;

    figure('Name', nome_fig, 'Color', 'w');
    tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

    nexttile;
    plot(t, r, 'k--', 'LineWidth', lw_ref); hold on;
    plot(t, y, 'LineWidth', lw_y);
    grid on;
    xlabel('Tempo (s)');
    ylabel(label_y);
    title([nome_fig ' - Seguimento da referência']);
    legend('Ref.', 'Saída', 'Location', 'best');

    nexttile;
    plot(t, u, 'LineWidth', lw_u);
    grid on;
    xlabel('Tempo (s)');
    ylabel('u(k)');
    title([nome_fig ' - Ação de controlo']);
end

function met = calcular_metricas(r, y, u, Ts)
% =========================================================
% RMSE
% Ju      = (1/N) * sum(u^2[k])
% J_ITSE  = (1/N) * sum(k*Ts*e^2[k])
% J_du    = (1/N) * sum((Δu)^2[k])
% =========================================================
    r = r(:);
    y = y(:);
    u = u(:);

    N = length(r);
    if length(y) ~= N || length(u) ~= N
        error('r, y e u têm de ter o mesmo comprimento.');
    end

    e = r - y;
    k = (0:N-1)';

    met.RMSE   = sqrt(sum(e.^2) / N);
    met.Ju     = sum(u.^2) / N;
    met.J_ITSE = sum((k * Ts) .* (e.^2)) / N;

    du = diff(u);
    met.J_du = sum(du.^2) / N;
end

function res = simular_cascata_observador(Apl, Bpl, Cpl, Dpl, Aobs, Bobs, Cobs, Cvel, r_pos, paramPos, paramVel, L, Ts)
% =========================================================
% CASCATA COM OBSERVADOR
%
% Planta real da simulação:
%   G_pos  -> representada por (Apl,Bpl,Cpl,Dpl)
%
% Observador:
%   usa o modelo estruturado (Aobs,Bobs,Cobs)
%
% A velocidade estimada pelo observador entra no
% controlador de velocidade.
%
% Em paralelo, propaga-se também o modelo estruturado com o
% mesmo u para obter uma "velocidade de modelo" apenas para
% comparação dos estimadores.
% =========================================================

    N = numel(r_pos);

    % -----------------------------
    % Estado da planta real G_pos
    % -----------------------------
    nx_pl = size(Apl,1);
    x_pl = zeros(nx_pl,1);

    % -----------------------------
    % Estado do observador
    % -----------------------------
    x_hat = zeros(3,1);

    % -----------------------------
    % Estado do modelo estruturado
    % usado só para comparação
    % -----------------------------
    x_model = zeros(3,1);

    % -----------------------------
    % Estados dos controladores
    % -----------------------------
    estado_pos.I = 0; estado_pos.D = 0; estado_pos.y_old = 0;
    estado_vel.I = 0; estado_vel.D = 0; estado_vel.y_old = 0;

    % -----------------------------
    % Buffers
    % -----------------------------
    pos_true    = zeros(N,1);
    pos_meas    = zeros(N,1);
    pos_hat     = zeros(N,1);
    vel_hat_obs = zeros(N,1);
    vel_model   = zeros(N,1);
    ref_vel     = zeros(N,1);
    u           = zeros(N,1);
    innov       = zeros(N,1);
    erro_vel    = zeros(N,1);

    u_prev = 0;

    for k = 1:N

        % -----------------------------------------
        % Planta real: posição verdadeira
        % -----------------------------------------
        pos_true(k) = Cpl * x_pl + Dpl * u_prev;

        % -----------------------------------------
        % Medição de posição
        % Mantém round(...) se quiseres imitar quantização
        % -----------------------------------------
        pos_meas(k) = round(pos_true(k));

        % -----------------------------------------
        % Velocidade do modelo estruturado
        % (só para comparação dos estimadores)
        % -----------------------------------------
        vel_model(k) = Cvel * x_model;

        % -----------------------------------------
        % Observador discreto na forma correta:
        % xhat(k+1) = A*xhat(k) + B*u(k-1) + L(y(k)-C*xhat(k))
        % -----------------------------------------
        innov(k) = pos_meas(k) - Cobs * x_hat;
        x_hat = Aobs * x_hat + Bobs * u_prev + L * innov(k);

        pos_hat(k) = x_hat(1);
        vel_hat_obs(k) = x_hat(2);

        % -----------------------------------------
        % Controlador de posição:
        % posição -> referência de velocidade
        % -----------------------------------------
        [ref_vel(k), estado_pos] = pid_universal_astrom(r_pos(k), pos_meas(k), estado_pos, paramPos);

        % -----------------------------------------
        % Controlador de velocidade:
        % velocidade estimada -> PWM
        % -----------------------------------------
        erro_vel(k) = ref_vel(k) - vel_hat_obs(k);
        [u(k), estado_vel] = pid_universal_astrom(ref_vel(k), vel_hat_obs(k), estado_vel, paramVel);

        % -----------------------------------------
        % Atualizar planta real
        % -----------------------------------------
        x_pl = Apl * x_pl + Bpl * u(k);

        % -----------------------------------------
        % Atualizar modelo estruturado de comparação
        % -----------------------------------------
        x_model = Aobs * x_model + Bobs * u(k);

        u_prev = u(k);
    end

    res.pos_true    = pos_true;
    res.pos_meas    = pos_meas;
    res.pos_hat     = pos_hat;
    res.vel_hat_obs = vel_hat_obs;
    res.vel_model   = vel_model;
    res.ref_vel     = ref_vel;
    res.u           = u;
    res.innov       = innov;
    res.erro_vel    = erro_vel;
end


function res = simular_cascata_derivada(Apl, Bpl, Cpl, Dpl, Aobs, Bobs, Cvel, r_pos, paramPos, paramVel, Ts)
% =========================================================
% CASCATA COM DIFERENÇA DISCRETA
%
% Planta real da simulação:
%   G_pos  -> representada por (Apl,Bpl,Cpl,Dpl)
%
% A velocidade usada no controlador interno é:
%   vel_hat = (pos_meas(k)-pos_meas(k-1))/Ts
%
% Em paralelo, propaga-se o modelo estruturado com o mesmo u
% apenas para gerar uma velocidade de comparação.
% =========================================================

    N = numel(r_pos);

    % -----------------------------
    % Estado da planta real G_pos
    % -----------------------------
    nx_pl = size(Apl,1);
    x_pl = zeros(nx_pl,1);

    % -----------------------------
    % Estado do modelo estruturado
    % usado só para comparação
    % -----------------------------
    x_model = zeros(3,1);

    % -----------------------------
    % Estados dos controladores
    % -----------------------------
    estado_pos.I = 0; estado_pos.D = 0; estado_pos.y_old = 0;
    estado_vel.I = 0; estado_vel.D = 0; estado_vel.y_old = 0;

    % -----------------------------
    % Buffers
    % -----------------------------
    pos_true     = zeros(N,1);
    pos_meas     = zeros(N,1);
    vel_hat_diff = zeros(N,1);
    vel_model    = zeros(N,1);
    ref_vel      = zeros(N,1);
    u            = zeros(N,1);

    pos_meas_old = 0;
    u_prev = 0;

    for k = 1:N

        % -----------------------------------------
        % Planta real: posição verdadeira
        % -----------------------------------------
        pos_true(k) = Cpl * x_pl + Dpl * u_prev;

        % -----------------------------------------
        % Medição de posição
        % -----------------------------------------
        pos_meas(k) = round(pos_true(k));

        % -----------------------------------------
        % Velocidade do modelo estruturado
        % (só para comparação dos estimadores)
        % -----------------------------------------
        vel_model(k) = Cvel * x_model;

        % -----------------------------------------
        % Diferença discreta da posição
        % -----------------------------------------
        if k == 1
            vel_hat_diff(k) = 0;
        else
            vel_hat_diff(k) = (pos_meas(k) - pos_meas_old) / Ts;
        end

        % -----------------------------------------
        % Controlador de posição:
        % posição -> referência de velocidade
        % -----------------------------------------
        [ref_vel(k), estado_pos] = pid_universal_astrom(r_pos(k), pos_meas(k), estado_pos, paramPos);

        % -----------------------------------------
        % Controlador de velocidade:
        % diferença discreta -> PWM
        % -----------------------------------------
        [u(k), estado_vel] = pid_universal_astrom(ref_vel(k), vel_hat_diff(k), estado_vel, paramVel);

        % -----------------------------------------
        % Atualizar planta real
        % -----------------------------------------
        x_pl = Apl * x_pl + Bpl * u(k);

        % -----------------------------------------
        % Atualizar modelo estruturado de comparação
        % -----------------------------------------
        x_model = Aobs * x_model + Bobs * u(k);

        pos_meas_old = pos_meas(k);
        u_prev = u(k);
    end

    res.pos_true     = pos_true;
    res.pos_meas     = pos_meas;
    res.vel_hat_diff = vel_hat_diff;
    res.vel_model    = vel_model;
    res.ref_vel      = ref_vel;
    res.u            = u;
end



function J = custo_polos_observador_ps( ...
    p, ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, Ts, refs_ps)

    try
        % ganho do observador
        L = place(Aobs', Cobs', p)';

        % simulação
        res = simular_cascata_observador( ...
            Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
            Aobs, Bobs, Cobs, Cvel, ...
            r_pos, paramPos_casc, paramVel_casc, L, Ts);

        % métricas da cascata
        met = calcular_metricas(r_pos, res.pos_true, res.u, Ts);
        RMSE_vel = sqrt(mean((res.vel_model - res.vel_hat_obs).^2));

        % normalização
        RMSE_n     = met.RMSE   / refs_ps.RMSE;
        Ju_n       = met.Ju     / refs_ps.Ju;
        J_ITSE_n   = met.J_ITSE / refs_ps.J_ITSE;
        J_du_n     = met.J_du   / refs_ps.J_du;
        RMSE_vel_n = RMSE_vel   / refs_ps.RMSE_vel;

        % custo total
        J = 0.40*RMSE_n + 0.25*J_ITSE_n + 0.15*J_du_n + 0.10*Ju_n + 0.10*RMSE_vel_n;

        % penalizações
        if any(~isfinite([met.RMSE, met.Ju, met.J_ITSE, met.J_du, RMSE_vel]))
            J = 1e9;
            return;
        end

        if max(abs(res.u)) >= 255
            J = J + 5;
        end

        if max(abs(res.ref_vel)) >= 18.5
            J = J + 2;
        end

        if max(abs(res.innov)) > 20
            J = J + 5;
        end

    catch
        J = 1e9;
    end
end

function [c, ceq] = restricoes_polos_sem_ordem_ps(p)
% =========================================================
% Restrições:
% - sem impor ordem entre p1, p2, p3
% - apenas separação mínima entre quaisquer dois polos
% =========================================================

    sep_min = 0.03;

    c = [
        sep_min - abs(p(1) - p(2));
        sep_min - abs(p(1) - p(3));
        sep_min - abs(p(2) - p(3))
    ];

    ceq = [];
end

function [stop, options, optchanged] = outfun_patternsearch_polos(optimvalues, options, flag)
% =========================================================
% OutputFcn para patternsearch
% Guarda histórico de:
% - iteração
% - custo
% - p1, p2, p3
% - RMSE, Ju, J_ITSE, J_du, RMSE_vel
% =========================================================

    stop = false;
    optchanged = false;

    persistent HIST

    switch flag

        case 'init'
            HIST = struct( ...
                'iter', {}, ...
                'fval', {}, ...
                'p1', {}, ...
                'p2', {}, ...
                'p3', {}, ...
                'RMSE', {}, ...
                'Ju', {}, ...
                'J_ITSE', {}, ...
                'J_du', {}, ...
                'RMSE_vel', {});
            assignin('base', 'hist_polos_patternsearch', HIST);
            fprintf('\n===== INÍCIO DO PATTERNSEARCH =====\n');

        case 'iter'
            ctx = getappdata(0, 'ps_context');
            p = optimvalues.x(:)';

            % registo base: guardar sempre, mesmo que as métricas falhem
            reg.iter = optimvalues.iteration;
            reg.fval = optimvalues.fval;
            reg.p1   = p(1);
            reg.p2   = p(2);
            reg.p3   = p(3);

            try
                % ganho do observador
                L_tmp = place(ctx.Aobs', ctx.Cobs', p)';

                % simulação
                res_tmp = simular_cascata_observador( ...
                    ctx.Apl_casc, ctx.Bpl_casc, ctx.Cpl_casc, ctx.Dpl_casc, ...
                    ctx.Aobs, ctx.Bobs, ctx.Cobs, ctx.Cvel, ...
                    ctx.r_pos, ctx.paramPos_casc, ctx.paramVel_casc, ...
                    L_tmp, ctx.Ts);

                % métricas
                met_tmp = calcular_metricas(ctx.r_pos, res_tmp.pos_true, res_tmp.u, ctx.Ts);
                RMSE_vel_tmp = sqrt(mean((res_tmp.vel_model - res_tmp.vel_hat_obs).^2));

                reg.RMSE     = met_tmp.RMSE;
                reg.Ju       = met_tmp.Ju;
                reg.J_ITSE   = met_tmp.J_ITSE;
                reg.J_du     = met_tmp.J_du;
                reg.RMSE_vel = RMSE_vel_tmp;

                fprintf(['it = %3d | f = %.6f | p = [%.4f %.4f %.4f] | ' ...
                         'RMSE = %.4f | Ju = %.2f | J_ITSE = %.2f | J_du = %.2f | RMSE_vel = %.4f\n'], ...
                        reg.iter, reg.fval, reg.p1, reg.p2, reg.p3, ...
                        reg.RMSE, reg.Ju, reg.J_ITSE, reg.J_du, reg.RMSE_vel);

            catch ME
                reg.RMSE     = NaN;
                reg.Ju       = NaN;
                reg.J_ITSE   = NaN;
                reg.J_du     = NaN;
                reg.RMSE_vel = NaN;

                fprintf(['it = %3d | f = %.6f | p = [%.4f %.4f %.4f] | ' ...
                         'métricas indisponíveis | motivo: %s\n'], ...
                        reg.iter, reg.fval, reg.p1, reg.p2, reg.p3, ME.message);
            end

            HIST(end+1,1) = reg;
            assignin('base', 'hist_polos_patternsearch', HIST);

        case 'done'
            assignin('base', 'hist_polos_patternsearch', HIST);
            fprintf('===== FIM DO PATTERNSEARCH =====\n');
    end
end