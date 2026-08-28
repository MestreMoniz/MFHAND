clc; clear; close all; memory;

%% ========================================================
% CONFIGURAÇÃO GLOBAL DAS FIGURAS PARA A TESE
% =========================================================
% Estilo aplicado a TODAS as figuras geradas neste script:
%   - sem título no topo (legenda vai na tese)
%   - eixos com labels claros
%   - legendas em fonte grande, posicionadas acima da figura
%   - tamanho de letra adequado para impressão
%   - figuras exportadas para /figuras_tese
% =========================================================

OUT_DIR = 'figuras_tese';
if ~exist(OUT_DIR, 'dir'), mkdir(OUT_DIR); end

% Defaults aplicados globalmente a todas as figuras
set(0, 'DefaultAxesFontSize',      14);
set(0, 'DefaultAxesFontName',      'Helvetica');
set(0, 'DefaultAxesLineWidth',     1.0);
set(0, 'DefaultLineLineWidth',     1.4);
set(0, 'DefaultLegendFontSize',    13);
set(0, 'DefaultLegendBox',         'on');
set(0, 'DefaultFigureColor',       'w');
set(0, 'DefaultAxesXGrid',         'on');
set(0, 'DefaultAxesYGrid',         'on');

%% ========================================================
% CARREGAR DADOS
% =========================================================
load('datasets_arx.mat')

u     = double(u(:));
y_pos = double(y_pos(:));
y_vel = double(y_vel(:));

%% ========================================================
% 1. CONSTRUIR G_pos A PARTIR DO MODELO ARX IDENTIFICADO
% =========================================================
load('arx312.mat')

Ts = 0.02;

[num_arx, den_arx] = tfdata(arx312, 'v');

nk = 2;
num_eff = num_arx(nk+1:end);
den_eff = den_arx(1,1:4);

G_pos = tf(num_eff, den_eff, Ts);

%% ========================================================
% 2. EXTRAIR COEFICIENTES E OBTER G_vel
% =========================================================
A1 = den_eff(2);
A2 = den_eff(3);
A3 = den_eff(4);

B_pos = num_eff(1);

a2 = -A3;
a1 = A1 + 1;

delta_h  = 23 - 0;
delta_t  = 1.578;
v_media  = delta_h / delta_t;
u_static = 210;
K_static = v_media / u_static;

b1 = K_static * (1 + a1 + a2);
b2 = B_pos / (b1 * Ts);

num_vel = [b1 0];
den_vel = [1 a1 a2];
G_vel   = tf(num_vel, den_vel, Ts);

%% ========================================================
% 3. MODELO ESTRUTURADO PARA OBSERVADOR
% =========================================================
Aobs = [1,     b2*Ts,  0;
        0,     -a1,   -a2;
        0,      1,     0];

Bobs = [0; b1; 0];
Cobs = [1 0 0];
Cvel = [0 1 0];
Dobs = 0;

%% ========================================================
% 4-5. OBSERVABILIDADE E ESCALA
% =========================================================
O = obsv(Aobs, Cobs);

Tscale = diag([1, 50, 50]);
Aobs_s = Tscale * Aobs / Tscale;
Bobs_s = Tscale * Bobs;
Cobs_s = Cobs / Tscale;

%% ========================================================
% 6. GANHO DO OBSERVADOR INICIAL
% =========================================================
polos_obs = [0.1938 0.0375 0.1375];

usar_escala = (rank(O) < size(Aobs,1)) || (cond(O) > 1e8);

if usar_escala
    L_s = place(Aobs_s', Cobs_s', polos_obs)';
    L   = Tscale \ L_s;
else
    L = place(Aobs', Cobs', polos_obs)';
end

%% ========================================================
% 7. RELAY SOBRE G_pos E G_int (sintonia)
% =========================================================
d_relay_pos    = 210;
epsilon_pos    = 1.0;
ref_pos_relay  = 20;
Tsim_relay_pos = 10;

res_relay_pos = relay_tuning_silent(G_pos, Ts, Tsim_relay_pos, ...
                    ref_pos_relay, d_relay_pos, epsilon_pos, 5.0);

d_ext   = 18.5;
eps_ext = 0.5;
G_int   = tf([Ts], [1 -1], Ts);

res_relay_ext = relay_tuning_silent(G_int, Ts, Tsim_relay_pos, ...
                    ref_pos_relay, d_ext, eps_ext, 5.0);

ganhos_ext = res_relay_ext.ganhos;
ganhos_pos = res_relay_pos.ganhos;

% ---- FIGURA: relay_pos.png ----
plot_relay_thesis(res_relay_pos, ref_pos_relay, ...
    'Saída (posição)', 'u(k)', fullfile(OUT_DIR, 'relay_pos.png'));

% ---- FIGURA: relay_ext.png ----
plot_relay_thesis(res_relay_ext, ref_pos_relay, ...
    'Saída (posição)', 'u(k) [passos/s]', fullfile(OUT_DIR, 'relay_ext.png'));

%% ========================================================
% 8. MALHA FECHADA SOBRE G_pos
% =========================================================
sys_ss = ss(G_pos);
[Acl, Bcl, Ccl, Dcl] = ssdata(sys_ss);

referencias_pos  = [0 10 20 5 15 20 0];
tempo_por_ref    = 5;

Tsim_cl = tempo_por_ref * numel(referencias_pos);
t_cl    = (0:Ts:Tsim_cl-Ts)';
N_cl    = numel(t_cl);

r_cl = zeros(N_cl,1);
for ii = 1:numel(referencias_pos)
    idx = t_cl >= (ii-1)*tempo_por_ref & t_cl < ii*tempo_por_ref;
    r_cl(idx) = referencias_pos(ii);
end

b_ref = 1;
Nf    = 10;
umin  = -255;
umax  =  255;

paramP_pos   = make_ctrl('P',   ganhos_pos.Kp_P,   Inf,                0,                 Ts, Nf, b_ref, umin, umax);
paramPI_pos  = make_ctrl('PI',  ganhos_pos.Kp_PI,  ganhos_pos.Ti_PI,   0,                 Ts, Nf, b_ref, umin, umax);
paramPID_pos = make_ctrl('PID', ganhos_pos.Kp_PID, ganhos_pos.Ti_PID,  ganhos_pos.Td_PID, Ts, Nf, b_ref, umin, umax);

[yP_pos,   uP_pos]   = simular_malha_universal(Acl,Bcl,Ccl,Dcl,r_cl,paramP_pos);
[yPI_pos,  uPI_pos]  = simular_malha_universal(Acl,Bcl,Ccl,Dcl,r_cl,paramPI_pos);
[yPID_pos, uPID_pos] = simular_malha_universal(Acl,Bcl,Ccl,Dcl,r_cl,paramPID_pos);

plot_pid_thesis(t_cl, r_cl, yP_pos,   uP_pos,   ...
    'Posição', 'u(k) [PWM]', umin, umax, fullfile(OUT_DIR, 'pos_P.png'));
plot_pid_thesis(t_cl, r_cl, yPI_pos,  uPI_pos,  ...
    'Posição', 'u(k) [PWM]', umin, umax, fullfile(OUT_DIR, 'pos_PI.png'));
plot_pid_thesis(t_cl, r_cl, yPID_pos, uPID_pos, ...
    'Posição', 'u(k) [PWM]', umin, umax, fullfile(OUT_DIR, 'pos_PID.png'));

% Métricas (para referência interna)
met_P_pos   = calcular_metricas(r_cl,yP_pos,  uP_pos,  Ts);
met_PI_pos  = calcular_metricas(r_cl,yPI_pos, uPI_pos, Ts);
met_PID_pos = calcular_metricas(r_cl,yPID_pos,uPID_pos,Ts);

tabela_metricas_pos = table( ...
    ["P";"PI";"PID"], ...
    [met_P_pos.RMSE;  met_PI_pos.RMSE;  met_PID_pos.RMSE], ...
    [met_P_pos.Ju;    met_PI_pos.Ju;    met_PID_pos.Ju], ...
    [met_P_pos.J_ITSE;met_PI_pos.J_ITSE;met_PID_pos.J_ITSE], ...
    [met_P_pos.J_du;  met_PI_pos.J_du;  met_PID_pos.J_du], ...
    'VariableNames',{'Controlador','RMSE','Ju','J_ITSE','J_du'});

fprintf('\n===== MÉTRICAS - G_pos =====\n');
disp(tabela_metricas_pos);
writetable(tabela_metricas_pos, fullfile(OUT_DIR,'metricas_pos.csv'));

%% ========================================================
% 8b. MALHA FECHADA SOBRE G_int (anel externo isolado)
% =========================================================
sys_int = ss(G_int);
[A_int, B_int, C_int, D_int] = ssdata(sys_int);

referencias_int   = referencias_pos;
tempo_por_ref_int = tempo_por_ref;

Tsim_int = tempo_por_ref_int * numel(referencias_int);
t_int    = (0:Ts:Tsim_int-Ts)';
N_int    = numel(t_int);

r_int = zeros(N_int,1);
for ii = 1:numel(referencias_int)
    idx = t_int >= (ii-1)*tempo_por_ref_int & t_int < ii*tempo_por_ref_int;
    r_int(idx) = referencias_int(ii);
end

umin_int = -18.5;
umax_int =  18.5;

paramP_int   = make_ctrl('P',   ganhos_ext.Kp_P,   Inf,               0,                 Ts, Nf, b_ref, umin_int, umax_int);
paramPI_int  = make_ctrl('PI',  ganhos_ext.Kp_PI,  ganhos_ext.Ti_PI,  0,                 Ts, Nf, b_ref, umin_int, umax_int);
paramPID_int = make_ctrl('PID', ganhos_ext.Kp_PID, ganhos_ext.Ti_PID, ganhos_ext.Td_PID, Ts, Nf, b_ref, umin_int, umax_int);

[yP_int,   uP_int]   = simular_malha_universal(A_int,B_int,C_int,D_int,r_int,paramP_int);
[yPI_int,  uPI_int]  = simular_malha_universal(A_int,B_int,C_int,D_int,r_int,paramPI_int);
[yPID_int, uPID_int] = simular_malha_universal(A_int,B_int,C_int,D_int,r_int,paramPID_int);

plot_pid_thesis(t_int, r_int, yP_int,   uP_int,   ...
    'Posição', 'Ref. velocidade (passos/s)', umin_int, umax_int, fullfile(OUT_DIR, 'Gint_P.png'));
plot_pid_thesis(t_int, r_int, yPI_int,  uPI_int,  ...
    'Posição', 'Ref. velocidade (passos/s)', umin_int, umax_int, fullfile(OUT_DIR, 'Gint_PI.png'));
plot_pid_thesis(t_int, r_int, yPID_int, uPID_int, ...
    'Posição', 'Ref. velocidade (passos/s)', umin_int, umax_int, fullfile(OUT_DIR, 'Gint_PID.png'));

met_P_int   = calcular_metricas(r_int, yP_int,   uP_int,   Ts);
met_PI_int  = calcular_metricas(r_int, yPI_int,  uPI_int,  Ts);
met_PID_int = calcular_metricas(r_int, yPID_int, uPID_int, Ts);

tabela_metricas_int = table( ...
    ["P";"PI";"PID"], ...
    [met_P_int.RMSE;  met_PI_int.RMSE;  met_PID_int.RMSE], ...
    [met_P_int.Ju;    met_PI_int.Ju;    met_PID_int.Ju], ...
    [met_P_int.J_ITSE;met_PI_int.J_ITSE;met_PID_int.J_ITSE], ...
    [met_P_int.J_du;  met_PI_int.J_du;  met_PID_int.J_du], ...
    'VariableNames',{'Controlador','RMSE','Ju','J_ITSE','J_du'});

fprintf('\n===== MÉTRICAS - G_int =====\n');
disp(tabela_metricas_int);
writetable(tabela_metricas_int, fullfile(OUT_DIR,'metricas_Gint.csv'));

%% ========================================================
% 9. RELAY SOBRE G_vel
% =========================================================
ref_vel_relay  = 4.0;
epsilon_vel    = 1.0;
Tsim_relay_vel = 10;
d_vel          = 150;

res_relay_vel = relay_tuning_silent(G_vel, Ts, Tsim_relay_vel, ...
                    ref_vel_relay, d_vel, epsilon_vel, 5.0);

ganhos_vel = res_relay_vel.ganhos;

plot_relay_thesis(res_relay_vel, ref_vel_relay, ...
    'Saída (velocidade)', 'u(k) [PWM]', fullfile(OUT_DIR, 'relay_vel.png'));

%% ========================================================
% 10. MALHA FECHADA SOBRE G_vel
% =========================================================
sys_ss  = ss(G_vel);
[Acl,Bcl,Ccl,Dcl] = ssdata(sys_ss);

referencias_vel = [0 2 4 6 4 2 0];

Tsim_cl = tempo_por_ref * numel(referencias_vel);
t_cl    = (0:Ts:Tsim_cl-Ts)';
N_cl    = numel(t_cl);

r_cl = zeros(N_cl,1);
for ii = 1:numel(referencias_vel)
    idx = t_cl >= (ii-1)*tempo_por_ref & t_cl < ii*tempo_por_ref;
    r_cl(idx) = referencias_vel(ii);
end

paramP_vel   = make_ctrl('P',   ganhos_vel.Kp_P,   Inf,                0,                 Ts, Nf, b_ref, umin, umax);
paramPI_vel  = make_ctrl('PI',  ganhos_vel.Kp_PI,  ganhos_vel.Ti_PI,   0,                 Ts, Nf, b_ref, umin, umax);
paramPID_vel = make_ctrl('PID', ganhos_vel.Kp_PID, ganhos_vel.Ti_PID,  ganhos_vel.Td_PID, Ts, Nf, b_ref, umin, umax);

[yP_vel,   uP_vel]   = simular_malha_universal(Acl,Bcl,Ccl,Dcl,r_cl,paramP_vel);
[yPI_vel,  uPI_vel]  = simular_malha_universal(Acl,Bcl,Ccl,Dcl,r_cl,paramPI_vel);
[yPID_vel, uPID_vel] = simular_malha_universal(Acl,Bcl,Ccl,Dcl,r_cl,paramPID_vel);

plot_pid_thesis(t_cl, r_cl, yP_vel,   uP_vel,   ...
    'Velocidade (passos/s)', 'u(k) [PWM]', umin, umax, fullfile(OUT_DIR, 'vel_P.png'));
plot_pid_thesis(t_cl, r_cl, yPI_vel,  uPI_vel,  ...
    'Velocidade (passos/s)', 'u(k) [PWM]', umin, umax, fullfile(OUT_DIR, 'vel_PI.png'));
plot_pid_thesis(t_cl, r_cl, yPID_vel, uPID_vel, ...
    'Velocidade (passos/s)', 'u(k) [PWM]', umin, umax, fullfile(OUT_DIR, 'vel_PID.png'));

met_P_vel   = calcular_metricas(r_cl,yP_vel,  uP_vel,  Ts);
met_PI_vel  = calcular_metricas(r_cl,yPI_vel, uPI_vel, Ts);
met_PID_vel = calcular_metricas(r_cl,yPID_vel,uPID_vel,Ts);

tabela_metricas_vel = table( ...
    ["P";"PI";"PID"], ...
    [met_P_vel.RMSE;  met_PI_vel.RMSE;  met_PID_vel.RMSE], ...
    [met_P_vel.Ju;    met_PI_vel.Ju;    met_PID_vel.Ju], ...
    [met_P_vel.J_ITSE;met_PI_vel.J_ITSE;met_PID_vel.J_ITSE], ...
    [met_P_vel.J_du;  met_PI_vel.J_du;  met_PID_vel.J_du], ...
    'VariableNames',{'Controlador','RMSE','Ju','J_ITSE','J_du'});

fprintf('\n===== MÉTRICAS - G_vel =====\n');
disp(tabela_metricas_vel);
writetable(tabela_metricas_vel, fullfile(OUT_DIR,'metricas_vel.csv'));

%% ========================================================
% 11. OTIMIZAÇÃO DOS POLOS DO OBSERVADOR (patternsearch)
% =========================================================
sys_pos_casc = ss(G_pos);
[Apl_casc,Bpl_casc,Cpl_casc,Dpl_casc] = ssdata(sys_pos_casc);

t_casc = (0:Ts:(tempo_por_ref*numel(referencias_pos))-Ts)';
N_casc = numel(t_casc);

r_pos = zeros(N_casc,1);
for ii = 1:numel(referencias_pos)
    idx = t_casc >= (ii-1)*tempo_por_ref & t_casc < ii*tempo_por_ref;
    r_pos(idx) = referencias_pos(ii);
end
ganhos_ext.Ti_PI = 5;
% Controladores da cascata
paramPos_casc = make_ctrl('PI',  ganhos_ext.Kp_PI, ganhos_ext.Ti_PI,              0, Ts, 10, 1, -18.5, 18.5);
paramVel_casc = make_ctrl('PI', ganhos_vel.Kp_PI, ganhos_vel.Ti_PI, 0, Ts, 10, 1, -255,  255);

% Simulação inicial para normalização
res_obs_init = simular_cascata_observador( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, L, Ts);

met_obs_init      = calcular_metricas(r_pos, res_obs_init.pos_true, res_obs_init.u, Ts);
rmse_vel_obs_init = sqrt(mean((res_obs_init.vel_model - res_obs_init.vel_hat_obs).^2));

refs_ps = struct();
refs_ps.RMSE     = max(met_obs_init.RMSE,   1e-6);
refs_ps.Ju       = max(met_obs_init.Ju,     1e-6);
refs_ps.J_ITSE   = max(met_obs_init.J_ITSE, 1e-6);
refs_ps.J_du     = max(met_obs_init.J_du,   1e-6);
refs_ps.RMSE_vel = max(rmse_vel_obs_init,   1e-6);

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
setappdata(0,'ps_context',ps_ctx);

if evalin('base','exist(''hist_polos_patternsearch'',''var'')')
    evalin('base','clear hist_polos_patternsearch');
end

x0 = [0.10 0.20 0.35];
lb = [0.02 0.02 0.02];
ub = [0.95 0.95 0.95];

opts_ps = optimoptions('patternsearch', ...
    'Display','iter', ...
    'UseCompletePoll',true, ...
    'UseCompleteSearch',false, ...
    'MeshTolerance',1e-4, ...
    'StepTolerance',1e-5, ...
    'InitialMeshSize',0.05, ...
    'FunctionTolerance',1e-4, ...
    'MaxIterations',100, ...
    'MaxFunctionEvaluations',1000, ...
    'PollMethod','gpspositivebasis2n', ...
    'OutputFcn',@outfun_patternsearch_polos);   % sem PlotFcn

objfun  = @(p) custo_polos_observador_ps(p, ...
    Apl_casc,Bpl_casc,Cpl_casc,Dpl_casc, ...
    Aobs,Bobs,Cobs,Cvel, ...
    r_pos,paramPos_casc,paramVel_casc,Ts,refs_ps);

nonlcon = @(p) restricoes_polos_sem_ordem_ps(p);

[p_opt,J_opt,exitflag_ps,~] = patternsearch( ...
    objfun,x0,[],[],[],[],lb,ub,nonlcon,opts_ps);

fprintf('\n===== RESULTADO PATTERNSEARCH =====\n');
fprintf('Polos ótimos = [%.4f %.4f %.4f]\n', p_opt(1), p_opt(2), p_opt(3));
fprintf('Custo ótimo  = %.6f | Exitflag = %d\n', J_opt, exitflag_ps);

L_opt = place(Aobs',Cobs',p_opt)';
fprintf('L_opt = \n'); disp(L_opt);

% ---- FIGURA: patternsearch_custo.png ----
if evalin('base','exist(''hist_polos_patternsearch'',''var'')')
    H = evalin('base','hist_polos_patternsearch');
    if ~isempty(H)
        H = H(:);
        T_hist = struct2table(H);
        writetable(T_hist, fullfile(OUT_DIR,'historico_patternsearch.csv'));

        plot_custo_thesis(T_hist, fullfile(OUT_DIR,'patternsearch_custo.png'));
    end
end

%% ========================================================
% 12. SIMULAÇÃO FINAL DA CASCATA (com L_opt)
% =========================================================
res_obs_cmp = simular_cascata_observador( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, L_opt, Ts);

res_diff_cmp = simular_cascata_derivada( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, Ts);

rmse_vel_obs  = sqrt(mean((res_obs_cmp.vel_model  - res_obs_cmp.vel_hat_obs ).^2));
rmse_vel_diff = sqrt(mean((res_diff_cmp.vel_model - res_diff_cmp.vel_hat_diff).^2));

met_obs  = calcular_metricas(r_pos, res_obs_cmp.pos_true,  res_obs_cmp.u,  Ts);
met_diff = calcular_metricas(r_pos, res_diff_cmp.pos_true, res_diff_cmp.u, Ts);

tabela_cascata = table( ...
    ["Com observador (L_opt)"; "Com diferenciação discreta"], ...
    [met_obs.RMSE;   met_diff.RMSE], ...
    [met_obs.Ju;     met_diff.Ju], ...
    [met_obs.J_ITSE; met_diff.J_ITSE], ...
    [met_obs.J_du;   met_diff.J_du], ...
    'VariableNames',{'Metodo','RMSE','Ju','J_ITSE','J_du'});

fprintf('\n===== MÉTRICAS - CASCATA =====\n');
disp(tabela_cascata);
writetable(tabela_cascata, fullfile(OUT_DIR,'metricas_cascata.csv'));

%% ========================================================
% FIGURAS DA CASCATA
% =========================================================

% ---- cascata_anel_externo.png: posição (obs + disc + ref) ----
plot_anel_externo_thesis(t_casc, r_pos, ...
    res_obs_cmp.pos_true, res_diff_cmp.pos_true, ...
    fullfile(OUT_DIR, 'cascata_anel_externo.png'));

% ---- cascata_anel_interno.png: velocidade (obs + disc + ref_vel) ----
plot_anel_interno_thesis(t_casc, ...
    res_obs_cmp.ref_vel, ...
    res_obs_cmp.vel_hat_obs, res_diff_cmp.vel_hat_diff, ...
    fullfile(OUT_DIR, 'cascata_anel_interno.png'));

% ---- cascata_anel_controlo.png: ações de controlo PWM (obs + disc) ----
plot_compara_u_thesis(t_casc, ...
    res_obs_cmp.u, res_diff_cmp.u, ...
    {'Observador (L_{opt})','Deriv. discreta'}, ...
    -255, 255, fullfile(OUT_DIR, 'cascata_anel_controlo.png'));

fprintf('\n===== FIGURAS DOS ANÉIS GERADAS EM: %s =====\n', OUT_DIR);

%% =========================================================
% SECÇÃO 13 — Robustez à quantização da posição
%
% Objetivo: comparar o observador (L_opt) e a diferenciação
% discreta como estimadores de velocidade na presença de ruído
% uniforme ±1 adicionado à posição medida, simulando o efeito
% da quantização do sensor.
%
% Requer das secções anteriores:
%   Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc
%   Aobs, Bobs, Cobs, Cvel
%   L_opt, paramPos_casc, paramVel_casc
%   r_pos, t_casc, Ts
%   calcular_metricas, pid_universal_astrom
% =========================================================
close all;

rng(0);   % semente fixa para reprodutibilidade

noise_amp = 1;   % amplitude do ruído uniforme ±1

% ---- Gerar sequência de ruído ±1 (mesma para as duas simulações) ----
N_sim     = numel(r_pos);
noise_vec = noise_amp * (2*rand(N_sim,1) - 1);

% ---- Simulação 1: cascata com observador ----
res_obs_q = sim_cascata_com_ruido( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, L_opt, Ts, ...
    noise_vec, true);

% ---- Simulação 2: cascata com diferenciação discreta ----
res_disc_q = sim_cascata_com_ruido( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, L_opt, Ts, ...
    noise_vec, false);

% ---- Métricas ----
met_obs_q  = calcular_metricas(r_pos, res_obs_q.pos_true,  res_obs_q.u,  Ts);
met_disc_q = calcular_metricas(r_pos, res_disc_q.pos_true, res_disc_q.u, Ts);

rmse_vel_obs_q  = sqrt(mean((res_obs_q.vel_model  - res_obs_q.vel_hat ).^2));
rmse_vel_disc_q = sqrt(mean((res_disc_q.vel_model - res_disc_q.vel_hat).^2));

tabela_q = table( ...
    ["Observador (L_opt)"; "Derivada discreta"], ...
    [met_obs_q.RMSE;    met_disc_q.RMSE], ...
    [rmse_vel_obs_q;    rmse_vel_disc_q], ...
    [met_obs_q.Ju;      met_disc_q.Ju], ...
    [met_obs_q.J_ITSE;  met_disc_q.J_ITSE], ...
    [met_obs_q.J_du;    met_disc_q.J_du], ...
    'VariableNames',{'Metodo','RMSE_pos','RMSE_vel','Ju','J_ITSE','J_du'});

fprintf('\n===== SEC. 13 — MÉTRICAS COM RUÍDO ±%.0f =====\n', noise_amp);
disp(tabela_q)
writetable(tabela_q,'metricas_sec13_robustez_quantizacao.csv');

%% ---- 13b. Otimização dos polos para o caso com ruído ----
refs_ps_q.RMSE     = max(met_obs_q.RMSE,   1e-6);
refs_ps_q.Ju       = max(met_obs_q.Ju,     1e-6);
refs_ps_q.J_ITSE   = max(met_obs_q.J_ITSE, 1e-6);
refs_ps_q.J_du     = max(met_obs_q.J_du,   1e-6);
refs_ps_q.RMSE_vel = max(rmse_vel_obs_q,   1e-6);

lb_q = [0.02 0.02 0.02];
ub_q = [0.99 0.99 0.99];

objfun_q = @(p) custo_polos_obs_ruido(p, ...
    Apl_casc,Bpl_casc,Cpl_casc,Dpl_casc, ...
    Aobs,Bobs,Cobs,Cvel, ...
    r_pos,paramPos_casc,paramVel_casc,Ts,refs_ps_q,noise_vec);

[p_opt_q,J_opt_q,exitflag_q,~] = patternsearch( ...
    objfun_q,p_opt,[],[],[],[],lb_q,ub_q,nonlcon,opts_ps);

fprintf('\n===== POLOS: SEM RUÍDO vs COM RUÍDO =====\n');
fprintf('p_opt   (sem ruído): [%.4f %.4f %.4f]\n', p_opt(1),p_opt(2),p_opt(3));
fprintf('p_opt_q (com ruído): [%.4f %.4f %.4f]  exitflag=%d\n', ...
    p_opt_q(1),p_opt_q(2),p_opt_q(3),exitflag_q);

L_opt_q = place(Aobs',Cobs',p_opt_q)';

res_obs_q2 = sim_cascata_com_ruido( ...
    Apl_casc,Bpl_casc,Cpl_casc,Dpl_casc, ...
    Aobs,Bobs,Cobs,Cvel, ...
    r_pos,paramPos_casc,paramVel_casc,L_opt_q,Ts,noise_vec,true);

met_obs_q2      = calcular_metricas(r_pos,res_obs_q2.pos_true,res_obs_q2.u,Ts);
rmse_vel_obs_q2 = sqrt(mean((res_obs_q2.vel_model - res_obs_q2.vel_hat).^2));

tabela_polos_q = table( ...
    ["L_opt (sem ruído)";"L_opt_q (com ruído)";"Deriv. discreta"], ...
    [met_obs_q.RMSE;   met_obs_q2.RMSE;   met_disc_q.RMSE], ...
    [rmse_vel_obs_q;   rmse_vel_obs_q2;   rmse_vel_disc_q], ...
    [met_obs_q.Ju;     met_obs_q2.Ju;     met_disc_q.Ju], ...
    [met_obs_q.J_ITSE; met_obs_q2.J_ITSE; met_disc_q.J_ITSE], ...
    [met_obs_q.J_du;   met_obs_q2.J_du;   met_disc_q.J_du], ...
    'VariableNames',{'Metodo','RMSE_pos','RMSE_vel','Ju','J_ITSE','J_du'});
fprintf('\n===== COMPARAÇÃO POLOS SEM/COM RUÍDO =====\n');
disp(tabela_polos_q);
writetable(tabela_polos_q,fullfile(OUT_DIR,'metricas_sec13_polos_ruido.csv'));

% ---- Estilo de figura ----
cor_obs  = [0.00 0.45 0.74];   % azul
cor_disc = [0.85 0.33 0.10];   % laranja
cor_ref  = [0 0 0];            % preto (referência)
lw = 1.4;

% ---- Figura 1: Seguimento da posição ----
fig13_1 = figure('Name','Sec13 - Seguimento posição','Color','w', ...
    'Position',[100 100 900 380]);
ax13_1 = axes(fig13_1);
plot(ax13_1, t_casc, r_pos,               'k--', 'LineWidth',1.2); hold(ax13_1,'on');
plot(ax13_1, t_casc, res_obs_q.pos_true,  'Color',cor_obs,  'LineWidth',lw);
plot(ax13_1, t_casc, res_disc_q.pos_true, 'Color',cor_disc, 'LineWidth',lw);
xlabel(ax13_1, 'Tempo [s]'); ylabel(ax13_1, 'Posição');
lgd13_1 = legend(ax13_1, {'Referência','Observador','Deriv. discreta'}, ...
    'Orientation','horizontal','FontSize',12);
lgd13_1.Location = 'northoutside';
grid(ax13_1,'on'); box(ax13_1,'on'); set(ax13_1,'FontSize',12);
saveas(fig13_1,'figuras_tese/sec13_seguimento_posicao.png');

% ---- Figura 2: Ação de controlo (dois painéis para maior legibilidade) ----
fig13_2 = figure('Name','Sec13 - Ação de controlo','Color','w', ...
    'Position',[100 100 900 560]);
tl13_2 = tiledlayout(fig13_2, 2, 1, 'TileSpacing','compact', 'Padding','compact');

ax13_2a = nexttile(tl13_2);
plot(ax13_2a, t_casc, res_obs_q.u, 'Color',cor_obs, 'LineWidth',lw);
yline(ax13_2a,  255, ':k', 'LineWidth',1.0);
yline(ax13_2a, -255, ':k', 'LineWidth',1.0);
ylabel(ax13_2a, 'PWM');
lgd13_2a = legend(ax13_2a, {'Observador'}, 'Orientation','horizontal','FontSize',12);
lgd13_2a.Location = 'northoutside';
grid(ax13_2a,'on'); box(ax13_2a,'on'); set(ax13_2a,'FontSize',12);

ax13_2b = nexttile(tl13_2);
plot(ax13_2b, t_casc, res_disc_q.u, 'Color',cor_disc, 'LineWidth',lw);
yline(ax13_2b,  255, ':k', 'LineWidth',1.0);
yline(ax13_2b, -255, ':k', 'LineWidth',1.0);
xlabel(ax13_2b, 'Tempo [s]');
ylabel(ax13_2b, 'PWM');
lgd13_2b = legend(ax13_2b, {'Deriv. discreta'}, 'Orientation','horizontal','FontSize',12);
lgd13_2b.Location = 'northoutside';
grid(ax13_2b,'on'); box(ax13_2b,'on'); set(ax13_2b,'FontSize',12);

linkaxes([ax13_2a, ax13_2b], 'xy');
saveas(fig13_2,'figuras_tese/sec13_acao_controlo.png');

% ---- Figura 3: Velocidades — dois painéis (observador | deriv. discreta) ----
fig13_3 = figure('Name','Sec13 - Estimativas de velocidade','Color','w', ...
    'Position',[100 100 900 560]);
tl13_3 = tiledlayout(fig13_3, 2, 1, 'TileSpacing','compact', 'Padding','compact');

ax13_3a = nexttile(tl13_3);
plot(ax13_3a, t_casc, res_obs_q.vel_hat, 'Color',cor_obs, 'LineWidth',lw); hold(ax13_3a,'on');
plot(ax13_3a, t_casc, res_obs_q.ref_vel, 'k--', 'LineWidth',2.0);
ylabel(ax13_3a, 'Velocidade [pos/s]');
lgd13_3a = legend(ax13_3a, {'Observador','Ref. velocidade'}, ...
    'Orientation','horizontal','FontSize',12);
lgd13_3a.Location = 'northoutside';
grid(ax13_3a,'on'); box(ax13_3a,'on'); set(ax13_3a,'FontSize',12);

ax13_3b = nexttile(tl13_3);
plot(ax13_3b, t_casc, res_disc_q.vel_hat, 'Color',cor_disc, 'LineWidth',lw); hold(ax13_3b,'on');
plot(ax13_3b, t_casc, res_disc_q.ref_vel, 'k--', 'LineWidth',2.0);
xlabel(ax13_3b, 'Tempo [s]');
ylabel(ax13_3b, 'Velocidade [pos/s]');
lgd13_3b = legend(ax13_3b, {'Deriv. discreta','Ref. velocidade'}, ...
    'Orientation','horizontal','FontSize',12);
lgd13_3b.Location = 'northoutside';
grid(ax13_3b,'on'); box(ax13_3b,'on'); set(ax13_3b,'FontSize',12);

linkaxes([ax13_3a, ax13_3b], 'x');
saveas(fig13_3,'figuras_tese/sec13_velocidades_comparacao.png');

% ---- Figura 4: Comparação L_opt vs L_opt_q — posição | velocidade | PWM ----
cor_lq = [0.47 0.67 0.19];   % verde para L_opt_q

fig13_4 = figure('Name','Sec13 - L_opt vs L_opt_q','Color','w', ...
    'Position',[100 100 900 700]);
tl13_4 = tiledlayout(fig13_4, 3, 1, 'TileSpacing','compact', 'Padding','compact');

ax13_4a = nexttile(tl13_4);
plot(ax13_4a, t_casc, r_pos,               'k--', 'LineWidth',1.2); hold(ax13_4a,'on');
plot(ax13_4a, t_casc, res_obs_q.pos_true,  'Color',cor_obs, 'LineWidth',lw);
plot(ax13_4a, t_casc, res_obs_q2.pos_true, 'Color',cor_lq,  'LineWidth',lw);
ylabel(ax13_4a, 'Posição');
lgd13_4a = legend(ax13_4a, {'Referência','L_{opt}','L_{opt,q}'}, ...
    'Orientation','horizontal','FontSize',12);
lgd13_4a.Location = 'northoutside';
grid(ax13_4a,'on'); box(ax13_4a,'on'); set(ax13_4a,'FontSize',12);

ax13_4b = nexttile(tl13_4);
plot(ax13_4b, t_casc, res_obs_q.vel_hat,  'Color',cor_obs, 'LineWidth',lw); hold(ax13_4b,'on');
plot(ax13_4b, t_casc, res_obs_q2.vel_hat, 'Color',cor_lq,  'LineWidth',lw);
plot(ax13_4b, t_casc, res_obs_q.ref_vel,  'k--', 'LineWidth',2.0);
ylabel(ax13_4b, 'Velocidade [pos/s]');
lgd13_4b = legend(ax13_4b, {'L_{opt}','L_{opt,q}','Ref. velocidade'}, ...
    'Orientation','horizontal','FontSize',12);
lgd13_4b.Location = 'northoutside';
grid(ax13_4b,'on'); box(ax13_4b,'on'); set(ax13_4b,'FontSize',12);

ax13_4c = nexttile(tl13_4);
plot(ax13_4c, t_casc, res_obs_q.u,  'Color',cor_obs, 'LineWidth',lw); hold(ax13_4c,'on');
plot(ax13_4c, t_casc, res_obs_q2.u, 'Color',cor_lq,  'LineWidth',lw);
yline(ax13_4c,  255, ':k', 'LineWidth',1.0);
yline(ax13_4c, -255, ':k', 'LineWidth',1.0);
xlabel(ax13_4c, 'Tempo [s]'); ylabel(ax13_4c, 'PWM');
lgd13_4c = legend(ax13_4c, {'L_{opt}','L_{opt,q}'}, ...
    'Orientation','horizontal','FontSize',12);
lgd13_4c.Location = 'northoutside';
grid(ax13_4c,'on'); box(ax13_4c,'on'); set(ax13_4c,'FontSize',12);

linkaxes([ax13_4a, ax13_4b, ax13_4c], 'x');
saveas(fig13_4,'figuras_tese/sec13_comparacao_polos_ruido.png');

fprintf('Figuras da secção 13 guardadas em figuras_tese/\n');

%% =========================================================
% SECÇÃO 14 — Comparação final com ruído de quantização ±1:
%             cascata + observador vs controlador PI direto
%
% Objetivo: avaliar qual das duas estratégias de controlo é
% mais robusta na presença de ruído de quantização ±1 na
% posição medida. O estimador usado é o observador (L_opt),
% identificado como melhor estimador na secção 13.
%
% Requer das secções anteriores:
%   Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc
%   Aobs, Bobs, Cobs, Cvel
%   L_opt, paramPos_casc, paramVel_casc
%   ganhos_pos (para paramPI_pos: Kp_PI, Ti_PI)
%   r_pos, t_casc, Ts
%   calcular_metricas, pid_universal_astrom
%   sim_cascata_com_ruido (definida na secção 13)
% =========================================================
close all;

% ---- Reutilizar o mesmo ruído da secção 13 ----
% (noise_vec já existe no workspace; se não, recriar com rng(0))
if ~exist('noise_vec','var')
    rng(0);
    noise_vec = noise_amp * (2*rand(numel(r_pos),1) - 1);
end

% ---- Parâmetros do controlador PI direto de posição ----
% (sintonizado sobre G_pos na secção 3)
Nf = 10; b_ref = 1;
paramPI_direto.modo = 'PI';
paramPI_direto.Kp   = ganhos_pos.Kp_PI;
paramPI_direto.Ti   = ganhos_pos.Ti_PI;
paramPI_direto.Td   = 0;
paramPI_direto.Ts   = Ts;
paramPI_direto.N    = Nf;
paramPI_direto.b    = b_ref;
paramPI_direto.umin = -255;
paramPI_direto.umax =  255;

% ---- Simulação 1: cascata + observador (L_opt) com ruído ----
% (reutiliza res_obs_q da secção 13, se existir; caso contrário recalcula)
if ~exist('res_obs_q','var')
    res_obs_q = sim_cascata_com_ruido( ...
        Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
        Aobs, Bobs, Cobs, Cvel, ...
        r_pos, paramPos_casc, paramVel_casc, L_opt, Ts, ...
        noise_vec, true);
end

% ---- Simulação 2: PI direto com ruído ----
res_pi_q = sim_direto_com_ruido( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    r_pos, paramPI_direto, Ts, noise_vec);


% ---- Comparação: cascata vs controladores diretos (COM ruído ±1) ----
% Parâmetros do controlador P direto de posição
paramP_direto.modo = 'P';
paramP_direto.Kp   = ganhos_pos.Kp_P;
paramP_direto.Ti   = Inf;
paramP_direto.Td   = 0;
paramP_direto.Ts   = Ts;
paramP_direto.N    = Nf;
paramP_direto.b    = b_ref;
paramP_direto.umin = -255;
paramP_direto.umax =  255;

res_P_q = sim_direto_com_ruido( ...
    Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    r_pos, paramP_direto, Ts, noise_vec);

% ---- Métricas ----
met_casc_q = calcular_metricas(r_pos, res_obs_q.pos_true, res_obs_q.u, Ts);
met_pi_q   = calcular_metricas(r_pos, res_pi_q.pos_true,  res_pi_q.u,  Ts);
met_P_q = calcular_metricas(r_pos, res_P_q.pos_true, res_P_q.u, Ts);


tabela_14 = table( ...
    ["Cascata + observador"; "PI direto";"P direto"  ], ...
    [met_casc_q.RMSE;   met_pi_q.RMSE;   met_P_q.RMSE; ], ...
    [met_casc_q.Ju;     met_pi_q.Ju;     met_P_q.Ju; ], ...
    [met_casc_q.J_ITSE; met_pi_q.J_ITSE; met_P_q.J_ITSE; ], ...
    [met_casc_q.J_du;   met_pi_q.J_du;   met_P_q.J_du; ], ...
    'VariableNames',{'Estrategia','RMSE','Ju','J_ITSE','J_du'});

fprintf('P direto (ruído): RMSE=%.4f  Ju=%.1f  J_ITSE=%.2f  J_du=%.1f\n', ...
    met_P_q.RMSE, met_P_q.Ju, met_P_q.J_ITSE, met_P_q.J_du);

fprintf('\n===== SEC. 14 — COMPARAÇÃO FINAL COM RUÍDO ±%.0f =====\n', noise_amp);
disp(tabela_14)
writetable(tabela_14,'metricas_sec14_comp_final_quantizacao.csv');

% ---- Estilo ----
cor_casc = [0.00 0.45 0.74];  % azul
cor_pi   = [0.85 0.33 0.10];  % laranja
lw = 1.4;

% ---- Figura 1: Seguimento da posição ----
fig14_1 = figure('Name','Sec14 - Seguimento posição','Color','w', ...
    'Position',[100 100 900 380]);
ax14_1 = axes(fig14_1);
plot(ax14_1, t_casc, r_pos,              'k--','LineWidth',1.2); hold(ax14_1,'on');
plot(ax14_1, t_casc, res_obs_q.pos_true, 'Color',cor_casc, 'LineWidth',lw);
plot(ax14_1, t_casc, res_pi_q.pos_true,  'Color',cor_pi,   'LineWidth',lw);
xlabel(ax14_1, 'Tempo [s]'); ylabel(ax14_1, 'Posição');
lgd14_1 = legend(ax14_1, {'Referência','Cascata + observador','PI direto'}, ...
    'Orientation','horizontal','FontSize',12);
lgd14_1.Location = 'northoutside';
grid(ax14_1,'on'); box(ax14_1,'on'); set(ax14_1,'FontSize',12);
saveas(fig14_1,'figuras_tese/sec14_seguimento_posicao.png');

% ---- Figura 2: Ação de controlo (dois painéis para maior legibilidade) ----
fig14_2 = figure('Name','Sec14 - Ação de controlo','Color','w', ...
    'Position',[100 100 900 560]);
tl14_2 = tiledlayout(fig14_2, 2, 1, 'TileSpacing','compact', 'Padding','compact');

ax14_2a = nexttile(tl14_2);
plot(ax14_2a, t_casc, res_obs_q.u, 'Color',cor_casc, 'LineWidth',lw);
yline(ax14_2a,  255, ':k', 'LineWidth',1.0);
yline(ax14_2a, -255, ':k', 'LineWidth',1.0);
ylabel(ax14_2a, 'PWM');
lgd14_2a = legend(ax14_2a, {'Cascata + observador'}, 'Orientation','horizontal','FontSize',12);
lgd14_2a.Location = 'northoutside';
grid(ax14_2a,'on'); box(ax14_2a,'on'); set(ax14_2a,'FontSize',12);

ax14_2b = nexttile(tl14_2);
plot(ax14_2b, t_casc, res_pi_q.u, 'Color',cor_pi, 'LineWidth',lw);
yline(ax14_2b,  255, ':k', 'LineWidth',1.0);
yline(ax14_2b, -255, ':k', 'LineWidth',1.0);
xlabel(ax14_2b, 'Tempo [s]');
ylabel(ax14_2b, 'PWM');
lgd14_2b = legend(ax14_2b, {'PI direto'}, 'Orientation','horizontal','FontSize',12);
lgd14_2b.Location = 'northoutside';
grid(ax14_2b,'on'); box(ax14_2b,'on'); set(ax14_2b,'FontSize',12);

linkaxes([ax14_2a, ax14_2b], 'xy');
saveas(fig14_2,'figuras_tese/sec14_acao_controlo.png');

% ---- Figura 3: Velocidade — dois painéis (cascata+observador | PI direto) ----
% Painel 1: estimativa suave do observador vs referência de velocidade
% Painel 2: derivada discreta da posição do PI direto (velocidade implícita)
vel_pi_disc = [0; diff(res_pi_q.pos_true) / Ts];

fig14_3 = figure('Name','Sec14 - Velocidade','Color','w', ...
    'Position',[100 100 900 560]);
tl14_3 = tiledlayout(fig14_3, 2, 1, 'TileSpacing','compact', 'Padding','compact');

ax14_3a = nexttile(tl14_3);
plot(ax14_3a, t_casc, res_obs_q.vel_hat, 'Color',cor_casc, 'LineWidth',lw); hold(ax14_3a,'on');
plot(ax14_3a, t_casc, res_obs_q.ref_vel, 'k--', 'LineWidth',2.0);
ylabel(ax14_3a, 'Velocidade [pos/s]');
lgd14_3a = legend(ax14_3a, {'Vel. observador','Ref. velocidade'}, ...
    'Orientation','horizontal','FontSize',12);
lgd14_3a.Location = 'northoutside';
grid(ax14_3a,'on'); box(ax14_3a,'on'); set(ax14_3a,'FontSize',12);

ax14_3b = nexttile(tl14_3);
plot(ax14_3b, t_casc, vel_pi_disc,       'Color',cor_pi,   'LineWidth',lw); hold(ax14_3b,'on');
plot(ax14_3b, t_casc, res_obs_q.ref_vel, 'k--', 'LineWidth',2.0);
xlabel(ax14_3b, 'Tempo [s]');
ylabel(ax14_3b, 'Velocidade [pos/s]');
lgd14_3b = legend(ax14_3b, {'Deriv. discreta (PI direto)','Ref. velocidade'}, ...
    'Orientation','horizontal','FontSize',12);
lgd14_3b.Location = 'northoutside';
grid(ax14_3b,'on'); box(ax14_3b,'on'); set(ax14_3b,'FontSize',12);

linkaxes([ax14_3a, ax14_3b], 'x');
saveas(fig14_3,'figuras_tese/sec14_velocidade_cascata.png');


% ---- comp_pos_vs_cascata_ref.png — seguimento de posição com ruído ----
plot_compara_pos_thesis(t_casc, r_pos, ...
    res_P_q.pos_true, res_pi_q.pos_true, res_obs_q.pos_true, ...
    {'Ref.', 'P direto', 'PI direto', 'Cascata (observador)'}, ...
    fullfile(OUT_DIR, 'comp_pos_vs_cascata_ref.png'));

% ---- comp_pos_vs_cascata_u.png — ação de controlo com ruído ----
plot_compara_u_thesis(t_casc, ...
    res_P_q.u, res_pi_q.u, res_obs_q.u, ...
    {'P direto', 'PI direto', 'Cascata (observador)'}, ...
    -255, 255, fullfile(OUT_DIR, 'comp_pos_vs_cascata_u.png'));

fprintf('Figuras da secção 14 guardadas em figuras_tese/\n');

%% =========================================================
% SECÇÃO 15 — Comparação de estratégias de filtragem da
%             estimativa de velocidade do observador
%
% Filtros testados (todos a fc ≈ 5 Hz, Ts = 0.02 s):
%   1. Butterworth 1.ª ordem  [IIR, −20 dB/déc, Wn=2*fc*Ts]
%   2. Butterworth 2.ª ordem  [IIR, −40 dB/déc]
%   3. Butterworth 3.ª ordem  [IIR, −60 dB/déc]
%   4. Média móvel FIR N=5    [FIR, fase linear, fc_efetiva ≈ 4.5 Hz]
%
% O filtro é inserido entre o observador e o anel interno de
% velocidade: PI_vel recebe vel_hat_filt em vez de vel_hat.
%
% Requer Signal Processing Toolbox (butter).
% Requer: res_obs_q, met_obs_q, rmse_vel_obs_q, noise_vec,
%         Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc,
%         Aobs, Bobs, Cobs, Cvel, L_opt,
%         paramPos_casc, paramVel_casc, r_pos, t_casc, Ts
% =========================================================
close all;

fc15  = 5;                        % frequência de corte comum [Hz]
Wn15  = 2 * fc15 * Ts;            % frequência normalizada (0–1)
N_ma  = 5;                        % comprimento da média móvel

[b15_1, a15_1] = butter(1, Wn15);
[b15_2, a15_2] = butter(2, Wn15);
[b15_3, a15_3] = butter(3, Wn15);
b15_ma = ones(1, N_ma) / N_ma;  a15_ma = 1;

filtros15 = { {b15_1, a15_1, 'Butter. 1.ª ordem'}, ...
              {b15_2, a15_2, 'Butter. 2.ª ordem'}, ...
              {b15_3, a15_3, 'Butter. 3.ª ordem'}, ...
              {b15_ma, a15_ma, 'Média móvel (N=5)'} };
N_filt15 = numel(filtros15);

% ---- Simulações ----
res_filt15   = cell(N_filt15, 1);
met_filt15   = cell(N_filt15, 1);
rmse_vel_f15 = zeros(N_filt15, 1);

for ii = 1:N_filt15
    res_filt15{ii} = sim_cascata_obs_filtrado_gen( ...
        Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
        Aobs, Bobs, Cobs, Cvel, ...
        r_pos, paramPos_casc, paramVel_casc, L_opt, Ts, ...
        noise_vec, filtros15{ii}{1}, filtros15{ii}{2});
    met_filt15{ii}    = calcular_metricas(r_pos, ...
        res_filt15{ii}.pos_true, res_filt15{ii}.u, Ts);
    rmse_vel_f15(ii)  = sqrt(mean( ...
        (res_filt15{ii}.vel_model - res_filt15{ii}.vel_hat_filt).^2));
end

% ---- Tabela de métricas (sem filtro + 4 filtros) ----
leg_tab15 = ["Sem filtro"; "Butter. 1.ª ordem"; "Butter. 2.ª ordem"; ...
             "Butter. 3.ª ordem"; "Média móvel (N=5)"];
RMSE_p15 = [met_obs_q.RMSE;   cellfun(@(m) m.RMSE,   met_filt15)];
RMSE_v15 = [rmse_vel_obs_q;   rmse_vel_f15];
Ju_15    = [met_obs_q.Ju;     cellfun(@(m) m.Ju,     met_filt15)];
JITSE15  = [met_obs_q.J_ITSE; cellfun(@(m) m.J_ITSE, met_filt15)];
Jdu_15   = [met_obs_q.J_du;   cellfun(@(m) m.J_du,   met_filt15)];

tabela_15 = table(leg_tab15, RMSE_p15, RMSE_v15, Ju_15, JITSE15, Jdu_15, ...
    'VariableNames',{'Metodo','RMSE_pos','RMSE_vel','Ju','J_ITSE','J_du'});

fprintf('\n===== SEC. 15 — COMPARAÇÃO DE FILTROS (RUÍDO ±%.0f) =====\n', noise_amp);
disp(tabela_15);
writetable(tabela_15, fullfile(OUT_DIR, 'metricas_sec15_filtros.csv'));

% ---- Estilo ----
cor_sf15  = [0.00 0.45 0.74];   % azul      — sem filtro
cor_b1_15 = [0.85 0.33 0.10];   % laranja   — Butter. 1.ª ordem
cor_b2_15 = [0.47 0.67 0.19];   % verde     — Butter. 2.ª ordem
cor_b3_15 = [0.49 0.18 0.56];   % púrpura   — Butter. 3.ª ordem
cor_ma_15 = [0.93 0.69 0.13];   % amarelo   — Média móvel
cores_filt15 = {cor_b1_15, cor_b2_15, cor_b3_15, cor_ma_15};
lw = 1.4;

leg_fig15 = {'Butter. 1.ª ordem','Butter. 2.ª ordem', ...
             'Butter. 3.ª ordem','Média móvel (N=5)'};

% ---- Figura 1: seguimento de posição (sobrepostos) ----
fig15_1 = figure('Name','Sec15 - Posição','Color','w', ...
    'Position',[100 100 900 380]);
ax15_1 = axes(fig15_1);
plot(ax15_1, t_casc, res_obs_q.pos_true, 'Color',cor_sf15,  'LineWidth',lw);
hold(ax15_1,'on');
for ii = 1:N_filt15
    plot(ax15_1, t_casc, res_filt15{ii}.pos_true, ...
        'Color',cores_filt15{ii}, 'LineWidth',lw);
end
plot(ax15_1, t_casc, r_pos, 'k--', 'LineWidth',1.8);
xlabel(ax15_1,'Tempo [s]');  ylabel(ax15_1,'Posição [passos]');
lgd15_1 = legend(ax15_1, [{'Sem filtro'}, leg_fig15, {'Referência'}], ...
    'Orientation','horizontal','FontSize',10,'NumColumns',3);
lgd15_1.Location = 'northoutside';
grid(ax15_1,'on');  box(ax15_1,'on');  set(ax15_1,'FontSize',12);
saveas(fig15_1, fullfile(OUT_DIR,'sec15_posicao.png'));

% ---- Figura 2: estimativas de velocidade — 2×2 painéis ----
fig15_2 = figure('Name','Sec15 - Velocidade','Color','w', ...
    'Position',[100 100 900 700]);
tl15_2 = tiledlayout(fig15_2, 2, 2, 'TileSpacing','compact','Padding','compact');
ax15_v = gobjects(N_filt15, 1);
for ii = 1:N_filt15
    ax15_v(ii) = nexttile(tl15_2);
    plot(ax15_v(ii), t_casc, res_filt15{ii}.vel_hat_filt, ...
        'Color',cores_filt15{ii}, 'LineWidth',lw);
    hold(ax15_v(ii),'on');
    plot(ax15_v(ii), t_casc, res_obs_q.ref_vel, 'k--', 'LineWidth',1.8);
    grid(ax15_v(ii),'on');  box(ax15_v(ii),'on');  set(ax15_v(ii),'FontSize',11);
    ylabel(ax15_v(ii),'Vel. [passos/s]');
    lgdv = legend(ax15_v(ii), {leg_fig15{ii},'Ref. velocidade'}, ...
        'Orientation','horizontal','FontSize',10);
    lgdv.Location = 'northoutside';
end
xlabel(ax15_v(3),'Tempo [s]');  xlabel(ax15_v(4),'Tempo [s]');
linkaxes(ax15_v,'x');
saveas(fig15_2, fullfile(OUT_DIR,'sec15_velocidades.png'));

% ---- Figura 3: ações de controlo — 2×2 painéis ----
fig15_3 = figure('Name','Sec15 - Controlo','Color','w', ...
    'Position',[100 100 900 700]);
tl15_3 = tiledlayout(fig15_3, 2, 2, 'TileSpacing','compact','Padding','compact');
ax15_u = gobjects(N_filt15, 1);
for ii = 1:N_filt15
    ax15_u(ii) = nexttile(tl15_3);
    plot(ax15_u(ii), t_casc, res_filt15{ii}.u, ...
        'Color',cores_filt15{ii}, 'LineWidth',lw);
    yline(ax15_u(ii),  255, ':k', 'LineWidth',1.0);
    yline(ax15_u(ii), -255, ':k', 'LineWidth',1.0);
    grid(ax15_u(ii),'on');  box(ax15_u(ii),'on');  set(ax15_u(ii),'FontSize',11);
    ylabel(ax15_u(ii),'PWM');
    lgdu = legend(ax15_u(ii), {leg_fig15{ii}}, ...
        'Orientation','horizontal','FontSize',10);
    lgdu.Location = 'northoutside';
end
xlabel(ax15_u(3),'Tempo [s]');  xlabel(ax15_u(4),'Tempo [s]');
linkaxes(ax15_u,'xy');
saveas(fig15_3, fullfile(OUT_DIR,'sec15_controlo.png'));

fprintf('Figuras da secção 15 guardadas em %s\n', OUT_DIR);

%% =========================================================
% SECÇÃO 16 — Figuras para artigo científico (inglês)
%
% Figura 1 — Anel externo (article_fig1_outer):
%   1.1  Position [steps]   — r_p(k) + p(k)
%   1.2  Velocity [steps/s] — r_v(k)   (saída do anel externo)
%
% Figura 2 — Anel interno (article_fig2_inner):
%   2.1  Velocity [steps/s] — r_v(k) + v̂(k)
%   2.2  PWM                — u(k)  + saturação (±255)
%
% Dados: observador sem ruído (res_obs_cmp, L_opt)
% Formato: IEEE coluna simples (8,6 × 10 cm por figura)
% Exportação: PDF vetorial + PNG 300 DPI
% =========================================================
close all;

% ---- Parâmetros de estilo comuns ----
lw_sig = 1.5;   % séries de dados
lw_ref = 1.5;   % referências (tracejado)
lw_sat = 0.9;   % linhas de saturação (pontilhado)
fs_ax  = 9;     % fonte dos eixos [pt]
fs_lgd = 8;     % fonte das legendas [pt]

col_meas = [0.00 0.45 0.74];   % azul   — p(k) / v̂(k)
col_ref  = [0.00 0.00 0.00];   % preto  — referências
col_u    = [0.85 0.33 0.10];   % laranja — u(k)

% =========================================================
% Figura 1 — Anel externo: seguimento de posição
% =========================================================
fig16a = figure('Color','w','Units','centimeters','Position',[2 2 8.6 10]);
tl16a  = tiledlayout(fig16a, 2, 1, 'TileSpacing','compact','Padding','compact');

% -- Subplot 1.1: Posição --
ax16_11 = nexttile(tl16a);
h11_rp  = plot(ax16_11, t_casc, r_pos, '--', 'Color',col_ref, 'LineWidth',lw_ref);
hold(ax16_11,'on');
h11_p   = plot(ax16_11, t_casc, res_obs_cmp.pos_true, 'Color',col_meas, 'LineWidth',lw_sig);
ylabel(ax16_11,'Position [steps]','FontSize',fs_ax);
lgd16_11 = legend(ax16_11, [h11_rp, h11_p], {'$r_p(k)$','$p(k)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd,'NumColumns',2);
lgd16_11.Location = 'northoutside';
grid(ax16_11,'on'); box(ax16_11,'on');
set(ax16_11,'FontSize',fs_ax,'XTickLabel',[]);

% -- Subplot 1.2: Referência de velocidade (saída do anel externo) --
ax16_12 = nexttile(tl16a);
h12_rv  = plot(ax16_12, t_casc, res_obs_cmp.ref_vel, '--', 'Color',col_ref, 'LineWidth',lw_ref);
xlabel(ax16_12,'Time [s]','FontSize',fs_ax);
ylabel(ax16_12,'Velocity [steps/s]','FontSize',fs_ax);
lgd16_12 = legend(ax16_12, h12_rv, {'$r_v(k)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd);
lgd16_12.Location = 'northoutside';
grid(ax16_12,'on'); box(ax16_12,'on');
set(ax16_12,'FontSize',fs_ax);

linkaxes([ax16_11, ax16_12],'x');

exportgraphics(fig16a, fullfile(OUT_DIR,'article_fig1_outer.pdf'), 'ContentType','vector');
exportgraphics(fig16a, fullfile(OUT_DIR,'article_fig1_outer.png'), 'Resolution',300);

% =========================================================
% Figura 2 — Anel interno: velocidade e controlo
% =========================================================
fig16b = figure('Color','w','Units','centimeters','Position',[12 2 8.6 10]);
tl16b  = tiledlayout(fig16b, 2, 1, 'TileSpacing','compact','Padding','compact');

% -- Subplot 2.1: Velocidade --
ax16_21 = nexttile(tl16b);
h21_rv  = plot(ax16_21, t_casc, res_obs_cmp.ref_vel, '--', 'Color',col_ref, 'LineWidth',lw_ref);
hold(ax16_21,'on');
h21_v   = plot(ax16_21, t_casc, res_obs_cmp.vel_hat_obs, 'Color',col_meas, 'LineWidth',lw_sig);
ylabel(ax16_21,'Velocity [steps/s]','FontSize',fs_ax);
lgd16_21 = legend(ax16_21, [h21_rv, h21_v], {'$r_v(k)$','$\hat{v}(k)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd,'NumColumns',2);
lgd16_21.Location = 'northoutside';
grid(ax16_21,'on'); box(ax16_21,'on');
set(ax16_21,'FontSize',fs_ax,'XTickLabel',[]);

% -- Subplot 2.2: Ação de controlo --
ax16_22 = nexttile(tl16b);
h22_u   = plot(ax16_22, t_casc, res_obs_cmp.u, 'Color',col_u, 'LineWidth',lw_sig);
hold(ax16_22,'on');
h22_sat = yline(ax16_22,  255, ':k', 'LineWidth',lw_sat);
          yline(ax16_22, -255, ':k', 'LineWidth',lw_sat, 'HandleVisibility','off');
ylim(ax16_22, [-285 285]);
xlabel(ax16_22,'Time [s]','FontSize',fs_ax);
ylabel(ax16_22,'PWM','FontSize',fs_ax);
lgd16_22 = legend(ax16_22, [h22_u, h22_sat], {'$u(k)$','Sat. $(\pm255)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd,'NumColumns',2);
lgd16_22.Location = 'northoutside';
grid(ax16_22,'on'); box(ax16_22,'on');
set(ax16_22,'FontSize',fs_ax);

linkaxes([ax16_21, ax16_22],'x');

exportgraphics(fig16b, fullfile(OUT_DIR,'article_fig2_inner.pdf'), 'ContentType','vector');
exportgraphics(fig16b, fullfile(OUT_DIR,'article_fig2_inner.png'), 'Resolution',300);

fprintf('Figuras do artigo guardadas em %s\n', OUT_DIR);

%% =========================================================
% SECÇÃO 17 — Figura combinada para artigo (3 subgráficos)
%
% Uma figura com 3 painéis empilhados verticalmente:
%   17.1  Position [steps]   — r_p(k) + p(k)
%   17.2  Velocity [steps/s] — r_v(k) + v̂(k)
%   17.3  PWM                — u(k)  + saturação (±255)
%
% Legendas no estilo da Secção 16 (intérprete LaTeX, por cima de
% cada painel).
%
% Fonte de dados: res_art (por omissão = res_obs_cmp, observador
% sem ruído). Para usar dados experimentais do protótipo, basta
% substituir res_art e o vetor de tempo abaixo.
% =========================================================
close all;

res_art = res_obs_cmp;   % <-- trocar por dados experimentais se necessário
t_art   = t_casc;        % <-- vetor de tempo correspondente
r_p_art = r_pos;         % <-- referência de posição

% ---- Estilo (igual à Secção 16) ----
lw_sig = 1.5;  lw_ref = 1.5;  lw_sat = 0.9;
fs_ax  = 9;    fs_lgd = 8;
col_meas = [0.00 0.45 0.74];   % azul   — posição / velocidade
col_ref  = [0.00 0.00 0.00];   % preto  — referências
col_u    = [0.85 0.33 0.10];   % laranja — ação de controlo

% ---- Figura ----
fig17 = figure('Color','w','Units','centimeters','Position',[2 2 8.6 14]);
tl17  = tiledlayout(fig17, 3, 1, 'TileSpacing','compact','Padding','compact');

% -- Subplot 17.1: Posição --
ax17_1 = nexttile(tl17);
h17_rp = plot(ax17_1, t_art, r_p_art, '--', 'Color',col_ref, 'LineWidth',lw_ref);
hold(ax17_1,'on');
h17_p  = plot(ax17_1, t_art, res_art.pos_true, 'Color',col_meas, 'LineWidth',lw_sig);
ylabel(ax17_1,'Position [steps]','FontSize',fs_ax);
lgd17_1 = legend(ax17_1, [h17_rp, h17_p], {'$r_p(k)$','$p(k)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd,'NumColumns',2);
lgd17_1.Location = 'northoutside';
grid(ax17_1,'on'); box(ax17_1,'on');
set(ax17_1,'FontSize',fs_ax,'XTickLabel',[]);

% -- Subplot 17.2: Velocidade --
ax17_2 = nexttile(tl17);
h17_rv = plot(ax17_2, t_art, res_art.ref_vel, '--', 'Color',col_ref, 'LineWidth',lw_ref);
hold(ax17_2,'on');
h17_v  = plot(ax17_2, t_art, res_art.vel_hat_obs, 'Color',col_meas, 'LineWidth',lw_sig);
ylabel(ax17_2,'Velocity [steps/s]','FontSize',fs_ax);
lgd17_2 = legend(ax17_2, [h17_rv, h17_v], {'$r_v(k)$','$\hat{v}(k)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd,'NumColumns',2);
lgd17_2.Location = 'northoutside';
grid(ax17_2,'on'); box(ax17_2,'on');
set(ax17_2,'FontSize',fs_ax,'XTickLabel',[]);

% -- Subplot 17.3: Ação de controlo --
ax17_3 = nexttile(tl17);
h17_u   = plot(ax17_3, t_art, res_art.u, 'Color',col_u, 'LineWidth',lw_sig);
hold(ax17_3,'on');
h17_sat = yline(ax17_3,  255, ':k', 'LineWidth',lw_sat);
          yline(ax17_3, -255, ':k', 'LineWidth',lw_sat, 'HandleVisibility','off');
ylim(ax17_3, [-285 285]);
xlabel(ax17_3,'Time [s]','FontSize',fs_ax);
ylabel(ax17_3,'PWM','FontSize',fs_ax);
lgd17_3 = legend(ax17_3, [h17_u, h17_sat], {'$u(k)$','Sat. $(\pm255)$'}, ...
    'Interpreter','latex','Orientation','horizontal','FontSize',fs_lgd,'NumColumns',2);
lgd17_3.Location = 'northoutside';
grid(ax17_3,'on'); box(ax17_3,'on');
set(ax17_3,'FontSize',fs_ax);

linkaxes([ax17_1, ax17_2, ax17_3], 'x');

% ---- Exportação ----
exportgraphics(fig17, fullfile(OUT_DIR,'cascade_sim.pdf'), 'ContentType','vector');
exportgraphics(fig17, fullfile(OUT_DIR,'cascade_sim.png'), 'Resolution',300);

fprintf('Figura combinada (Secção 17) guardada em %s\n', OUT_DIR);

%% ========================================================
% FUNÇÕES LOCAIS DE PLOT (estilo tese)
% =========================================================

function plot_relay_thesis(res, ref, ylab1, ylab2, fname)
% Figura de relay: saída + controlo, dois painéis empilhados.
% Sem título; eixos identificados; legenda acima da figura.

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 14]);
    tl = tiledlayout(fig, 2, 1, 'TileSpacing','compact', 'Padding','compact');

    t2 = (0:numel(res.y_log)-1)' * res.Ts;

    ax1 = nexttile(tl);
    plot(ax1, t2, res.y_log, 'LineWidth', 1.5); hold(ax1,'on');
    yline(ax1, ref, '--k', 'LineWidth', 1.5);
    grid(ax1,'on');
    xlabel(ax1, 'Tempo (s)');
    ylabel(ax1, ylab1);
    lgd = legend(ax1, {'Saída','Referência'}, ...
        'Orientation','horizontal','FontSize',13);
    lgd.Layout.Tile = 'north';

    ax2 = nexttile(tl);
    stairs(ax2, t2, res.u_log, 'LineWidth', 1.4, 'Color', [0.85 0.33 0.10]);
    grid(ax2,'on');
    xlabel(ax2, 'Tempo (s)');
    ylabel(ax2, ylab2);

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

function plot_pid_thesis(t, r, y, u, ylab1, ylab2, umin_sat, umax_sat, fname)
% Figura padrão P/PI/PID: seguimento + ação de controlo.

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 14]);
    tl = tiledlayout(fig, 2, 1, 'TileSpacing','compact', 'Padding','compact');

    ax1 = nexttile(tl);
    plot(ax1, t, r, '--k', 'LineWidth', 1.8); hold(ax1,'on');
    plot(ax1, t, y, 'LineWidth', 1.5, 'Color', [0 0.45 0.74]);
    grid(ax1,'on');
    xlabel(ax1, 'Tempo (s)');
    ylabel(ax1, ylab1);
    lgd = legend(ax1, {'Referência','Saída'}, ...
        'Orientation','horizontal','FontSize',13);
    lgd.Layout.Tile = 'north';

    ax2 = nexttile(tl);
    plot(ax2, t, u, 'LineWidth', 1.3, 'Color', [0.85 0.33 0.10]); hold(ax2,'on');
    yline(ax2, umax_sat, ':k', 'LineWidth', 1.0);
    yline(ax2, umin_sat, ':k', 'LineWidth', 1.0);
    grid(ax2,'on');
    xlabel(ax2, 'Tempo (s)');
    ylabel(ax2, ylab2);

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

function plot_custo_thesis(T_hist, fname)
% Evolução do custo do patternsearch.

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 10]);
    ax = axes(fig);
    plot(ax, T_hist.iter, T_hist.fval, '-o', 'LineWidth', 1.5, ...
        'MarkerSize', 5, 'Color', [0 0.45 0.74], 'MarkerFaceColor', [0 0.45 0.74]);
    grid(ax,'on');
    xlabel(ax, 'Iteração');
    ylabel(ax, 'Custo J');

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

function plot_anel_externo_thesis(t, r_pos, pos_obs, pos_diff, fname)
% Anel externo: painel único.
%   Seguimento de posição: observador + deriv. discreta + ref. posição

    cor_obs  = [0.00 0.45 0.74];  % azul — observador
    cor_diff = [0.85 0.33 0.10];  % laranja — deriv. discreta

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 10]);
    ax  = axes(fig);
    plot(ax, t, pos_obs,  'LineWidth', 1.5, 'Color', cor_obs);  hold(ax,'on');
    plot(ax, t, pos_diff, 'LineWidth', 1.3, 'Color', cor_diff);
    plot(ax, t, r_pos,    '--k', 'LineWidth', 1.8);
    grid(ax,'on');
    xlabel(ax, 'Tempo (s)');
    ylabel(ax, 'Posição');
    lgd = legend(ax, {'Observador (L_{opt})','Deriv. discreta','Ref. posição'}, ...
        'Orientation','horizontal','FontSize',13);
    lgd.Location = 'northoutside';

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

function plot_anel_interno_thesis(t, ref_vel, vel_obs, vel_diff, fname)
% Anel interno: painel único.
%   Velocidade: observador + deriv. discreta + ref. velocidade (sobrepostos)

    cor_obs  = [0.00 0.45 0.74];  % azul — observador
    cor_diff = [0.85 0.33 0.10];  % laranja — deriv. discreta

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 10]);
    ax  = axes(fig);
    plot(ax, t, vel_obs,  'LineWidth', 1.4, 'Color', cor_obs);  hold(ax,'on');
    plot(ax, t, vel_diff, 'LineWidth', 1.2, 'Color', cor_diff);
    plot(ax, t, ref_vel,  '--k', 'LineWidth', 1.8);
    grid(ax,'on');
    xlabel(ax, 'Tempo (s)');
    ylabel(ax, 'Velocidade (passos/s)');
    lgd = legend(ax, {'Observador (L_{opt})','Deriv. discreta','Ref. velocidade'}, ...
        'Orientation','horizontal','FontSize',13);
    lgd.Location = 'northoutside';

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

function plot_compara_pos_thesis(t, r, varargin)
% Vários sinais de posição num mesmo eixo.
% O ÚLTIMO argumento é o cell array de legendas (incluindo 'Ref.').
% O penúltimo é o nome do ficheiro.

    fname  = varargin{end};
    labels = varargin{end-1};
    sinais = varargin(1:end-2);

    cores = lines(numel(sinais)+1);

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 10]);
    ax  = axes(fig);
    plot(ax, t, r, '--k', 'LineWidth', 1.8); hold(ax,'on');
    for ii = 1:numel(sinais)
        plot(ax, t, sinais{ii}, 'LineWidth', 1.4, 'Color', cores(ii+1,:));
    end
    grid(ax,'on');
    xlabel(ax, 'Tempo (s)');
    ylabel(ax, 'Posição');
    lgd = legend(ax, labels, 'Orientation','horizontal', ...
        'NumColumns', min(4,numel(labels)), 'FontSize',13);
    lgd.Location = 'northoutside';

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

function plot_compara_u_thesis(t, varargin)
% Comparação de ações de controlo.
% Últimos 4 argumentos: labels (cell), umin, umax, fname.

    fname  = varargin{end};
    umax_s = varargin{end-1};
    umin_s = varargin{end-2};
    labels = varargin{end-3};
    sinais = varargin(1:end-4);

    cores = lines(numel(sinais));

    fig = figure('Color','w','Units','centimeters','Position',[2 2 18 10]);
    ax  = axes(fig);
    hold(ax,'on');
    for ii = 1:numel(sinais)
        plot(ax, t, sinais{ii}, 'LineWidth', 1.3, 'Color', cores(ii,:));
    end
    yline(ax, umax_s, ':k', 'LineWidth', 1.0);
    yline(ax, umin_s, ':k', 'LineWidth', 1.0);
    grid(ax,'on');
    xlabel(ax, 'Tempo (s)');
    ylabel(ax, 'u(k) [PWM]');
    lgd = legend(ax, labels, 'Orientation','horizontal', ...
        'NumColumns', min(3,numel(labels)), 'FontSize',13);
    lgd.Location = 'northoutside';

    exportgraphics(fig, fname, 'Resolution', 200);
    close(fig);
end

%% ========================================================
% FUNÇÕES LOCAIS DE SIMULAÇÃO E APOIO
% =========================================================

function p = make_ctrl(modo, Kp, Ti, Td, Ts, N, b, umin, umax)
    p.modo = modo;
    p.Kp   = Kp;
    p.Ti   = Ti;
    p.Td   = Td;
    p.Ts   = Ts;
    p.N    = N;
    p.b    = b;
    p.umin = umin;
    p.umax = umax;
end

function res = relay_tuning_silent(G, Ts, Tsim, ref, d, epsilon, t_ignore)
% Versão silenciosa do relay_tuning: NÃO gera figuras internas.
% Devolve também y_log e u_log para uso pelas funções de plot.

    N = round(Tsim / Ts);
    [num, den] = tfdata(G,'v');

    na = length(den) - 1;
    nb = length(num);

    y      = zeros(N,1);
    u_sim  = zeros(N,1);
    e      = zeros(N,1);
    relay_state = 1;

    for k = max(na,nb)+1:N
        e(k) = ref - y(k-1);
        if     e(k) >  epsilon, relay_state =  1;
        elseif e(k) < -epsilon, relay_state = -1;
        end
        u_sim(k) = relay_state * d;

        yk = 0;
        for i = 1:na, yk = yk - den(i+1)*y(k-i);     end
        for j = 1:nb, yk = yk + num(j)*u_sim(k-j+1); end
        y(k) = yk;
    end

    t   = (0:N-1)' * Ts;
    idx = t > t_ignore;
    t2  = t(idx); y2 = y(idx); u2 = u_sim(idx);
    y_c = y2 - ref;

    [pks, ~] = findpeaks( y_c);
    [val, ~] = findpeaks(-y_c);
    if isempty(pks) || isempty(val)
        error('Sem oscilações suficientes para relay tuning.');
    end
    a = 0.5*(mean(abs(pks)) + mean(abs(val)));

    trocas = find(diff(sign(u2)) ~= 0) + 1;
    trocas_eq = trocas(1:2:end);
    Pu = mean(diff(t2(trocas_eq)));

    if a <= epsilon
        error('Amplitude a = %.4f <= epsilon = %.4f.', a, epsilon);
    end
    Ku = (4*d) / (pi * sqrt(a^2 - epsilon^2));

    g.Kp_P   = 0.5*Ku;
    g.Kp_PI  = 0.45*Ku;  g.Ti_PI  = Pu/1.2;  g.Ki_PI = g.Kp_PI/g.Ti_PI;
    g.Kp_PID = 0.6*Ku;   g.Ti_PID = Pu/2.0;  g.Td_PID = Pu/8.0;
    g.Ki_PID = g.Kp_PID/g.Ti_PID;  g.Kd_PID = g.Kp_PID*g.Td_PID;

    res.a       = a;
    res.Pu      = Pu;
    res.Ku      = Ku;
    res.ganhos  = g;
    res.y_log   = y2;
    res.u_log   = u2;
    res.Ts      = Ts;
end

function [y, u] = simular_malha_universal(A, B, C, D, r, params)
    N  = numel(r);
    nx = size(A,1);
    x  = zeros(nx,1);
    y  = zeros(N,1);
    u  = zeros(N,1);

    estado.I = 0; estado.D = 0; estado.y_old = 0;
    u_prev = 0;

    for k = 1:N
        y(k)    = C*x + D*u_prev;
        [u(k),estado] = pid_universal_astrom(r(k), y(k), estado, params);
        x       = A*x + B*u(k);
        u_prev  = u(k);
    end
end

function met = calcular_metricas(r, y, u, Ts)
    r = r(:); y = y(:); u = u(:);
    N = length(r);
    e = r - y;
    k = (0:N-1)';
    met.RMSE   = sqrt(sum(e.^2)/N);
    met.Ju     = sum(u.^2)/N;
    met.J_ITSE = sum((k*Ts).*(e.^2))/N;
    du         = diff(u);
    met.J_du   = sum(du.^2)/N;
end

function res = simular_cascata_observador( ...
    Apl, Bpl, Cpl, Dpl, Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos, paramVel, L, Ts)

    N     = numel(r_pos);
    nx_pl = size(Apl,1);

    x_pl    = zeros(nx_pl,1);
    x_hat   = zeros(3,1);
    x_model = zeros(3,1);

    estado_pos.I=0; estado_pos.D=0; estado_pos.y_old=0;
    estado_vel.I=0; estado_vel.D=0; estado_vel.y_old=0;

    pos_true    = zeros(N,1);
    pos_meas    = zeros(N,1);
    pos_hat     = zeros(N,1);
    vel_hat_obs = zeros(N,1);
    vel_model   = zeros(N,1);
    ref_vel     = zeros(N,1);
    u_out       = zeros(N,1);
    innov       = zeros(N,1);
    erro_vel    = zeros(N,1);

    u_prev = 0;

    for k = 1:N
        pos_true(k) = Cpl*x_pl + Dpl*u_prev;
        pos_meas(k) = pos_true(k);

        innov(k) = pos_meas(k) - Cobs*x_hat;
        x_hat    = Aobs*x_hat + Bobs*u_prev + L*innov(k);

        pos_hat(k)     = x_hat(1);
        vel_hat_obs(k) = x_hat(2);

        vel_model(k) = Cvel*x_model;

        [ref_vel(k), estado_pos] = pid_universal_astrom( ...
            r_pos(k), pos_meas(k), estado_pos, paramPos);

        erro_vel(k) = ref_vel(k) - vel_hat_obs(k);
        [u_out(k), estado_vel] = pid_universal_astrom( ...
            ref_vel(k), vel_hat_obs(k), estado_vel, paramVel);

        x_pl    = Apl*x_pl    + Bpl*u_out(k);
        x_model = Aobs*x_model + Bobs*u_out(k);

        u_prev = u_out(k);
    end

    res.pos_true    = pos_true;
    res.pos_meas    = pos_meas;
    res.pos_hat     = pos_hat;
    res.vel_hat_obs = vel_hat_obs;
    res.vel_model   = vel_model;
    res.ref_vel     = ref_vel;
    res.u           = u_out;
    res.innov       = innov;
    res.erro_vel    = erro_vel;
end

function res = simular_cascata_derivada( ...
    Apl, Bpl, Cpl, Dpl, Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos, paramVel, Ts)                                    %#ok<INUSL>

    N     = numel(r_pos);
    nx_pl = size(Apl,1);

    x_pl    = zeros(nx_pl,1);
    x_model = zeros(3,1);

    estado_pos.I=0; estado_pos.D=0; estado_pos.y_old=0;
    estado_vel.I=0; estado_vel.D=0; estado_vel.y_old=0;

    pos_true     = zeros(N,1);
    pos_meas     = zeros(N,1);
    vel_hat_diff = zeros(N,1);
    vel_model    = zeros(N,1);
    ref_vel      = zeros(N,1);
    u_out        = zeros(N,1);

    pos_meas_old = 0;
    u_prev       = 0;

    for k = 1:N
        pos_true(k) = Cpl*x_pl + Dpl*u_prev;
        pos_meas(k) = pos_true(k);

        if k == 1
            vel_hat_diff(k) = 0;
        else
            vel_hat_diff(k) = (pos_meas(k) - pos_meas_old) / Ts;
        end

        vel_model(k) = Cvel*x_model;

        [ref_vel(k), estado_pos] = pid_universal_astrom( ...
            r_pos(k), pos_meas(k), estado_pos, paramPos);

        [u_out(k), estado_vel] = pid_universal_astrom( ...
            ref_vel(k), vel_hat_diff(k), estado_vel, paramVel);

        x_pl    = Apl*x_pl    + Bpl*u_out(k);
        x_model = Aobs*x_model + Bobs*u_out(k);

        pos_meas_old = pos_meas(k);
        u_prev       = u_out(k);
    end

    res.pos_true     = pos_true;
    res.pos_meas     = pos_meas;
    res.vel_hat_diff = vel_hat_diff;
    res.vel_model    = vel_model;
    res.ref_vel      = ref_vel;
    res.u            = u_out;
end

function J = custo_polos_observador_ps( ...
    p, Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, Ts, refs_ps)

    try
        L = place(Aobs',Cobs',p)';
        res = simular_cascata_observador( ...
            Apl_casc,Bpl_casc,Cpl_casc,Dpl_casc, ...
            Aobs,Bobs,Cobs,Cvel, ...
            r_pos,paramPos_casc,paramVel_casc,L,Ts);

        met      = calcular_metricas(r_pos,res.pos_true,res.u,Ts);
        RMSE_vel = sqrt(mean((res.vel_model - res.vel_hat_obs).^2));

        J = 0.40*(met.RMSE/refs_ps.RMSE) ...
          + 0.25*(met.J_ITSE/refs_ps.J_ITSE) ...
          + 0.15*(met.J_du/refs_ps.J_du) ...
          + 0.10*(met.Ju/refs_ps.Ju) ...
          + 0.10*(RMSE_vel/refs_ps.RMSE_vel);

        if any(~isfinite([met.RMSE,met.Ju,met.J_ITSE,met.J_du,RMSE_vel]))
            J = 1e9; return;
        end
        if max(abs(res.u))       >= 255,  J = J + 5; end
        if max(abs(res.ref_vel)) >= 18.5, J = J + 2; end
        if max(abs(res.innov))   > 20,    J = J + 5; end
    catch
        J = 1e9;
    end
end

function [c, ceq] = restricoes_polos_sem_ordem_ps(p)
    sep_min = 0.03;
    c = [sep_min - abs(p(1)-p(2));
         sep_min - abs(p(1)-p(3));
         sep_min - abs(p(2)-p(3))];
    ceq = [];
end

function [stop,options,optchanged] = outfun_patternsearch_polos(optimvalues,options,flag)
    stop = false; optchanged = false;
    persistent HIST

    switch flag
        case 'init'
            HIST = struct('iter',{},'fval',{},'p1',{},'p2',{},'p3',{}, ...
                          'RMSE',{},'Ju',{},'J_ITSE',{},'J_du',{},'RMSE_vel',{});
            assignin('base','hist_polos_patternsearch',HIST);

        case 'iter'
            ctx = getappdata(0,'ps_context');
            p   = optimvalues.x(:)';
            reg.iter = optimvalues.iteration;
            reg.fval = optimvalues.fval;
            reg.p1   = p(1); reg.p2 = p(2); reg.p3 = p(3);

            try
                L_tmp   = place(ctx.Aobs',ctx.Cobs',p)';
                res_tmp = simular_cascata_observador( ...
                    ctx.Apl_casc,ctx.Bpl_casc,ctx.Cpl_casc,ctx.Dpl_casc, ...
                    ctx.Aobs,ctx.Bobs,ctx.Cobs,ctx.Cvel, ...
                    ctx.r_pos,ctx.paramPos_casc,ctx.paramVel_casc,L_tmp,ctx.Ts);
                met_tmp      = calcular_metricas(ctx.r_pos,res_tmp.pos_true,res_tmp.u,ctx.Ts);
                RMSE_vel_tmp = sqrt(mean((res_tmp.vel_model - res_tmp.vel_hat_obs).^2));
                reg.RMSE=met_tmp.RMSE; reg.Ju=met_tmp.Ju;
                reg.J_ITSE=met_tmp.J_ITSE; reg.J_du=met_tmp.J_du;
                reg.RMSE_vel=RMSE_vel_tmp;
            catch
                reg.RMSE=NaN; reg.Ju=NaN; reg.J_ITSE=NaN; reg.J_du=NaN; reg.RMSE_vel=NaN;
            end

            HIST(end+1,1) = reg;
            assignin('base','hist_polos_patternsearch',HIST);

        case 'done'
            assignin('base','hist_polos_patternsearch',HIST);
    end
end

function res = sim_cascata_com_ruido(Apl,Bpl,Cpl,Dpl, ...
    Aobs,Bobs,Cobs,Cvel, r_pos, paramPos, paramVel, L, Ts, ...
    noise_vec, usar_observador)
% Igual a simular_cascata_observador / simular_cascata_derivada
% mas com pos_meas(k) = pos_true(k) + noise_vec(k)

    N     = numel(r_pos);
    nx_pl = size(Apl,1);

    x_pl    = zeros(nx_pl,1);
    x_hat   = zeros(3,1);
    x_model = zeros(3,1);

    estado_pos.I=0; estado_pos.D=0; estado_pos.y_old=0;
    estado_vel.I=0; estado_vel.D=0; estado_vel.y_old=0;

    pos_true     = zeros(N,1);
    pos_meas     = zeros(N,1);
    vel_hat      = zeros(N,1);
    vel_model    = zeros(N,1);
    ref_vel      = zeros(N,1);
    u_out        = zeros(N,1);

    pos_meas_old = 0;
    u_prev       = 0;

    for k = 1:N
        pos_true(k) = Cpl*x_pl + Dpl*u_prev;
        pos_meas(k) = pos_true(k) + noise_vec(k);

        if usar_observador
            innov   = pos_meas(k) - Cobs*x_hat;
            x_hat   = Aobs*x_hat + Bobs*u_prev + L*innov;
            vel_hat(k) = x_hat(2);
        else
            if k == 1
                vel_hat(k) = 0;
            else
                vel_hat(k) = (pos_meas(k) - pos_meas_old) / Ts;
            end
        end

        vel_model(k) = Cvel*x_model;

        [ref_vel(k), estado_pos] = pid_universal_astrom( ...
            r_pos(k), pos_meas(k), estado_pos, paramPos);

        [u_out(k), estado_vel] = pid_universal_astrom( ...
            ref_vel(k), vel_hat(k), estado_vel, paramVel);

        x_pl    = Apl*x_pl    + Bpl*u_out(k);
        x_model = Aobs*x_model + Bobs*u_out(k);

        pos_meas_old = pos_meas(k);
        u_prev       = u_out(k);
    end

    res.pos_true  = pos_true;
    res.pos_meas  = pos_meas;
    res.vel_hat   = vel_hat;
    res.vel_model = vel_model;
    res.ref_vel   = ref_vel;
    res.u         = u_out;
end

function res = sim_direto_com_ruido(Apl,Bpl,Cpl,Dpl, ...
    r_pos, paramCtrl, Ts, noise_vec)
% Controlador direto (P ou PI) sobre a posição com ruído na medição

    N     = numel(r_pos);
    nx_pl = size(Apl,1);
    x_pl  = zeros(nx_pl,1);

    estado.I=0; estado.D=0; estado.y_old=0;

    pos_true = zeros(N,1);
    pos_meas = zeros(N,1);
    u_out    = zeros(N,1);
    u_prev   = 0;

    for k = 1:N
        pos_true(k) = Cpl*x_pl + Dpl*u_prev;
        pos_meas(k) = pos_true(k) + noise_vec(k);

        [u_out(k), estado] = pid_universal_astrom( ...
            r_pos(k), pos_meas(k), estado, paramCtrl);

        x_pl   = Apl*x_pl + Bpl*u_out(k);
        u_prev = u_out(k);
    end

    res.pos_true = pos_true;
    res.pos_meas = pos_meas;
    res.u        = u_out;
end

function J = custo_polos_obs_ruido( ...
    p, Apl_casc, Bpl_casc, Cpl_casc, Dpl_casc, ...
    Aobs, Bobs, Cobs, Cvel, ...
    r_pos, paramPos_casc, paramVel_casc, Ts, refs_ps, noise_vec)
% Função de custo para patternsearch com ruído na medição.
% Usa a mesma noise_vec fixa (rng(0)) para um custo determinístico.

    try
        L = place(Aobs',Cobs',p)';
        res = sim_cascata_com_ruido( ...
            Apl_casc,Bpl_casc,Cpl_casc,Dpl_casc, ...
            Aobs,Bobs,Cobs,Cvel, ...
            r_pos,paramPos_casc,paramVel_casc,L,Ts,noise_vec,true);

        met      = calcular_metricas(r_pos,res.pos_true,res.u,Ts);
        RMSE_vel = sqrt(mean((res.vel_model - res.vel_hat).^2));

        J = 0.40*(met.RMSE/refs_ps.RMSE) ...
          + 0.25*(met.J_ITSE/refs_ps.J_ITSE) ...
          + 0.15*(met.J_du/refs_ps.J_du) ...
          + 0.10*(met.Ju/refs_ps.Ju) ...
          + 0.10*(RMSE_vel/refs_ps.RMSE_vel);

        if any(~isfinite([met.RMSE,met.Ju,met.J_ITSE,met.J_du,RMSE_vel]))
            J = 1e9; return;
        end
        if max(abs(res.u))       >= 255,  J = J + 5; end
        if max(abs(res.ref_vel)) >= 18.5, J = J + 2; end
    catch
        J = 1e9;
    end
end

function res = sim_cascata_obs_filtrado_gen(Apl,Bpl,Cpl,Dpl, ...
    Aobs,Bobs,Cobs,Cvel, r_pos, paramPos, paramVel, L, Ts, ...
    noise_vec, b_filt, a_filt)
% Cascata com observador + filtro genérico na estimativa de velocidade,
% inserido antes do anel interno de velocidade.
%
% Aceita qualquer filtro causal definido por coeficientes [b_filt, a_filt]:
%   - Butterworth (qualquer ordem): butter(n, Wn)
%   - Média móvel FIR:              b=ones(1,N)/N, a=1
%   - IIR de 1.ª ordem manual:      b=(1-alpha), a=[1, -alpha]
%
% O processamento amostra-a-amostra é feito com filter(b,a,x,zi),
% mantendo o estado zi entre iterações (equivalente a online processing).
%
% Saídas: pos_true, vel_hat_raw, vel_hat_filt, vel_model, ref_vel, u

    N     = numel(r_pos);
    nx_pl = size(Apl,1);

    x_pl    = zeros(nx_pl,1);
    x_hat   = zeros(3,1);
    x_model = zeros(3,1);

    estado_pos.I=0; estado_pos.D=0; estado_pos.y_old=0;
    estado_vel.I=0; estado_vel.D=0; estado_vel.y_old=0;

    pos_true     = zeros(N,1);
    vel_hat_raw  = zeros(N,1);
    vel_hat_filt = zeros(N,1);
    vel_model    = zeros(N,1);
    ref_vel      = zeros(N,1);
    u_out        = zeros(N,1);

    % Estado interno do filtro (comprimento = max(ord_b, ord_a))
    ord_filt = max(length(b_filt), length(a_filt)) - 1;
    zf = zeros(ord_filt, 1);
    u_prev = 0;

    for k = 1:N
        pos_true(k) = Cpl*x_pl + Dpl*u_prev;
        pos_meas    = pos_true(k) + noise_vec(k);

        % ---- Observador de Luenberger ----
        innov          = pos_meas - Cobs*x_hat;
        x_hat          = Aobs*x_hat + Bobs*u_prev + L*innov;
        vel_hat_raw(k) = x_hat(2);

        % ---- Filtro genérico (uma amostra de cada vez, estado persistente) ----
        [vel_hat_filt(k), zf] = filter(b_filt, a_filt, vel_hat_raw(k), zf);

        vel_model(k) = Cvel*x_model;

        % ---- Anel externo (posição → ref. velocidade) ----
        [ref_vel(k), estado_pos] = pid_universal_astrom( ...
            r_pos(k), pos_meas, estado_pos, paramPos);

        % ---- Anel interno (PI velocidade usa vel_hat_filt) ----
        [u_out(k), estado_vel] = pid_universal_astrom( ...
            ref_vel(k), vel_hat_filt(k), estado_vel, paramVel);

        x_pl    = Apl*x_pl    + Bpl*u_out(k);
        x_model = Aobs*x_model + Bobs*u_out(k);
        u_prev  = u_out(k);
    end

    res.pos_true     = pos_true;
    res.vel_hat_raw  = vel_hat_raw;
    res.vel_hat_filt = vel_hat_filt;
    res.vel_model    = vel_model;
    res.ref_vel      = ref_vel;
    res.u            = u_out;
end
