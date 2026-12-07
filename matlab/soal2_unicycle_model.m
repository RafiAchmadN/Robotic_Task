%% Soal 2 - Model unicycle (diferensial) di Simulink vs lintasan CoppeliaSim
% Input : logs/soal2_trace_s<ID>_<algo>_coppelia.csv  (t, x, y, theta, v, w, clearance, mode)
%         dibuat oleh:  python -m soal2_obstacle.main --run --scen 7 --algo apf_bug2 --trace
% Model : x' = v cos(theta), y' = v sin(theta), theta' = w, dengan lag orde-1 pada v dan w
%         (menyerap dinamika roda); tau diidentifikasi dari data. Perintah (v,w) = rekaman perintah kendali
%         dari CoppeliaSim, sehingga selisih lintasan = galat model, bukan galat algoritma.
% CATATAN: ditulis tanpa akses MATLAB di lingkungan pengembang -> uji dan koreksi bila perlu.
clear; clc; close all;
scen = 7; algo = 'apf_bug2';
f = fullfile(fileparts(mfilename('fullpath')), '..', 'logs', sprintf('soal2_trace_s%d_%s_coppelia.csv', scen, algo));
T = readtable(f);
t = T.t; x = T.x; y = T.y; th = unwrap(T.theta); v = T.v; w = T.w;

% --- identifikasi tau (satu nilai untuk v dan w) dengan mencocokkan lintasan
cost = @(tau) traj_err(abs(tau), t, x, y, th, v, w);
tau  = abs(fminsearch(cost, 0.15, optimset('Display','off')));

% --- model Simulink
mdl = 'unicycle_soal2';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl); open_system(mdl);
vin  = timeseries(v, t);  win = timeseries(w, t);
assignin('base','vin',vin); assignin('base','win',win);
assignin('base','tau',tau); assignin('base','x0',x(1)); assignin('base','y0',y(1)); assignin('base','th0',th(1));
add_block('simulink/Sources/From Workspace',[mdl '/v_cmd'],'VariableName','vin','Position',[20 30 90 50]);
add_block('simulink/Sources/From Workspace',[mdl '/w_cmd'],'VariableName','win','Position',[20 130 90 150]);
add_block('simulink/Continuous/Transfer Fcn',[mdl '/lag_v'],'Numerator','[1]','Denominator','[tau 1]','Position',[130 25 200 55]);
add_block('simulink/Continuous/Transfer Fcn',[mdl '/lag_w'],'Numerator','[1]','Denominator','[tau 1]','Position',[130 125 200 155]);
add_block('simulink/Continuous/Integrator',[mdl '/int_th'],'InitialCondition','th0','Position',[250 125 280 155]);
add_block('simulink/Math Operations/Trigonometric Function',[mdl '/cos'],'Operator','cos','Position',[320 70 360 100]);
add_block('simulink/Math Operations/Trigonometric Function',[mdl '/sin'],'Operator','sin','Position',[320 170 360 200]);
add_block('simulink/Math Operations/Product',[mdl '/v_cos'],'Position',[400 40 430 75]);
add_block('simulink/Math Operations/Product',[mdl '/v_sin'],'Position',[400 140 430 175]);
add_block('simulink/Continuous/Integrator',[mdl '/int_x'],'InitialCondition','x0','Position',[470 40 500 70]);
add_block('simulink/Continuous/Integrator',[mdl '/int_y'],'InitialCondition','y0','Position',[470 140 500 170]);
add_block('simulink/Sinks/To Workspace',[mdl '/out_x'],'VariableName','xsim','SaveFormat','Timeseries','Position',[550 40 620 65]);
add_block('simulink/Sinks/To Workspace',[mdl '/out_y'],'VariableName','ysim','SaveFormat','Timeseries','Position',[550 140 620 165]);
add_line(mdl,'v_cmd/1','lag_v/1');   add_line(mdl,'w_cmd/1','lag_w/1');
add_line(mdl,'lag_w/1','int_th/1');
add_line(mdl,'int_th/1','cos/1');    add_line(mdl,'int_th/1','sin/1');
add_line(mdl,'lag_v/1','v_cos/1');   add_line(mdl,'cos/1','v_cos/2');
add_line(mdl,'lag_v/1','v_sin/1');   add_line(mdl,'sin/1','v_sin/2');
add_line(mdl,'v_cos/1','int_x/1');   add_line(mdl,'v_sin/1','int_y/1');
add_line(mdl,'int_x/1','out_x/1');   add_line(mdl,'int_y/1','out_y/1');
set_param(mdl,'StopTime',num2str(t(end)),'Solver','ode45','MaxStep','0.02');
out = sim(mdl);
xs = interp1(out.get('xsim').Time, out.get('xsim').Data, t);
ys = interp1(out.get('ysim').Time, out.get('ysim').Data, t);

dev = hypot(xs - x, ys - y);
fprintf('tau = %.3f s | RMS deviasi lintasan = %.3f m | maks = %.3f m | galat akhir = %.3f m\n', ...
        tau, sqrt(mean(dev.^2)), max(dev), dev(end));
figure; plot(x, y, 'b-', xs, ys, 'r--', 'LineWidth', 1.4); axis equal; grid on;
legend('CoppeliaSim','Simulink'); xlabel('x (m)'); ylabel('y (m)');
title(sprintf('Skenario %d, %s: lintasan (tau=%.2f s)', scen, algo, tau));
saveas(gcf, fullfile(fileparts(f), sprintf('soal2_s%d_simulink_vs_coppelia.png', scen)));

function e = traj_err(tau, t, x, y, th, v, w)                  % simulasi Euler cepat untuk identifikasi
    n = numel(t); X = zeros(n,1); Y = X; TH = X; X(1)=x(1); Y(1)=y(1); TH(1)=th(1); vf = v(1); wf = w(1);
    for k = 1:n-1
        dt = t(k+1)-t(k);  a = dt/(tau+dt);
        vf = vf + a*(v(k)-vf);  wf = wf + a*(w(k)-wf);
        TH(k+1) = TH(k) + wf*dt;  X(k+1) = X(k) + vf*cos(TH(k))*dt;  Y(k+1) = Y(k) + vf*sin(TH(k))*dt;
    end
    e = sqrt(mean((X-x).^2 + (Y-y).^2));
end
