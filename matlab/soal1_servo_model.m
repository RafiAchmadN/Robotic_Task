%% Soal 1 - Model servo sendi di Simulink vs CoppeliaSim
% Input : logs/soal1_trace_last_round.csv  (t, qcmd1..4, qact1..4) dari main.py --cycles
% Alur  : (1) identifikasi servo orde-2 G(s)=wn^2/(s^2+2*z*wn*s+wn^2) per sendi dari data CoppeliaSim
%         (2) bangun model Simulink: From Workspace (trajektori q_ref) -> Transfer Fcn -> To Workspace
%         (3) simulasikan, bandingkan respons dengan CoppeliaSim (RMS, galat maks) dan simpan gambar
% Trajektori q_ref sendiri dihitung oleh perencana Python (trapesium/quintic) dan terekam di kolom qcmd;
% profil yang sama dapat dibangkitkan di MATLAB lewat quintic_profile() di bawah.
% CATATAN: skrip ini ditulis tanpa akses MATLAB di lingkungan pengembang -> jalankan dan koreksi bila ada selisih versi.
clear; clc; close all;
f = fullfile(fileparts(mfilename('fullpath')), '..', 'logs', 'soal1_trace_last_round.csv');
T = readtable(f);
t = T.t - T.t(1);
mdl = 'servo_joint_soal1';
res = struct();
figure('Name','Soal1 servo','Position',[50 50 1100 700]);
for j = 1:4
    qc = T.(sprintf('qcmd%d', j));  qa = T.(sprintf('qact%d', j));
    if max(abs(qc - qc(1))) < 1e-6, continue; end            % sendi tidak bergerak
    % --- (1) identifikasi (wn, zeta) dengan meminimalkan RMS respons simulasi vs data
    cost = @(p) rms_err(p, t, qc, qa);
    p0   = [20, 0.9];
    p    = fminsearch(cost, p0, optimset('Display','off'));
    wn = abs(p(1)); z = abs(p(2));
    % --- (2) model Simulink
    qref_ts = timeseries(qc - qc(1), t);                      % sistem linear: simulasikan simpangan relatif
    build_servo_model(mdl, wn, z, t(end));
    assignin('base','qref_ts',qref_ts); assignin('base','wn',wn); assignin('base','z',z);
    out  = sim(mdl);
    qs   = out.get('qsim');  qsim = qs.Data + qc(1);
    qsim = interp1(qs.Time, qsim, t);
    % --- (3) perbandingan
    res(j).wn = wn; res(j).zeta = z;
    res(j).rms_simulink_vs_coppelia = sqrt(mean((qsim - qa).^2));
    res(j).max_err = max(abs(qsim - qa));
    subplot(2,2,j); plot(t, qc, 'k:', t, qa, 'b-', t, qsim, 'r--'); grid on;
    legend('q_{cmd}','CoppeliaSim','Simulink','Location','best');
    title(sprintf('Sendi %d: wn=%.1f rad/s, \\zeta=%.2f, RMS=%.4f rad', j, wn, z, res(j).rms_simulink_vs_coppelia));
    xlabel('t (s)'); ylabel('q (rad)');
end
saveas(gcf, fullfile(fileparts(f), 'soal1_simulink_vs_coppelia.png'));
disp(struct2table(res(~cellfun(@isempty,{res.wn}))));

%% ---- fungsi lokal
function e = rms_err(p, t, qc, qa)
    wn = abs(p(1)); z = abs(p(2));
    G  = tf(wn^2, [1 2*z*wn wn^2]);                           % Control System Toolbox
    y  = lsim(G, qc - qc(1), t) + qc(1);
    e  = sqrt(mean((y - qa).^2));
end

function build_servo_model(mdl, wn, z, tstop)
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); open_system(mdl);
    add_block('simulink/Sources/From Workspace',   [mdl '/q_ref'], 'VariableName','qref_ts', 'Position',[30 40 110 70]);
    add_block('simulink/Continuous/Transfer Fcn',  [mdl '/Servo'], 'Numerator','[wn^2]', ...
              'Denominator','[1 2*z*wn wn^2]', 'Position',[160 35 280 75]);
    add_block('simulink/Sinks/To Workspace',       [mdl '/q_out'], 'VariableName','qsim', ...
              'SaveFormat','Timeseries', 'Position',[330 40 410 70]);
    add_line(mdl, 'q_ref/1', 'Servo/1');
    add_line(mdl, 'Servo/1', 'q_out/1');
    set_param(mdl, 'StopTime', num2str(tstop), 'Solver','ode45', 'MaxStep','0.01');
end

function s = quintic_profile(tau)                              % sama dengan common/trajectory.py
    tau = min(max(tau,0),1);  s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
end
