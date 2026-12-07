%% Soal 3 - Model logika sortir dan waktu konveyor (padanan Stateflow) vs throughput CoppeliaSim
% Model peristiwa-diskrit dengan state yang sama dengan controller Python:
%   WAIT_BLOCK -> [STOP_BELT] -> PICK -> TRANSIT/RELEASE -> RETURN -> [RESUME] -> WAIT_BLOCK
% Mode 'stop'   : sabuk berhenti selama siklus; blok berikutnya (berjarak 'spacing') tiba spacing/v setelah sabuk jalan.
% Mode 'predict': sabuk jalan terus; blok yang tiba saat robot sibuk lolos (missed) bila melewati garis ujung.
% Parameter waktu (Tc_*) diisi dari rata-rata cycle_time_s pada log CoppeliaSim (kolom 'cycle_time_s').
% Gambar Stateflow: bangun chart dengan 6 state di atas (lihat docs/derivasi_dan_desain.md) dan panggil
% model ini sebagai pembanding numerik. CATATAN: ditulis tanpa MATLAB di lingkungan pengembang.
clear; clc; close all;

spacing = 0.25;          % m, sama dengan config.BLOCK_SPACING
L_st2end = 0.35;         % m, jarak stasiun ke garis ujung (ukur dari scene)
dur = 300;               % s, sesi
Tc_stop = 6.0;           % s, rata-rata siklus mode stop (isi dari log)
Tc_pred = 5.0;           % s, rata-rata siklus mode predict (isi dari log)
speeds = [0.03 0.05 0.08 0.12 0.16];

thr_stop = zeros(size(speeds)); thr_pred = thr_stop; miss_pred = thr_stop;
for i = 1:numel(speeds)
    v = speeds(i);
    thr_stop(i) = sim_stop(v, spacing, Tc_stop, dur);
    [thr_pred(i), miss_pred(i)] = sim_predict(v, spacing, Tc_pred, dur, L_st2end);
end
T = table(speeds', thr_stop', thr_pred', 100*miss_pred', ...
          'VariableNames', {'v_mps','thr_stop_per_min','thr_predict_per_min','missed_pct_predict'});
disp(T);
figure; plot(speeds, thr_stop, 'o-', speeds, thr_pred, 's-'); grid on;
xlabel('kecepatan sabuk (m/s)'); ylabel('throughput model (balok/menit)'); legend('stop','predict');

% Bandingkan dengan CoppeliaSim: baca logs/soal3_sweep_*.csv (baris kind=='session') dan tumpuk di grafik yang sama
d = dir(fullfile(fileparts(mfilename('fullpath')), '..', 'logs', 'soal3_sweep_*.csv'));
if ~isempty(d)
    S = readtable(fullfile(d(end).folder, d(end).name));
    S = S(strcmp(S.kind, 'session'), :);
    hold on;
    for m = ["stop", "predict"]
        r = S(strcmp(S.p_mode, m), :);
        plot(r.belt_speed, r.throughput_per_min, 'k--x');
    end
    legend('model stop','model predict','CoppeliaSim stop','CoppeliaSim predict');
end

function thr = sim_stop(v, sp, Tc, dur)
    t = 0; n = 0;
    while true
        t = t + sp / v + Tc;                 % sabuk jalan sampai blok tiba, lalu siklus (sabuk berhenti)
        if t > dur, break; end
        n = n + 1;
    end
    thr = n / (dur/60);
end

function [thr, miss] = sim_predict(v, sp, Tc, dur, Lend)
    arrive = (sp/v):(sp/v):dur;              % waktu tiba blok di stasiun
    busy_until = 0; n = 0; m = 0;
    for ta = arrive
        if ta >= busy_until
            n = n + 1; busy_until = ta + Tc;
        else
            m = m + 1;                        % robot sibuk saat blok lewat -> lolos ke ujung (Lend/v kemudian)
        end
    end
    thr = n / (dur/60); miss = m / max(n + m, 1);
end
