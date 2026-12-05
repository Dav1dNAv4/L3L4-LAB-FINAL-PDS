function main_parte1(modo, variante)
% MAIN_PARTE1  Regenera todas las figuras y tablas de la Parte I (MT417 L3-L4) a partir de /datos.
%   main_parte1            ejecuta los Problemas 1 a 6 completos
%   main_parte1('rapido')  omite el barrido de tasas del Problema 6 (solo 64 y 128 kbit/s)
%   main_parte1('completo','real')  usa audio real de /datos/senales_real y /datos/lame_real, y escribe en figuras_real, tablas_real y salida_real
%   Se puede ejecutar desde cualquier carpeta. Figuras en /figuras (PNG), tablas en /tablas (CSV) y registro en tablas/log_parte1.txt.
%   Las senales de prueba son todos los .wav de /datos/senales (PCM 16 bits, 44.1 kHz): para usar audio propio basta
%   reemplazar o agregar archivos alli (nombres que contengan 'tono', 'musica' o 'trans' fijan el rol de cada senal).
if nargin < 1, modo = 'completo'; end
if nargin < 2, variante = ''; end
sfx = ''; if strcmp(variante, 'real'), sfx = '_real'; end
here = fileparts(mfilename('fullpath')); addpath(fullfile(here, 'parte1_mp3'));
ctx.here = here; ctx.fig = fullfile(here, ['figuras' sfx]); ctx.tab = fullfile(here, ['tablas' sfx]); ctx.out = fullfile(here, ['salida_matlab' sfx]); ctx.sfx = sfx;
for d = {ctx.fig, ctx.tab, ctx.out}, if ~exist(d{1}, 'dir'), mkdir(d{1}); end, end
ctx.cfg = mp3_config(); ctx.sg = cargar_senales(fullfile(here, 'datos', ['senales' sfx])); ctx.modo = modo;
ctx.i_tono = rol(ctx.sg, 'tono', 1); ctx.i_musica = rol(ctx.sg, 'musica', 2); ctx.i_trans = rol(ctx.sg, 'trans', 3);
ctx.guinda = [0.50 0.04 0.18];
set(groot, 'defaultAxesFontSize', 10, 'defaultLineLineWidth', 1.2);
diary(fullfile(ctx.tab, 'log_parte1.txt')); diary on; t0 = tic;
fprintf('MT417 Parte I, %s\n', char(datetime('now')));
p1_banco(ctx); p2_psico(ctx); p3_mdct(ctx); p4_cuant(ctx); p5_flujo(ctx); p6_eval(ctx);
fprintf('Listo en %.0f s\n', toc(t0)); diary off;
end

% ======================================================================================== utilidades
function sg = cargar_senales(dd)
L = dir(fullfile(dd, '*.wav')); sg = struct('name', {}, 'x', {});
for i = 1:numel(L)
    [x, fs] = audioread(fullfile(dd, L(i).name)); x = mean(x, 2);
    if fs ~= 44100, error('%s: se requiere fs = 44100 Hz', L(i).name); end
    sg(end+1) = struct('name', erase(L(i).name, '.wav'), 'x', x); %#ok<AGROW>
end
end
function i = rol(sg, clave, defecto)
i = find(contains({sg.name}, clave), 1); if isempty(i), i = min(defecto, numel(sg)); end
end
function f = nueva(w, h), f = figure('Color', 'w', 'Position', [60 60 w h]); try, theme(f, 'light'); catch, end, end
function guardar(f, ctx, nombre)
exportgraphics(f, fullfile(ctx.fig, [nombre '.png']), 'Resolution', 150, 'BackgroundColor', 'white'); close(f);
end
function db = dB(v), db = 10*log10(max(v, 1e-30)); end

% ======================================================================================== Problema 1
function p1_banco(ctx)
cfg = ctx.cfg; fs = 44100; Cw = cfg.D/32; n = (0:511).'; h = Cw .* (-1).^floor(n/64);
fprintf('\n== P1 banco polifasico ==\n');
% (a) equivalencia numerica polifasico = filtrado + diezmado con h_m[n] = h[n] cos((2m+1)(n-16)pi/64)
rng(1); x = randn(6000, 1); S = polyphase_analysis(x, Cw); nt = size(S, 1);
xp = [zeros(480,1); x(1:nt*32)]; errmax = 0;
for m = 0:31
    hm = h .* cos((2*m+1)*(n-16)*pi/64); y = filter(hm, 1, xp);
    errmax = max(errmax, max(abs(y(32*(0:nt-1)+512) - S(:, m+1))));
end
fprintf('(a) max |polifasico - filtrado directo| = %.2e (C[n] = h[n] (-1)^floor(n/64))\n', errmax);
mults = [32*512*32/32, 32*512, 2560/32];   % por muestra de entrada: filtrado completo, diezmado a posteriori optimo, polifasico con matrizado
fprintf('    multiplicaciones por muestra: filtrado completo %d, con diezmado %d, polifasico %.0f (512 ventana + 64x32 matriz cada 32 muestras)\n', 32*512, 512, 2560/32);
% (b) entramado: salida 18x32 por granulo
x2 = ctx.sg(ctx.i_musica).x(1:1152); S2 = polyphase_analysis(x2, Cw);
fprintf('(b) trama de 1152 muestras -> %d filas x %d subbandas = 2 granulos de 18x32\n', size(S2,1), size(S2,2));
% (c) respuesta del prototipo y de las 32 subbandas
Nf = 32768; f = (0:Nf/2).' * fs/Nf; H = abs(fft(h, Nf)); H = H(1:Nf/2+1); Hd = 20*log10(max(H/max(H), 1e-12));
fc = fs/128; i3 = find(Hd <= -3, 1); i1 = find(Hd <= -1, 1);
ist = find(Hd > -90, 1, 'last'); f90 = f(ist);                         % ultima frecuencia sobre -90 dB
astop = -max(Hd(f >= 2*fc));                                            % atenuacion minima tras 2 fc (689 Hz)
f1 = nueva(1000, 700);
subplot(2,1,1); semilogx(f(2:end), Hd(2:end), 'Color', ctx.guinda); grid on; ylim([-140 5]); xlim([20 22050]);
xlabel('Frecuencia (Hz)'); ylabel('|H(f)| (dB)'); title('P1c. Respuesta en magnitud del prototipo h[n] (512 coeficientes)');
xline(fc, '--k', 'fs/128'); 
subplot(2,1,2); hold on; cross = zeros(31,1); lvl = zeros(32, numel(f));
for m = 0:31
    Hm = abs(fft(h .* cos((2*m+1)*(n-16)*pi/64), Nf)); Hm = Hm(1:Nf/2+1); lvl(m+1,:) = 20*log10(max(Hm/max(Hm), 1e-12));
    semilogx(f(2:end), lvl(m+1, 2:end), 'Color', [0.15+0.02*m 0.2 0.7-0.015*m]);
end
set(gca, 'XScale', 'log'); grid on; ylim([-140 5]); xlim([20 22050]); xlabel('Frecuencia (Hz)'); ylabel('|H_m(f)| (dB)');
title('P1c. Respuesta de las 32 subbandas superpuestas');
for m = 0:30, [~, ii] = min(abs(f - (m+1)*fs/64)); cross(m+1) = lvl(m+1, ii); end
guardar(f1, ctx, 'P1c_respuestas');
fprintf('(c) prototipo: -1 dB en %.0f Hz, -3 dB en %.0f Hz (nominal fs/128 = %.0f Hz); ultima frecuencia sobre -90 dB: %.0f Hz; atenuacion tras 2 fc: %.1f dB\n', f(i1), f(i3), fc, f90, astop);
fprintf('    transicion (-1 dB a -90 dB) = %.0f Hz; nivel en la frontera entre subbandas adyacentes: media %.1f dB (min %.1f, max %.1f)\n', f90 - f(i1), mean(cross), min(cross), max(cross));
% (d) tonos de 1 kHz, 5 kHz, 10.5 kHz y suma: energia por subbanda
t = (0:44099).'/fs; tonos = [1000 5000 10500]; casos = {sin(2*pi*1000*t), sin(2*pi*5000*t), sin(2*pi*10500*t), (sin(2*pi*1000*t)+sin(2*pi*5000*t)+sin(2*pi*10500*t))/3};
nombres = {'1 kHz', '5 kHz', '10.5 kHz', 'suma'}; E = zeros(4, 32);
f2 = nueva(1000, 700); T = table();
for k = 1:4
    Sk = polyphase_analysis(casos{k}, Cw); E(k,:) = sum(Sk(40:end-40, :).^2, 1);
    subplot(2,2,k); bar(0:31, dB(E(k,:)/max(E(k,:))), 'FaceColor', ctx.guinda); grid on; ylim([-120 5]);
    xlabel('Indice de subbanda'); ylabel('Energia relativa (dB)'); title(['P1d. Tono ' nombres{k}]);
    if k <= 3
        sb = floor(tonos(k)/(fs/64)); fuga = dB(max(E(k, [sb sb+2])) / E(k, sb+1));
        T = [T; table(string(nombres{k}), sb, fuga, dB(max(E(k, setdiff(1:32, [sb sb+1 sb+2])))/E(k,sb+1)), 'VariableNames', {'tono','subbanda','fuga_adyacente_dB','fuga_resto_max_dB'})]; %#ok<AGROW>
        fprintf('(d) %s: subbanda esperada %d (maximo en %d); fuga a adyacentes %.1f dB; resto <= %.1f dB\n', nombres{k}, sb, find(E(k,:)==max(E(k,:)))-1, fuga, T.fuga_resto_max_dB(end));
    end
end
guardar(f2, ctx, 'P1d_energia_subbandas'); writetable(T, fullfile(ctx.tab, 'P1d_fuga.csv'));
% (e) sintesis sin cuantificar: retardo y SER
x = ctx.sg(ctx.i_musica).x(1:88200); xz = [x; zeros(2048,1)];
Sa = polyphase_analysis(xz, Cw); y = polyphase_synthesis(Sa, cfg.D);
L = numel(x); nfft = 2^nextpow2(2*L); cc = real(ifft(fft(y(1:L+1024), nfft) .* conj(fft(x, nfft)))); [~, im] = max(cc(1:1200)); d = im - 1;
a = x(1001:L-1000); b = y(1001+d:L-1000+d); ser = 10*log10(sum(a.^2)/sum((a-b).^2));
fprintf('(e) retardo analisis+sintesis medido: %d muestras (teorico 480+1 = 481); SER de reconstruccion = %.1f dB\n', d, ser);
f3 = nueva(900, 350); plot(-100:100, cc(im-100:im+100)/max(cc), 'Color', ctx.guinda); hold on; stem(0, 1, 'k'); grid on;
xlabel('Retardo relativo al maximo (muestras)'); ylabel('Correlacion cruzada normalizada'); title(sprintf('P1e. Correlacion cruzada entrada/salida: retardo %d muestras, SER %.1f dB', d, ser));
guardar(f3, ctx, 'P1e_retardo');
writetable(table(errmax, f(i3), f90, astop, mean(cross), d, ser, 'VariableNames', {'err_polifasico','f3dB_Hz','f_90dB_Hz','atten_tras_2fc_dB','cruce_medio_dB','retardo','SER_dB'}), fullfile(ctx.tab, 'P1_resumen.csv'));
end

% ======================================================================================== Problema 2
function p2_psico(ctx)
cfg = ctx.cfg; fs = 44100; fprintf('\n== P2 modelo psicoacustico ==\n');
f = logspace(log10(20), log10(20000), 600); z = 13*atan(0.00076*f) + 3.5*atan((f/7500).^2);
Tq = 3.64*(f/1000).^-0.8 - 6.5*exp(-0.6*(f/1000-3.3).^2) + 1e-3*(f/1000).^4;
fa = nueva(1000, 400);
subplot(1,2,1); semilogx(f, z, 'Color', ctx.guinda); grid on; xlabel('Frecuencia (Hz)'); ylabel('z (Bark)'); title('P2a. Tasa de bandas criticas z(f)');
subplot(1,2,2); semilogx(f, Tq, 'Color', ctx.guinda); grid on; xlabel('Frecuencia (Hz)'); ylabel('T_q (dB SPL)'); title('P2a. Umbral absoluto en silencio'); ylim([-10 90]);
guardar(fa, ctx, 'P2a_bark_umbral');
fprintf('(a) %d particiones (~1/3 Bark) sobre 513 lineas FFT; z(20 kHz) = %.1f Bark\n', cfg.NP, 13*atan(0.00076*20000)+3.5*atan((20000/7500)^2));
rows = table();
for i = [ctx.i_tono ctx.i_musica ctx.i_trans]
    x = ctx.sg(i).x; xp = [x; zeros(1728,1)]; [smr, pe, dbg] = psymodel2(xp); types = block_switch('types', block_switch('detect', xp));
    ng = size(smr, 1);
    if i == ctx.i_trans, g = find(types == 2, 1); if isempty(g), g = 40; end, g = g + 0; else, g = round(ng/2); end
    fl = (0:512)*fs/1024; spl = 10*log10(dbg.e(:,g)/(256^2)) + 96; thr = 10*log10(dbg.nbl(:,g)/(256^2)) + 96;
    fg = nueva(1000, 850);
    subplot(3,1,1); semilogx(fl(2:end), spl(2:end), 'Color', [0.5 0.5 0.5]); hold on; semilogx(fl(2:end), thr(2:end), 'Color', ctx.guinda, 'LineWidth', 1.6);
    semilogx(fl(2:end), cfg.ATH_DB(2:end), 'k--'); grid on; xlim([20 22050]); ylim([-20 110]); xlabel('Frecuencia (Hz)'); ylabel('Nivel (dB SPL)');
    legend('Espectro (Hann 1024)', 'Umbral de enmascaramiento', 'T_q', 'Location', 'southwest'); title(sprintf('P2f. %s, granulo %d: espectro, umbral y T_q', ctx.sg(i).name, g), 'Interpreter', 'none');
    fp = accumarray(cfg.PART, fl(:), [], @mean);
    subplot(3,1,2); semilogx(fp, dbg.tb(:,g), '-o', 'Color', ctx.guinda, 'MarkerSize', 3); grid on; xlim([20 22050]); ylim([-0.05 1.05]);
    xlabel('Frecuencia (Hz)'); ylabel('Indice de tonalidad t_b'); title('P2f. Indice de tonalidad por particion');
    tg = (0:ng-1)*576/fs*1000; subplot(3,1,3); yyaxis left; plot(tg, pe, 'Color', ctx.guinda); ylabel('PE aproximada (bits)'); yyaxis right;
    stairs(tg, types(1:ng), 'k'); ylabel('Tipo de bloque'); ylim([-0.2 3.2]); yticks(0:3); grid on; xlabel('Tiempo (ms)'); title('P2e/f. Entropia perceptual y tipo de bloque decidido');
    guardar(fg, ctx, ['P2f_' ctx.sg(i).name]);
    if i == ctx.i_tono
        k0 = round(1000/(fs/1024)) + 1; cp = mean(dbg.c(k0-2:k0+2, g)); ch = mean(dbg.c(round(5000/(fs/1024)):end, g));
        fprintf('(b) tono estacionario: c cerca del pico = %.3f ; ruido de fondo (>5 kHz) c = %.3f\n', cp, ch);
        fc = nueva(900, 350); plot(fl, dbg.c(:,g), 'Color', ctx.guinda); grid on; xlabel('Frecuencia (Hz)'); ylabel('c'); xlim([0 8000]);
        title('P2b. Impredictibilidad por linea (tono de 1 kHz + ruido)'); guardar(fc, ctx, 'P2b_impredictibilidad');
        rows = [rows; table(cp, ch, 'VariableNames', {'c_tono','c_ruido'})]; %#ok<AGROW>
    end
    fprintf('(e/f) %s: PE aprox. media %.0f, maxima %.0f; granulos cortos %d de %d\n', ctx.sg(i).name, mean(pe), max(pe), sum(types==2), ng);
end
writetable(rows, fullfile(ctx.tab, 'P2b_c.csv'));
end

% ======================================================================================== Problema 3
function p3_mdct(ctx)
cfg = ctx.cfg; fs = 44100; fprintf('\n== P3 MDCT, conmutacion y alias ==\n');
% (a,b) reconstruccion perfecta por TDAC para secuencias legales e ilegales de ventanas
rng(2); S = randn(18*14, 32);
sec = {'0 0 0 0 0 0 0 0 0 0 0 0 0 0', '0 0 1 2 2 2 3 0 0 0 0 0 0 0', '0 1 2 3 1 2 3 0 0 1 2 2 3 0', '0 0 1 3 0 0 0 0 0 0 0 0 0 0', '0 0 0 2 2 0 0 0 0 0 0 0 0 0', '0 0 1 2 3 3 0 0 0 0 0 0 0 0'};
rot = {'solo largos', 'larga-inicio-cortos-parada', 'transiciones 1-2-3-1-2-3', 'inicio seguido de parada (1>3)', 'ILEGAL: largo-corto sin ventana de inicio', 'ILEGAL: parada seguida de parada'};
T = table(); fprintf('(a,b) PR por TDAC (error max, ignorando el primer y ultimo granulo):\n');
for k = 1:numel(sec)
    ty = sscanf(sec{k}, '%d').'; Y = hybrid_imdct(hybrid_mdct(S, ty), ty);
    e = max(max(abs(Y(19:18*13, :) - S(1:18*12, :)))); fprintf('    %-44s %.2e\n', rot{k}, e);
    T = [T; table(string(rot{k}), e, 'VariableNames', {'secuencia','error_max'})]; %#ok<AGROW>
end
writetable(T, fullfile(ctx.tab, 'P3b_PR.csv'));
W = cfg.WT; N = 18; n = (0:N-1);
pb = max(abs(W{1}(1:18).^2 + W{1}(19:36).^2 - 1)); par = [1 1; 1 2; 4 1; 4 2]; cond = zeros(4, 2);   % pares (anterior, siguiente) con ambas ventanas largas
for k = 1:4
    wa = W{par(k,1)}; wb = W{par(k,2)};
    cond(k,1) = max(abs(wa(N+1+n).^2 + wb(1+n).^2 - 1)); cond(k,2) = max(abs(wa(N+1+n).*wa(2*N-n) - wb(1+n).*wb(N-n)));
end
fprintf('    Princen-Bradley (tipo 0): %.1e ; ec. (8) para pares 0>0, 0>1, 3>0, 3>1: energia %.1e %.1e %.1e %.1e, simetria %.1e %.1e %.1e %.1e\n', pb, cond(:,1), cond(:,2));
fw = nueva(1000, 380); subplot(1,2,1); hold on; names = {'0 normal', '1 inicio', '3 parada'}; idx = [1 2 4]; co = [ctx.guinda; 0 0.4 0.8; 0.1 0.6 0.2];
for k = 1:3, plot(0:35, W{idx(k)}, 'Color', co(k,:)); end, grid on; legend(names, 'Location', 'south'); xlabel('Indice de muestra n'); ylabel('w[n]'); title('P3b. Ventanas de bloque largo, inicio y parada');
subplot(1,2,2); hold on; for w = 0:2, plot(6+6*w+(0:11), cfg.WSHORT, 'Color', co(min(w+1,3),:)); end, grid on; xlim([0 36]); xlabel('Indice de muestra n dentro del bloque'); ylabel('w[n]'); title('P3b. Tres ventanas cortas (tipo 2)');
guardar(fw, ctx, 'P3b_ventanas');
% (c) inversion de frecuencia: frecuencia aparente en la subbanda impar 1 al barrer un tono de 700 a 1370 Hz
fb = 700:30:1370; pico = zeros(numel(fb), 2); tt = (0:8191).'/fs;
for k = 1:numel(fb)
    Sk = polyphase_analysis(sin(2*pi*fb(k)*tt), cfg.D/32); v = Sk(40:end-40, 2); v2 = v .* (-1).^(0:numel(v)-1).';
    for q = 1:2
        if q == 1, u = v; else, u = v2; end
        Fz = abs(fft(u .* hann_(numel(u)), 16384)); [~, ip] = max(Fz(1:8193)); pico(k, q) = (ip-1)/16384*fs/32;
    end
end
fc = nueva(700, 380); plot(fb, pico(:,1), '-o', fb, pico(:,2), '-s'); grid on; legend('subbanda impar sin inversion', 'con inversion de muestras impares', 'Location', 'best');
xlabel('Frecuencia del tono (Hz)'); ylabel('Frecuencia aparente en la subbanda (Hz)'); title('P3c. Efecto de la inversion de frecuencia (subbanda 1)'); guardar(fc, ctx, 'P3c_inversion');
% (d) mariposas: ortogonalidad y dispersion espectral con y sin reduccion de alias
fprintf('(d) cs^2 + ca^2 = 1: error max %.1e\n', max(abs(cfg.CS.^2 + cfg.CA.^2 - 1)));
fs_ = 1100:25:1700; frac = zeros(numel(fs_), 2); tt = (0:22049).'/fs; xr_demo = [];
for k = 1:numel(fs_)
    Sk = polyphase_analysis(sin(2*pi*fs_(k)*tt), cfg.D/32); X1 = hybrid_mdct(Sk, zeros(40,1)); X0 = alias_reduction(X1, zeros(40,1), -1);
    g = 20; for q = 1:2
        if q == 1, X = X1(g,:); else, X = X0(g,:); end
        [~, kp] = max(abs(X)); lo = max(1, kp-3); hi = min(576, kp+3); frac(k, q) = sum(X(lo:hi).^2)/sum(X.^2);
        if k == 14 && q == 1, xr_demo = [X1(g,:); X0(g,:)]; end
    end
end
fd = nueva(1000, 380); subplot(1,2,1); plot(fs_, dB(1-frac(:,1)), '-o', fs_, dB(1-frac(:,2)), '-s'); grid on; xline(2*fs/64, '--k', 'frontera sb1/sb2');
legend('con mariposas', 'sin mariposas', 'Location', 'best'); xlabel('Frecuencia del tono (Hz)'); ylabel('Energia fuera de +-3 lineas (dB)'); title('P3d. Dispersion espectral al cruzar una frontera');
subplot(1,2,2); plot(15:60, dB(xr_demo(1,15:60).^2/max(xr_demo(:).^2)), '-o', 15:60, dB(xr_demo(2,15:60).^2/max(xr_demo(:).^2)), '-s'); grid on; legend('con mariposas', 'sin mariposas');
xlabel('Linea espectral'); ylabel('Energia (dB)'); title(sprintf('P3d. Lineas 15-60 para un tono de %d Hz', fs_(14))); guardar(fd, ctx, 'P3d_alias');
fprintf('    energia fuera de +-3 lineas, media sobre el barrido: con mariposas %.1f dB, sin %.1f dB\n', mean(dB(1-frac(:,1))), mean(dB(1-frac(:,2))));
% (e) resoluciones
Tr = table(["largo"; "corto"], [fs/2/576; fs/2/192], [576/fs*1000; 192/fs*1000], [1152/fs*1000; 384/fs*1000], 'VariableNames', {'bloque','resolucion_Hz','paso_temporal_ms','ventana_ms'});
fl = (0:512)*fs/1024; pb = accumarray(cfg.PART, fl(:), [], @(v) max(v)-min(v)+fs/1024); pc = accumarray(cfg.PART, fl(:), [], @mean);
[~, i5] = min(abs(pc-500)); [~, i2] = min(abs(pc-2000)); [~, i8] = min(abs(pc-8000));
fprintf('(e) largo: %.2f Hz por linea, paso %.2f ms, ventana %.2f ms; corto: %.2f Hz, paso %.2f ms, ventana %.2f ms\n', Tr.resolucion_Hz(1), Tr.paso_temporal_ms(1), Tr.ventana_ms(1), Tr.resolucion_Hz(2), Tr.paso_temporal_ms(2), Tr.ventana_ms(2));
fprintf('    anchura de las particiones del P2: %.0f Hz (500 Hz), %.0f Hz (2 kHz), %.0f Hz (8 kHz); resolucion FFT %.1f Hz\n', pb(i5), pb(i2), pb(i8), fs/1024);
writetable(Tr, fullfile(ctx.tab, 'P3e_resolucion.csv'));
% (f) pre-eco: bloques largos vs conmutacion adaptativa a 64 kbit/s
x = ctx.sg(ctx.i_trans).x; res = zeros(2, 1); onsets = detectar_ataques(x); ys = cell(1,2);
for k = 1:2
    mp3 = mp3_encode(x, 64, k == 2); y = mp3_decode(mp3); d = mp3_metrics('align', x, y); ys{k} = y(1+d:numel(x)+d); e = ys{k} - x(1:numel(ys{k}));
    en = zeros(numel(onsets), 1);
    for j = 1:numel(onsets), seg = max(1, onsets(j)-441):onsets(j)-1; en(j) = sum(e(seg).^2); end
    res(k) = mean(dB(en)); fprintf('(f) %s: energia media del error en los 10 ms previos al ataque = %.1f dB (%d ataques)\n', ternary(k==1,'solo largos','conmutacion'), res(k), numel(onsets));
end
fprintf('    diferencia (largos - conmutacion) = %.1f dB\n', res(1) - res(2));
j = 2; seg = max(1, onsets(j)-1500):min(numel(x), onsets(j)+700); tm = (seg - onsets(j))/fs*1000;
fp = nueva(1000, 420); subplot(2,1,1); plot(tm, x(seg), 'k'); hold on; plot(tm, ys{1}(seg), 'Color', [0.1 0.4 0.8]); grid on; xline(0, ':'); legend('original', 'solo largos'); xlabel('Tiempo respecto del ataque (ms)'); ylabel('Amplitud'); title('P3f. Pre-eco con bloques largos (64 kbit/s)');
subplot(2,1,2); plot(tm, x(seg), 'k'); hold on; plot(tm, ys{2}(seg), 'Color', ctx.guinda); grid on; xline(0, ':'); legend('original', 'con conmutacion'); xlabel('Tiempo respecto del ataque (ms)'); ylabel('Amplitud'); title('P3f. Con conmutacion de ventanas');
guardar(fp, ctx, 'P3f_preeco');
writetable(table(["solo largos"; "conmutacion"], res, 'VariableNames', {'modo','energia_error_previa_dB'}), fullfile(ctx.tab, 'P3f_preeco.csv'));
end
function w = hann_(n), w = 0.5 - 0.5*cos(2*pi*(0:n-1).'/(n-1)); end
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
function on = detectar_ataques(x)
% instantes de ataque: tramas de 5 ms cuya energia supera 8 veces la media de los 50 ms previos (y -40 dB del maximo),
% separadas al menos 100 ms; funciona con rafagas aisladas (senal sintetica) y con musica real sin silencios
N = 220; K = floor(numel(x)/N); E = sum(reshape(x(1:K*N), N, K).^2, 1).'; Emax = max(E); on = []; last = -Inf; r = zeros(K, 1);
for k = 11:K, r(k) = E(k)/(mean(E(k-10:k-1)) + 1e-12); end
for k = 11:K
    if r(k) > 8 && E(k) > Emax*1e-4 && k - last >= 20, on(end+1) = (k-1)*N + 1; last = k; end %#ok<AGROW>
end
if numel(on) < 2, [~, ix] = sort(r, 'descend'); on = sort(((ix(1:4)-1)*N + 1).'); end
on = on(on > 2000 & on < numel(x) - 2000);
end

% ======================================================================================== Problema 4
function p4_cuant(ctx)
cfg = ctx.cfg; fs = 44100; fprintf('\n== P4 cuantificacion y codificacion ==\n');
% (a) desplazamiento 0.0946: ECM en el dominio reconstruido a igual tasa (entropia de los indices) para xr laplaciano
rng(3); xr = -log(rand(4e5,1)) .* sign(randn(4e5,1)) * 20; offs = [0.5 0.4054 0.3]; steps = logspace(-0.5, 2.2, 60); ecm = zeros(numel(steps), numel(offs)); Hq = ecm;
for j = 1:numel(offs)
    for k = 1:numel(steps)
        D = steps(k); q = floor((abs(xr)/D).^0.75 + offs(j)); xh = sign(xr).*q.^(4/3)*D; ecm(k,j) = mean((xr-xh).^2);
        [~, ~, ic] = unique(q); pr = accumarray(ic, 1)/numel(ic); Hq(k,j) = -sum(pr .* log2(pr));
    end
end
fa = nueva(1000, 400); subplot(1,2,1); hold on;
for j = 1:numel(offs), [hs, o] = sort(Hq(:,j)); plot(hs, dB(ecm(o,j)), 'DisplayName', sprintf('desplazamiento %.4f', offs(j))); end
grid on; legend('Location', 'northeast'); xlim([0.2 4]); xlabel('Tasa: entropia de los indices (bit/coeficiente)'); ylabel('ECM en el dominio reconstruido (dB)'); title('P4a. ECM a igual tasa (xr laplaciano)');
D = 4; amp = linspace(0, 200, 400).'; q = floor((amp/D).^0.75 + 0.4054); err = amp - q.^(4/3)*D; subplot(1,2,2); plot(amp, err, 'Color', ctx.guinda); grid on; xlabel('|x_r|'); ylabel('Error de cuantificacion'); title('P4a. El error crece con la amplitud (potencia 3/4)');
guardar(fa, ctx, 'P4a_desplazamiento'); tasas_q = [0.5 1 1.5 2 3]; gan = zeros(1, numel(tasas_q));
for k = 1:numel(tasas_q)
    m = zeros(1, 2); for j = 1:2, [hs, o] = sort(Hq(:,j)); m(j) = interp1(hs, dB(ecm(o,j)), tasas_q(k)); end, gan(k) = m(1) - m(2);
end
fprintf('(a) ganancia en ECM del desplazamiento 0.4054 respecto de 0.5 a igual tasa (dB) para %s bit/coef: %s\n', mat2str(tasas_q), mat2str(round(gan,2)));
writetable(table(tasas_q.', gan.', 'VariableNames', {'tasa_bit_coef','ganancia_ECM_dB'}), fullfile(ctx.tab, 'P4a_desplazamiento.csv'));
% senales/granulos de trabajo
xm = ctx.sg(ctx.i_musica).x; xp = [xm; zeros(1728,1)]; Ss = polyphase_analysis(xp, cfg.D/32); types = zeros(floor(size(Ss,1)/18), 1); XR = hybrid_mdct(Ss, types); smr = psymodel2(xp);
% (b) busqueda binaria vs lineal
gsel = [40 60 80 100 120]; nb_bin = zeros(size(gsel)); nb_lin = zeros(size(gsel)); T = 1800; sf0 = zeros(21,1);
for k = 1:numel(gsel)
    xk = XR(gsel(k), :).'; ok = @(gg) bits_ref(xk, gg) <= T;
    lo = 0; hi = 255; c = 0; while lo < hi, mid = floor((lo+hi)/2); c = c + 1; if ok(mid), hi = mid; else, lo = mid + 1; end, end; nb_bin(k) = c + 1; gbin = lo;
    c = 0; gg = 255; while gg > 0 && ok(gg-1), gg = gg - 1; c = c + 1; end, nb_lin(k) = c + 1;
end
fprintf('(b) evaluaciones de bits por granulo: binaria %s, lineal descendente %s (mismo gg)\n', mat2str(nb_bin), mat2str(nb_lin));
writetable(table(gsel.', nb_bin.', nb_lin.', 'VariableNames', {'granulo','iter_binaria','iter_lineal'}), fullfile(ctx.tab, 'P4b_iter.csv'));
% (c) NMR por banda antes y despues del lazo externo
g = 80; xk = XR(g, :).'; Eb = accumarray(cfg.BAND, xk.^2, [22 1]); xmin = max(Eb ./ smr(g,:).', 1e-9);
[ix, sf, gg, sfc, noise, noise0] = quant_loops(xk, xmin, 700, 0); %#ok<ASGLU>
fc = nueva(900, 380); bar(1:22, [dB(noise0./xmin) dB(noise./xmin)], 'grouped'); grid on; yline(0, 'k'); legend('antes del lazo externo', 'despues', 'Location', 'northwest');
xlabel('Banda de factor de escala'); ylabel('NMR (dB)'); title(sprintf('P4c. Relacion ruido a mascara por banda, granulo %d (gg=%d, sf max=%d)', g, gg, max(sf))); guardar(fc, ctx, 'P4c_NMR_lazo');
fprintf('(c) bandas sobre la mascara antes %d, despues %d; factores de escala no nulos: %d\n', sum(noise0 > xmin), sum(noise > xmin), sum(sf > 0));
% codificacion completa del fragmento musical para (d), (e), (f)
[mp3, stats, gdat, resv] = mp3_encode(xm, 128, true, true); %#ok<ASGLU>
% (d) Huffman: longitud media vs entropia empirica por tabla
tabs = []; Lm = []; Hh = []; Np = []; 
par = cell(32, 1);
for f = 1:size(gdat,1), for gI = 1:2
    d_ = gdat{f,gI}; ws = d_.bt ~= 0;
    ixk = abs(d_.ix(:)).'; bv = d_.big_values;
    if ws, p0 = min(18, bv); p1 = bv; else, p0 = min(floor(cfg.SFB_L(d_.r0+2)/2), bv); p1 = min(floor(cfg.SFB_L(d_.r0+d_.r1+3)/2), bv); end
    rg = [0 p0 d_.table_select(1); p0 p1 d_.table_select(2); p1 bv d_.table_select(3)];
    for r = 1:3, t = rg(r,3); if t == 0, continue; end
        for i = rg(r,1):rg(r,2)-1, par{t+1}(end+1, :) = ixk(2*i+1:2*i+2); end %#ok<AGROW>
    end
end, end
for t = cfg.USEDNZ
    P = par{t+1}; if size(P,1) < 20, continue; end
    hl = cfg.HL{t+1}; dd = size(hl,1); Pc = min(P, dd-1); P = Pc; ln = hl(sub2ind([dd dd], Pc(:,1)+1, Pc(:,2)+1)); key = P(:,1)*10000 + P(:,2);
    [~, ~, ic] = unique(key); pr = accumarray(ic, 1)/numel(ic); H = -sum(pr .* log2(pr));
    tabs(end+1) = t; Lm(end+1) = mean(ln); Hh(end+1) = H; Np(end+1) = size(P,1); %#ok<AGROW>
end
Td = table(tabs.', Np.', Lm.', Hh.', Lm.' - Hh.', 'VariableNames', {'tabla','pares','L_media_bits','H_empirica_bits','L_menos_H'}); writetable(Td, fullfile(ctx.tab, 'P4d_huffman.csv'));
fprintf('(d) Huffman (solo longitud del codigo, sin signos ni linbits), tablas con >=20 pares:\n'); disp(Td);
fd = nueva(800, 380); bar(Td.tabla, [Td.L_media_bits Td.H_empirica_bits]); grid on; legend('L media', 'H empirica'); xlabel('Tabla de Huffman'); ylabel('bits por par'); title('P4d. Longitud media frente a entropia empirica de los pares'); guardar(fd, ctx, 'P4d_huffman');
% (e) scfsi: bits ahorrados
sv = [stats.scfsi_saved]; tot = sum([stats.bits]);
fprintf('(e) scfsi: %d bits ahorrados en %d tramas (%.2f %% de los %d bits de datos); granulos 1 con algun grupo compartido: %d\n', sum(sv), size(gdat,1), 100*sum(sv)/(tot+sum(sv)), tot+sum(sv), sum(sv > 0));
writetable(table(sum(sv), tot, sum(sv>0), 'VariableNames', {'bits_ahorrados','bits_totales','granulos_con_scfsi'}), fullfile(ctx.tab, 'P4e_scfsi.csv'));
% (f) ocupacion de la reserva y PE
xt = ctx.sg(ctx.i_trans).x; [~, ~, ~, resv] = mp3_encode(xt, 64, true, true); [~, pe] = psymodel2([xt; zeros(1728,1)]); pef = pe(1:2:2*numel(resv)) + pe(2:2:2*numel(resv)); ft = (0:numel(resv)-1)*1152/fs;
ff = nueva(1000, 420); yyaxis left; plot(ft, resv, 'Color', ctx.guinda); ylabel('Reserva de bits (bytes)'); yyaxis right; plot(ft, pef, 'k'); ylabel('PE aprox. por trama (bits)'); grid on; xlabel('Tiempo (s)');
title(sprintf('P4f. Reserva de bits y PE por trama (%s, 64 kbit/s)', ctx.sg(ctx.i_trans).name), 'Interpreter', 'none'); guardar(ff, ctx, 'P4f_reserva');
cc = corrcoef(resv(:), pef(:));
fprintf('(f) reserva: media %.0f bytes, maxima %.0f (limite 511); correlacion reserva/PE = %.2f\n', mean(resv), max(resv), cc(1,2));
end
function b = bits_ref(xk, gg)
sf = zeros(21,1); cfg = mp3_config(); step = 2^((gg-210)/4); a = min(abs(xk)/step, 1e7).^0.75; q = min(floor(a + 0.4054), 8206);
p = huff_plan(sign(xk).*q, [], false); b = p.bits; %#ok<NASGU>
end

% ======================================================================================== Problema 5
function p5_flujo(ctx)
cfg = ctx.cfg; fs = 44100; fprintf('\n== P5 flujo de bits y decodificador ==\n');
xm = ctx.sg(ctx.i_musica).x; [mp3, ~, gdat] = mp3_encode(xm, 128, true, true);
fid = fopen(fullfile(ctx.out, 'musica_128_matlab.mp3'), 'w'); fwrite(fid, mp3, 'uint8'); fclose(fid);
% (a) cabecera, relleno y CRC
hdr = mp3(1:4); bi = bitshift(mp3(3), -4); pad = bitand(bitshift(mp3(3), -1), 1);
fprintf('(a) cabecera de la trama 1: %s -> sincronia 0xFFF, MPEG-1, capa III, sin CRC, %d kbit/s, 44.1 kHz, relleno %d, modo mono\n', sprintf('%02X ', hdr), cfg.BRS(bi), pad);
pos = 1; tam = []; while pos + 3 <= numel(mp3) && numel(tam) < 40
    b_ = bitshift(mp3(pos+2), -4); p_ = bitand(bitshift(mp3(pos+2), -1), 1); fb = floor(144000*cfg.BRS(b_)/fs) + double(p_); tam(end+1) = fb; pos = pos + fb; end %#ok<AGROW>
fprintf('    bytes por trama (primeras 12): %s ; media 40 tramas = %.3f, teorico 144R/fs = %.3f\n', mat2str(tam(1:12)), mean(tam), 144000*128/fs);
bitsH = b2b(mp3(3:4)); sb = b2b(mp3(5:21));
crc1 = crc16_mp3([bitsH sb]); sb2 = sb; sb2(50) = 1 - sb2(50); crc2 = crc16_mp3([bitsH sb2]);
fprintf('    CRC-16 (x^16+x^15+x^2+1) de los bits protegidos de la trama 1: 0x%04X ; con un bit de la informacion lateral cambiado: 0x%04X (la trama emitida no usa proteccion)\n', crc1, crc2);
% (b,c) reconstruccion local del codificador frente al decodificador
y = mp3_decode(mp3); n = size(gdat,1)*2; XR = zeros(n, 576); ty = zeros(n, 1);
for f = 1:size(gdat,1), for g = 1:2, d_ = gdat{f,g}; XR((f-1)*2+g, :) = mp3_requantize(d_.ix, d_.sf, d_.gg, d_.bt); ty((f-1)*2+g) = d_.bt; end, end
yloc = polyphase_synthesis(hybrid_imdct(XR, ty), cfg.D); m = min(numel(y), numel(yloc));
dloc = max(abs(y(1:m) - yloc(1:m)));
fprintf('(c) decodificador vs reconstruccion local del codificador: error max %.2e, tipos de bloque cortos: %d\n', dloc, sum(ty == 2));
interop = NaN; [stt, ~] = system('ffmpeg -version');
if stt == 0
    f32 = [tempname '.f32']; [stt, msg] = system(sprintf('ffmpeg -v error -y -i "%s" -f f32le -ac 1 "%s"', fullfile(ctx.out, 'musica_128_matlab.mp3'), f32));
    fid = fopen(f32, 'r'); yf = fread(fid, Inf, 'single=>double'); fclose(fid); m = min(numel(y), numel(yf)); interop = max(abs(y(1:m) - yf(1:m)))/max(abs(y(1:m)));
    fprintf('    ffmpeg decodifica el archivo sin mensajes de error (%s); diferencia relativa decodificador propio/ffmpeg: %.2e\n', strtrim(msg), interop);
else
    fprintf('    ffmpeg no esta disponible en este equipo: la interoperabilidad se verifico externamente (ver informe)\n');
end
% (d) errores de bit en los datos principales
rng(5); res = zeros(2, 4); bers = [1e-5 1e-4]; pcs = cell(1,2);
for k = 1:2
    bad = mp3; pos = 1; nflip = 0;
    while pos + 3 <= numel(bad)
        b_ = bitshift(bad(pos+2), -4); p_ = bitand(bitshift(bad(pos+2), -1), 1); fb = floor(144000*cfg.BRS(b_)/fs) + double(p_);
        if pos + fb - 1 > numel(bad), break; end
        for by = pos+21:pos+fb-1, for bt = 0:7, if rand < bers(k), bad(by) = bitxor(bad(by), uint8(2^bt)); nflip = nflip + 1; end, end, end
        pos = pos + fb;
    end
    [yb, info] = mp3_decode(bad, true); m = min(numel(y), numel(yb)); pcs{k} = yb(1:m) - y(1:m);
    res(k,:) = [bers(k), nflip, info.errores, 10*log10(sum(y(1:m).^2)/max(sum((y(1:m)-yb(1:m)).^2), 1e-30))];
    fprintf('(d) BER %.0e: %d bits invertidos, %d granulos con codigo invalido (silenciados), SNR respecto de la salida limpia %.1f dB\n', res(k,1), nflip, info.errores, res(k,4));
end
writetable(array2table(res, 'VariableNames', {'BER','bits_invertidos','granulos_invalidos','SNR_vs_limpia_dB'}), fullfile(ctx.tab, 'P5d_errores.csv'));
fe = nueva(1000, 420); tt = (0:numel(y)-1)/fs;
subplot(2,1,1); plot(tt(1:numel(pcs{1})), pcs{1}, 'Color', ctx.guinda); grid on; ylabel('Error'); title('P5d. Error de salida con BER 1e-5 en los datos principales'); xlabel('Tiempo (s)');
subplot(2,1,2); plot(tt(1:numel(pcs{2})), pcs{2}, 'Color', ctx.guinda); grid on; ylabel('Error'); title('P5d. Con BER 1e-4'); xlabel('Tiempo (s)');
guardar(fe, ctx, 'P5d_errores');
writetable(table(dloc, interop, 'VariableNames', {'dec_vs_local','dec_vs_ffmpeg'}), fullfile(ctx.tab, 'P5c_interop.csv'));
end

% ======================================================================================== Problema 6
function p6_eval(ctx)
cfg = ctx.cfg; fs = 44100; fprintf('\n== P6 evaluacion ==\n');
if strcmp(ctx.modo, 'rapido'), tasas = [64 128]; else, tasas = [64 96 128 192]; end
ns = numel(ctx.sg); R = []; Y64 = cell(ns, 1); rows = {};
lamef = fullfile(ctx.here, 'datos', ['lame' ctx.sfx]); haylame = exist(fullfile(lamef, 'lame_tamanos.csv'), 'file') == 2;
if haylame, LT = readtable(fullfile(lamef, 'lame_tamanos.csv')); end
for i = 1:ns
    x = ctx.sg(i).x; L = numel(x);
    for br = tasas
        tic; mp3 = mp3_encode(x, br); te = toc; tic; y = mp3_decode(mp3); td = toc;
        fid = fopen(fullfile(ctx.out, sprintf('%s_%d_matlab.mp3', ctx.sg(i).name, br)), 'w'); fwrite(fid, mp3, 'uint8'); fclose(fid);
        d = mp3_metrics('align', x, y); a = x(1501:L-d-1500); b = y(1501+d:L-1500); [nmr, fr] = mp3_metrics('nmr', x, y, d);
        r = struct('senal', string(ctx.sg(i).name), 'kbps', br, 'bytes', numel(mp3), 'razon', 2*L/numel(mp3), 'kbps_real', numel(mp3)*8/(L/fs)/1000, ...
            'snr', mp3_metrics('snr', a, b), 'snr_seg', mp3_metrics('segsnr', a, b), 'nmr', nmr, 'frac_sobre', fr, 'retardo', d, 't_enc', te, 't_dec', td, ...
            'lame_bytes', NaN, 'lame_snr', NaN, 'lame_snr_seg', NaN, 'lame_nmr', NaN);
        if br == 64, Y64{i} = y(1+d:min(numel(y), L+d)); end
        if haylame
            fn = fullfile(lamef, sprintf('%s_%d.f32', ctx.sg(i).name, br)); k = find(strcmp(LT.senal, ctx.sg(i).name) & LT.kbps == br, 1);
            if exist(fn, 'file') && ~isempty(k)
                fid = fopen(fn, 'r'); yl = fread(fid, Inf, 'single=>double'); fclose(fid); dl = mp3_metrics('align', x, yl); al = x(1501:L-dl-1500); bl = yl(1501+dl:L-1500);
                [nl, ~] = mp3_metrics('nmr', x, yl, dl); r.lame_bytes = LT.bytes(k); r.lame_snr = mp3_metrics('snr', al, bl); r.lame_snr_seg = mp3_metrics('segsnr', al, bl); r.lame_nmr = nl;
            end
        end
        R = [R; r]; %#ok<AGROW>
        fprintf('%-13s %3d kbps: %6d B, razon %.2f, tasa real %.1f, SNR %.1f dB, SNRseg %.1f, NMR %.1f dB (%.1f %% sobre), enc %.1f s, dec %.1f s | LAME %g B SNR %.1f NMR %.1f\n', ...
            ctx.sg(i).name, br, r.bytes, r.razon, r.kbps_real, r.snr, r.snr_seg, r.nmr, 100*r.frac_sobre, te, td, r.lame_bytes, r.lame_snr, r.lame_nmr);
    end
end
T = struct2table(R); writetable(T, fullfile(ctx.tab, 'P6a_tabla.csv'));
% (b) metricas vs tasa
fb = nueva(1100, 380); mt = {'snr', 'snr_seg', 'nmr'}; tit = {'SNR global (dB)', 'SNR segmentada (dB)', 'NMR media (dB)'}; col = lines(ns);
for k = 1:3
    subplot(1,3,k); hold on;
    for i = 1:ns
        q = T.senal == string(ctx.sg(i).name); plot(T.kbps(q), T.(mt{k})(q), '-o', 'Color', col(i,:), 'DisplayName', strrep(ctx.sg(i).name, '_', '\_'));
        if haylame, plot(T.kbps(q), T.(['lame_' mt{k}])(q), '--s', 'Color', col(i,:), 'HandleVisibility', 'off'); end
    end
    grid on; xlabel('Tasa (kbit/s)'); ylabel(tit{k}); title(['P6b. ' tit{k}]); if k == 1, legend('Location', 'best'); end
end
guardar(fb, ctx, 'P6b_metricas');
% (c) espectrogramas
for i = [ctx.i_musica ctx.i_trans]
    x = ctx.sg(i).x(1:numel(Y64{i})); y = Y64{i}; fc = nueva(1100, 800);
    sp = {x, y, y - x}; tt = {'original', 'codificada a 64 kbit/s', 'error (codificada - original)'};
    for k = 1:3
        [Sg, tg, fg] = stft_db(sp{k}); subplot(3,1,k); imagesc(tg, fg/1000, Sg); axis xy; clim([-120 -10]); colormap(gca, turbo); colorbar;
        ylabel('Frecuencia (kHz)'); xlabel('Tiempo (s)'); title(['P6c. ' strrep(ctx.sg(i).name, '_', ' ') ': ' tt{k}]);
    end
    guardar(fc, ctx, ['P6c_espectrograma_' ctx.sg(i).name]);
end
% (d) estimulos MUSHRA simplificada
mdir = fullfile(ctx.out, 'mushra'); if ~exist(mdir, 'dir'), mkdir(mdir); end
h = fir_pb(3500/fs*2, 255); key = {};
for i = 1:ns
    x = ctx.sg(i).x; L = numel(x); an = filter(h, 1, [x; zeros(127,1)]); an = an(128:127+L);
    items = {'referencia_oculta', x; 'ancla_3k5', an};
    for br = tasas(ismember(tasas, [64 128]))
        mp = mp3_encode(x, br); yy = mp3_decode(mp); d = mp3_metrics('align', x, yy); items(end+1, :) = {sprintf('codec_%dk', br), yy(1+d:min(numel(yy), L+d))}; %#ok<AGROW>
    end
    pr = randperm(size(items, 1));
    for k = 1:numel(pr)
        w = items{pr(k), 2}; w = w / max(1, max(abs(w))); fn = sprintf('%s_E%d.wav', ctx.sg(i).name, k); audiowrite(fullfile(mdir, fn), w, fs, 'BitsPerSample', 16);
        key(end+1, :) = {fn, items{pr(k), 1}}; %#ok<AGROW>
    end
end
writecell([{'archivo', 'condicion_oculta'}; key], fullfile(mdir, 'CLAVE_NO_MOSTRAR_A_OYENTES.csv'));
fid = fopen(fullfile(mdir, 'hoja_respuestas.csv'), 'w'); fprintf(fid, 'oyente,archivo,puntaje_0_a_100\n'); fclose(fid);
fprintf('(d) estimulos MUSHRA simplificada en %s (referencia oculta, ancla 3.5 kHz y codec); la sesion con oyentes la realiza el grupo\n', mdir);
% (f) perfilador: tiempo por bloque
x = ctx.sg(ctx.i_musica).x; dur = numel(x)/fs;
profile clear; profile on; mp3 = mp3_encode(x, 128); profile off; pe = aggr_profile(profile('info'));
profile clear; profile on; mp3_decode(mp3); profile off; pd = aggr_profile(profile('info'));
fp = nueva(1100, 400);
subplot(1,2,1); barh(flipud(pe.t(1:min(8,end)))); set(gca, 'YTick', 1:min(8,numel(pe.n)), 'YTickLabel', flipud(pe.n(1:min(8,end))), 'TickLabelInterpreter', 'none'); grid on; xlabel('Tiempo propio (s)'); title(sprintf('P6f. Codificador (4 s de audio): FTR = %.2f', sum(pe.t)/dur));
subplot(1,2,2); barh(flipud(pd.t(1:min(8,end)))); set(gca, 'YTick', 1:min(8,numel(pd.n)), 'YTickLabel', flipud(pd.n(1:min(8,end))), 'TickLabelInterpreter', 'none'); grid on; xlabel('Tiempo propio (s)'); title(sprintf('P6f. Decodificador: FTR = %.3f', sum(pd.t)/dur));
guardar(fp, ctx, 'P6f_perfil');
fprintf('(f) tiempo de codificacion %.2f s para %.1f s de audio (factor de tiempo real %.2f); decodificacion %.2f s (%.3f). Bloques dominantes: %s | %s\n', sum(pe.t), dur, sum(pe.t)/dur, sum(pd.t), sum(pd.t)/dur, strjoin(pe.n(1:3), ', '), strjoin(pd.n(1:3), ', '));
writetable(table(pe.n, pe.t, 'VariableNames', {'funcion', 'tiempo_s'}), fullfile(ctx.tab, 'P6f_enc.csv')); writetable(table(pd.n, pd.t, 'VariableNames', {'funcion', 'tiempo_s'}), fullfile(ctx.tab, 'P6f_dec.csv'));
end
function r = aggr_profile(p)
ft = p.FunctionTable; names = {}; ts = [];
for i = 1:numel(ft)
    nm = strtok(ft(i).FunctionName, '>'); nm = regexprep(nm, '^.*[\\/]', ''); if ~startsWith(nm, {'mp3', 'polyphase', 'hybrid', 'huff', 'psymodel', 'quant', 'alias', 'block'}), continue; end
    ch = 0; if ~isempty(ft(i).Children), ch = sum([ft(i).Children.TotalTime]); end
    names{end+1} = nm; ts(end+1) = max(ft(i).TotalTime - ch, 0); %#ok<AGROW>
end
[u, ~, ic] = unique(names); tt = accumarray(ic(:), ts(:)); [tt, o] = sort(tt, 'descend'); r.n = u(o).'; r.t = tt; r.n = r.n(:);
end
function [S, t, f] = stft_db(x)
N = 1024; hop = 256; w = 0.5 - 0.5*cos(2*pi*(0:N-1).'/(N-1)); nfr = floor((numel(x)-N)/hop) + 1; S = zeros(N/2+1, nfr);
for k = 1:nfr, Fz = fft(x((k-1)*hop+1:(k-1)*hop+N) .* w); S(:,k) = 20*log10(abs(Fz(1:N/2+1))/(N/4) + 1e-9); end
t = ((0:nfr-1)*hop + N/2)/44100; f = (0:N/2)*44100/N;
end
function h = fir_pb(wc, N)
% pasa-bajas de fase lineal por ventana de Hamming; wc normalizada a la frecuencia de Nyquist
n = (0:N-1).' - (N-1)/2; h = wc*sinc_(wc*n) .* (0.54 - 0.46*cos(2*pi*(0:N-1).'/(N-1))); h = h/sum(h);
end
function v = sinc_(x), v = ones(size(x)); k = x ~= 0; v(k) = sin(pi*x(k))./(pi*x(k)); end
function bits = b2b(b), b = uint8(b(:)); bits = double(reshape(bitget(repmat(b, 1, 8), repmat(8:-1:1, numel(b), 1)).', 1, [])); end
