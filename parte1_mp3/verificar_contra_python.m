function verificar_contra_python(senales, tasas)
% VERIFICAR_CONTRA_PYTHON  Validacion cruzada del codec MATLAB (Problema 5c).
%   1) decodifica con mp3_decode los .mp3 de referencia y compara con la salida de un decodificador de referencia (ffmpeg, .f32)
%   2) codifica los .wav con mp3_encode y compara tamano y metricas con la implementacion de referencia en Python
%   Uso: verificar_contra_python({'transitorios'}, 64)
here = fileparts(mfilename('fullpath')); addpath(fullfile(here, 'parte1_mp3'));
if nargin < 1, senales = {'tono_ruido','musica_densa','transitorios'}; end
if nargin < 2, tasas = [64 128]; end
dd = fullfile(here, 'datos'); od = fullfile(here, 'salida_matlab'); if ~exist(od, 'dir'), mkdir(od); end
fprintf('%-13s %4s | %-30s | %s\n', 'senal', 'kbps', 'decodificador vs ffmpeg', 'codificador MATLAB');
for i = 1:numel(senales)
    for br = tasas
        nm = sprintf('%s_%d', senales{i}, br);
        d = fopen(fullfile(dd, 'ref_python', [nm '.mp3']), 'r'); mp3r = mp3_strip_id3(fread(d, Inf, 'uint8=>uint8')); fclose(d);
        d = fopen(fullfile(dd, 'ref_python', [nm '.f32']), 'r'); yf = fread(d, Inf, 'single=>double'); fclose(d);
        tic; y = mp3_decode(mp3r); tdec = toc; n = min(numel(y), numel(yf));
        dif = max(abs(y(1:n) - yf(1:n)))/max(abs(y(1:n)));
        [x, fs] = audioread(fullfile(dd, 'senales', [senales{i} '.wav'])); assert(fs == 44100);
        tic; [mp3, st] = mp3_encode(x(:,1), br); tenc = toc;
        fid = fopen(fullfile(od, [nm '_matlab.mp3']), 'w'); fwrite(fid, mp3, 'uint8'); fclose(fid);
        ym = mp3_decode(mp3); dl = mp3_metrics('align', x(:,1), ym); L = numel(x);
        a = x(1501:L-dl-1500); b = ym(1501+dl:L-1500);
        snr = mp3_metrics('snr', a, b); [nmr, frac] = mp3_metrics('nmr', x(:,1), ym, dl);
        ig = min(numel(mp3), numel(mp3r)); difb = sum(mp3(1:ig) ~= mp3r(1:ig));
        fprintf('%-13s %4d | dif rel %.1e (dec %.1fs) | bytes %d (ref %d), bytes distintos %d, SNR %.2f dB, NMR %.2f dB, sobre %.3f, retardo %d, enc %.0fs, cortos %d\n', ...
            senales{i}, br, dif, tdec, numel(mp3), numel(mp3r), difb, snr, nmr, frac, dl, tenc, sum([st.bt] == 2));
    end
end
end
