function r = leer_serial_inmp441(origen)
% LEER_SERIAL_INMP441  Captura (o lee de archivo) las muestras del sketch P2 y las analiza.
%   leer_serial_inmp441('COM5')        captura 1 s por el puerto serie (cierra antes el monitor serie del Arduino IDE)
%   leer_serial_inmp441('captura.txt') analiza un archivo de texto con las lineas copiadas del monitor serie
% Calcula: DC, nivel RMS y pico en dBFS, nivel ponderado A, espectro promedio, nivel de las frecuencias de prueba.
% Solo usa MATLAB base (no necesita toolboxes). Guarda la figura en inmp441_analisis.png.
% Autor: David Nava (20211012C), MT417 A, Lab 3 y 4.

if nargin < 1, error('Uso: leer_serial_inmp441(''COM5'') o leer_serial_inmp441(''captura.txt'')'); end
origen = char(origen);

% ---------- 1) obtener las lineas de texto
if numel(origen) > 4 && strcmpi(origen(end-3:end), '.txt')
    lineas = readlines(origen);
else
    s = serialport(origen, 921600);
    configureTerminator(s, "LF");
    s.Timeout = 5;
    flush(s);
    writeline(s, "g");
    lineas = strings(17000, 1); k = 0; t0 = tic; fin = false;
    while ~fin && toc(t0) < 30
        try
            l = readline(s);
        catch
            break
        end
        if ismissing(l), continue; end
        k = k + 1; lineas(k) = l;
        if startsWith(strtrim(l), "#FIN"), fin = true; end
    end
    clear s
    lineas = lineas(1:k);
    if ~fin, warning('No llego la linea #FIN: la captura puede estar incompleta.'); end
end

% ---------- 2) interpretar
fs = 16000;
ih = find(startsWith(strtrim(lineas), "#INICIO"), 1);
if ~isempty(ih)
    tok = regexp(char(lineas(ih)), 'fs=(\d+)', 'tokens', 'once');
    if ~isempty(tok), fs = str2double(tok{1}); end
end
es_dato = ~startsWith(strtrim(lineas), "#");
datos = str2double(lineas(es_dato));
datos = datos(~isnan(datos));
if numel(datos) < 4096, error('Muy pocas muestras (%d). Revisa el sketch P2 y el puerto.', numel(datos)); end
x = datos(:) / 2^23;                     % escala a [-1, 1)
N = numel(x);

% ---------- 3) niveles en el tiempo
dc = mean(x);  xs = x - dc;
rms_v = sqrt(mean(xs.^2));  pico = max(abs(xs));
db = @(v) 20*log10(v + 1e-12);

% ---------- 4) espectro promedio (Welch hecho a mano, ventana Hann de 4096, 50 por ciento de solape)
L = 4096; w = 0.5 - 0.5*cos(2*pi*(0:L-1)'/L); paso = L/2;
nseg = floor((N - L)/paso) + 1; P = zeros(L/2+1, 1);
for i = 1:nseg
    seg = xs((i-1)*paso + (1:L)) .* w;
    X = fft(seg);
    P = P + abs(X(1:L/2+1)).^2;
end
P = P / nseg;
psd = P / (fs * sum(w.^2)); psd(2:end-1) = 2*psd(2:end-1);     % densidad espectral de potencia unilateral
f = (0:L/2)' * fs / L; df = fs / L;

% ---------- 5) ponderacion A (formula analitica normalizada a 0 dB en 1 kHz)
RA = @(ff) (12194^2 * ff.^4) ./ ((ff.^2 + 20.6^2) .* sqrt((ff.^2 + 107.7^2) .* (ff.^2 + 737.9^2)) .* (ff.^2 + 12194^2));
A_db = 20*log10(RA(f) + 1e-30) + 2.00;
pot_total = sum(psd) * df;
pot_A = sum(psd .* 10.^(A_db/10)) * df;

% ---------- 6) frecuencias de prueba
Ft = [125 250 500 1000 2000 3000 4000 6000];
nivel_t = zeros(size(Ft));
for j = 1:numel(Ft)
    [~, kb] = min(abs(f - Ft(j)));
    banda = max(1, kb-2):min(numel(f), kb+2);
    nivel_t(j) = 10*log10(sum(psd(banda)) * df + 1e-30);       % potencia en +-2 bines, dBFS RMS
end

% ---------- 7) resultados
fprintf('\n=== Analisis INMP441 (%d muestras, fs = %d Hz) ===\n', N, fs);
fprintf('DC            : %+.5f (%.1f dBFS)\n', dc, db(abs(dc)));
fprintf('RMS sin DC    : %.1f dBFS\n', db(rms_v));
fprintf('Pico          : %.1f dBFS\n', db(pico));
fprintf('Potencia (espectro) %.1f dBFS | ponderada A %.1f dBFS(A)\n', 10*log10(pot_total), 10*log10(pot_A));
fprintf('Verificacion Parseval: RMS tiempo %.1f dBFS contra espectro %.1f dBFS\n', db(rms_v), 10*log10(pot_total));
fprintf('\nNivel por frecuencia de prueba (potencia en +-2 bines, dBFS RMS):\n');
for j = 1:numel(Ft), fprintf('  %5d Hz : %7.1f dBFS\n', Ft(j), nivel_t(j)); end
[mx, im] = max(psd(5:end)); fprintf('Frecuencia dominante: %.1f Hz\n', f(im+4));

% ---------- 8) figura
fig = figure('Name', 'INMP441', 'Position', [100 100 1000 700]);
subplot(2,2,1); nt = min(N, round(0.02*fs)); plot((0:nt-1)/fs*1000, x(1:nt)); grid on;
xlabel('t (ms)'); ylabel('amplitud normalizada'); title('Primeros 20 ms');
subplot(2,2,2); semilogx(f(2:end), 10*log10(psd(2:end)*df + 1e-30)); grid on;
xlabel('f (Hz)'); ylabel('dBFS por bin'); title('Espectro promedio (Welch, Hann 4096)');
subplot(2,2,3); histogram(datos, 60); grid on; xlabel('valor de 24 bits'); title('Histograma');
subplot(2,2,4); semilogx(f(2:end), A_db(2:end)); grid on; xlabel('f (Hz)'); ylabel('dB'); title('Ponderacion A usada');
saveas(fig, 'inmp441_analisis.png');

r = struct('fs', fs, 'x', x, 'dc', dc, 'rms_dbfs', db(rms_v), 'pico_dbfs', db(pico), ...
           'ruido_A_dbfs', 10*log10(pot_A), 'f', f, 'psd', psd, 'Ft', Ft, 'nivel_t', nivel_t);
end
