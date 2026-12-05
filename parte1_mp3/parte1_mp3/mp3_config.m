function cfg = mp3_config()
% MP3_CONFIG  Tablas y constantes del codificador MPEG-1 Layer III (mono, 44.1 kHz).
%   Carga las tablas desde ../datos (ventana D[i], tablas de Huffman) y construye las constantes
%   del banco polifasico, la MDCT y el modelo psicoacustico. Se calcula una sola vez (persistent).
persistent C0
if ~isempty(C0), cfg = C0; return; end
here = fileparts(mfilename('fullpath'));
dd = fullfile(here, '..', 'datos');
cfg.fs = 44100;
cfg.SFB_L = [0 4 8 12 16 20 24 30 36 44 52 62 74 90 110 134 162 196 238 288 342 418 576];
cfg.SFB_S = [0 4 8 12 16 22 30 40 52 66 84 106 136 192];
cfg.SLEN  = [0 0; 0 1; 0 2; 0 3; 3 0; 1 1; 1 2; 1 3; 2 1; 2 2; 2 3; 3 1; 3 2; 3 3; 4 2; 4 3];
cfg.BRS   = [32 40 48 56 64 80 96 112 128 160 192 224 256 320];   % posicion = indice de tasa de la cabecera
% ---- ventana de sintesis D[i] (512) y de analisis C[i] = D[i]/32
cfg.D = load(fullfile(dd, 'D_iso.txt')); cfg.D = cfg.D(:);
% ---- tablas de Huffman de pares: HL{t+1}(x+1,y+1) longitud, HC codigo
P = readmatrix(fullfile(dd, 'huffman_pares.csv'));
cfg.LIN = zeros(1, 32); cfg.LIN(17:24) = [1 2 3 4 6 8 10 13]; cfg.LIN(25:32) = [4 5 6 7 8 9 11 13];
cfg.USED = [0 1 2 3 5 6 7 8 9 10 11 12 13 15 16:31];
cfg.USEDNZ = cfg.USED(cfg.USED > 0);
cfg.HL = cell(1, 32); cfg.HC = cell(1, 32); cfg.XMAX = zeros(1, 32); cfg.DEC = cell(1, 32);
for t = cfg.USED
    if t <= 15, src = t; elseif t < 24, src = 16; else, src = 24; end
    R = P(P(:,1) == src, :);
    d = max(max(R(:,2:3))) + 1;
    hl = zeros(d, d); hc = zeros(d, d);
    ind = sub2ind([d d], R(:,2)+1, R(:,3)+1);
    hl(ind) = R(:,4); hc(ind) = R(:,5);
    cfg.HL{t+1} = hl; cfg.HC{t+1} = hc;
    if cfg.LIN(t+1) == 0, cfg.XMAX(t+1) = d - 1; else, cfg.XMAX(t+1) = 15 + 2^cfg.LIN(t+1) - 1; end
    if t > 0
        keys = R(:,4)*2^21 + R(:,5); vals = R(:,2)*1000 + R(:,3);
        m = containers.Map('KeyType', 'double', 'ValueType', 'double');
        for i = 1:numel(keys), m(keys(i)) = vals(i); end
        cfg.DEC{t+1} = m;
    end
end
% ---- cuadruplas A (1) y B (2)
Q = readmatrix(fullfile(dd, 'huffman_cuadruplas.csv'));
cfg.QHL = cell(1, 2); cfg.QHC = cell(1, 2); cfg.QDEC = cell(1, 2);
for q = 0:1
    R = Q(Q(:,1) == q, :);
    hl = zeros(16, 1); hc = zeros(16, 1);
    hl(R(:,2)+1) = R(:,3); hc(R(:,2)+1) = R(:,4);
    cfg.QHL{q+1} = hl; cfg.QHC{q+1} = hc;
    m = containers.Map('KeyType', 'double', 'ValueType', 'double');
    for i = 1:size(R,1), m(R(i,3)*64 + R(i,4)) = R(i,2); end
    cfg.QDEC{q+1} = m;
end
% ---- bandas de factor de escala
cfg.BAND = zeros(576, 1);
for b = 1:22, cfg.BAND(cfg.SFB_L(b)+1:cfg.SFB_L(b+1)) = b; end
cfg.WIDTH = diff(cfg.SFB_L(:));
% ---- orden de los bloques cortos en la trama: por banda, ventana, frecuencia
sw = []; sj = []; sg = [];
for s = 0:12
    wd = cfg.SFB_S(s+2) - cfg.SFB_S(s+1);
    for w = 0:2
        for k = 0:wd-1
            sw(end+1) = w; sj(end+1) = cfg.SFB_S(s+1) + k; sg(end+1) = 3*s + w + 1; %#ok<AGROW>
        end
    end
end
cfg.SN_W = sw(:); cfg.SN_J = sj(:); cfg.SN_G = sg(:);
cfg.IDXS = floor(cfg.SN_J/6)*18 + cfg.SN_W*6 + mod(cfg.SN_J, 6) + 1;   % posicion en el diseno sb*18+w*6+i
cfg.POSS = (0:31)'*18 + (0:5) + 1;                                      % 32x6, ventana 0
% ---- banco polifasico
cfg.M_AN = cos((2*(0:31)'+1) .* ((0:63) - 16) * pi/64);                 % 32x64
cfg.N_SY = cos((16 + (0:63)') .* (2*(0:31) + 1) * pi/64);               % 64x32
% ---- MDCT hibrida
n = 0:35; k = 0:17;
cfg.COSM = cos(pi/72 * (2*n'+1+18) .* (2*k+1));                         % 36x18
cfg.WLONG = sin(pi/36*(n+0.5));
CI = [-0.6 -0.535 -0.33 -0.185 -0.095 -0.041 -0.0142 -0.0037];
cfg.CS = 1./sqrt(1+CI.^2); cfg.CA = CI./sqrt(1+CI.^2);
n12 = 0:11; k6 = 0:5;
cfg.COS12 = cos(pi/24 * (2*n12'+1+6) .* (2*k6+1));                      % 12x6
cfg.WSHORT = sin(pi/12*(n12+0.5));
Wst = [cfg.WLONG(1:18), ones(1,6), sin(pi/12*((6:11)+0.5)), zeros(1,6)];
Wsp = [zeros(1,6), sin(pi/12*((0:5)+0.5)), ones(1,6), cfg.WLONG(19:36)];
cfg.WT = {cfg.WLONG, Wst, [], Wsp};                                     % indice = tipo+1
% ---- modelo psicoacustico
f = (0:512)*44100/1024; z = 13*atan(0.00076*f) + 3.5*atan((f/7500).^2);
[~, ~, PART] = unique(floor(z*3)); cfg.PART = PART(:); cfg.NP = max(PART);
pz = accumarray(cfg.PART, z(:), [], @mean);
dz = pz - pz.';
sp = 15.811389 + 7.5*(dz+0.474) - 17.5*sqrt(1+(dz+0.474).^2);
SPREAD = 10.^(sp/10); SPREAD(sp < -60) = 0;
cfg.SPREAD = SPREAD; cfg.RNORM = 1./sum(SPREAD, 2);
fk = max(f, 20)/1000;
ATH_DB = 3.64*fk.^-0.8 - 6.5*exp(-0.6*(fk-3.3).^2) + 1e-3*fk.^4;
PREF = (1.0*256.0)^2;
ATH_E = PREF*10.^((ATH_DB-96)/10);
cfg.ATH_P = accumarray(cfg.PART, ATH_E(:), [], @min);
cfg.PLEN = accumarray(cfg.PART, 1);
fl = cfg.SFB_L*22050/576;
KLO = min(floor(fl(1:end-1)/(44100/1024)), 511);
KHI = max(ceil(fl(2:end)/(44100/1024)), KLO+1); KHI = min(KHI, 513);
cfg.KLO = KLO(:); cfg.KHI = KHI(:);
cfg.HANN = 0.5 - 0.5*cos(2*pi*(0:1023)'/1023);
cfg.ATH_DB = ATH_DB; cfg.FHZ = f; cfg.BARK = z;
C0 = cfg; 
