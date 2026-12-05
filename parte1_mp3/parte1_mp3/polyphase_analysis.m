function S = polyphase_analysis(x, Cw)
% POLYPHASE_ANALYSIS  Banco de analisis de 32 subbandas (ec. 1 de la norma).
%   x: PCM (plena escala 1.0), Cw: ventana de analisis C[i] (512). S(t,m): una fila por cada 32 muestras.
cfg = mp3_config();
x = x(:); Cw = Cw(:); nt = floor(numel(x)/32);
xp = [zeros(480,1); x(1:nt*32)];                 % la FIFO empieza en cero
S = zeros(nt, 32); MAN = cfg.M_AN;
for t = 0:nt-1
    X = flipud(xp(32*t+1 : 32*t+512));           % X[0] = muestra mas nueva
    Z = X .* Cw;                                 % Z[i] = C[i] X[i]
    Y = sum(reshape(Z, 64, 8), 2);               % Y[k] = sum_j Z[k+64j]
    S(t+1, :) = (MAN * Y).';                     % S[m] = sum_k M[m][k] Y[k]
end
end
