function out = polyphase_synthesis(S, Dw)
% POLYPHASE_SYNTHESIS  Banco de sintesis de la norma (matrizado, FIFO V de 1024, ventana D[i]).
cfg = mp3_config();
Dw = Dw(:); nt = size(S, 1); V = zeros(1024, 1); out = zeros(nt*32, 1);
j = 0:31; i8 = (0:7)';
ia = i8*128 + j + 1; ib = i8*128 + 96 + j + 1; ua = i8*64 + j + 1; ub = i8*64 + 32 + j + 1;
for t = 1:nt
    V(65:1024) = V(1:960);
    V(1:64) = cfg.N_SY * S(t, :).';
    U = zeros(512, 1); U(ua) = V(ia); U(ub) = V(ib);
    W = U .* Dw;
    out(32*(t-1)+1 : 32*t) = sum(reshape(W, 32, 16), 2);
end
end
