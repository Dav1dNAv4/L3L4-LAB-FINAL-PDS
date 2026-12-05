function S = hybrid_imdct(XR, types)
% HYBRID_IMDCT  Alias inverso, IMDCT con solapamiento y suma, e inversion de frecuencia.
cfg = mp3_config(); types = types(:);
XR = alias_reduction(XR, types, -1);
ng = size(XR, 1); S = zeros(ng*18, 32); olap = zeros(32, 18);
for g = 1:ng
    if types(g) ~= 2
        X = reshape(XR(g, :), 18, 32).';
        y = (X * cfg.COSM.') .* cfg.WT{types(g)+1};
    else
        y = zeros(32, 36); row = XR(g, :);
        for w = 0:2
            Xw = row(cfg.POSS + 6*w);
            y(:, 7+6*w : 18+6*w) = y(:, 7+6*w : 18+6*w) + (Xw * cfg.COS12.') .* cfg.WSHORT;
        end
    end
    S(18*(g-1)+1 : 18*g, :) = (y(:, 1:18) + olap).';
    olap = y(:, 19:36);
end
S(2:2:end, 2:2:end) = -S(2:2:end, 2:2:end);
end
