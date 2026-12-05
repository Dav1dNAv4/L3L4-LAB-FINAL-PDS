function XR = hybrid_mdct(S, types)
% HYBRID_MDCT  MDCT de 18 lineas (bloque 0,1,3) o 3x6 lineas (bloque 2) por subbanda, con inversion de
%   frecuencia y reduccion de alias. Devuelve XR(g,576); bloques cortos en el orden sb*18+w*6+i.
cfg = mp3_config(); types = types(:);
nt = size(S, 1); ng = min(floor(nt/18), numel(types));
S = S(1:ng*18, :);
S(2:2:end, 2:2:end) = -S(2:2:end, 2:2:end);          % inversion de frecuencia
prev = zeros(32, 18); XR = zeros(ng, 576);
for g = 1:ng
    cur = S(18*(g-1)+1 : 18*g, :).';                 % 32 x 18
    blk = [prev cur]; prev = cur;                    % 32 x 36
    if types(g) ~= 2
        X = (blk .* cfg.WT{types(g)+1}) * cfg.COSM * (2/18);
        XR(g, :) = reshape(X.', 1, 576);
    else
        row = zeros(1, 576);
        for w = 0:2
            seg = blk(:, 7+6*w : 18+6*w) .* cfg.WSHORT;
            row(cfg.POSS + 6*w) = seg * cfg.COS12 * (2/6);
        end
        XR(g, :) = row;
    end
end
XR = alias_reduction(XR, types, +1);
end
