function [ix, sf, gg, sfc, noise, noise0] = quant_loops(xr, xmin, target, btype)
% QUANT_LOOPS  Lazos de control: interno (busqueda binaria de la ganancia global para caber en 'target' bits)
%   y externo (amplificacion de factores de escala en las bandas cuyo ruido supera xmin).
%   xr: 576x1 en orden de trama; xmin por grupo (22 largos, 39 cortos); btype 0 largo, 1/3 inicio/parada, 2 corto.
md = mode_cfg(btype == 2); ws = btype ~= 0; xr = xr(:); xmin = xmin(:);
sf = zeros(md.nsf, 1); best = []; regions = [];
for it = 0:29
    [bp2, sfc] = choose_sfc(sf, md); T = target - bp2;
    lo = 0; hi = 255;
    if bits_at(xr, 255, sf, md, regions, ws) > T
        lo = 255;
    else
        while lo < hi
            mid = floor((lo+hi)/2);
            if bits_at(xr, mid, sf, md, regions, ws) <= T, hi = mid; else, lo = mid + 1; end
        end
    end
    gg = lo;
    [ix, xh] = quantize(xr, gg, sf, md);
    if isempty(regions) && ~ws
        p = huff_plan(ix, [], false); regions = [p.r0 p.r1];
    end
    noise = accumarray(md.grp, (xr - xh).^2, [md.ng 1]);
    if it == 0, noise0 = noise; end
    over = noise > xmin(:);
    excess = sum(noise(over) ./ max(xmin(over), 1e-12));
    if isempty(best) || excess < best.excess
        best = struct('excess', excess, 'gg', gg, 'sf', sf, 'ix', ix, 'noise', noise);
    end
    if ~any(over), break; end
    amp = over(1:md.nsf) & (sf < md.sfmax);
    if ~any(amp), break; end
    sf(amp) = sf(amp) + 1;
    if all(sf > 0), break; end
end
ix = best.ix; sf = best.sf; gg = best.gg; noise = best.noise;
[~, sfc] = choose_sfc(sf, md);
end

function nb = bits_at(xr, gg, sf, md, regions, ws)
ix = quantize(xr, gg, sf, md);
p = huff_plan(ix, regions, ws); nb = p.bits;
end

function md = mode_cfg(short)
cfg = mp3_config();
if short
    md.grp = cfg.SN_G; md.ng = 39; md.nsf = 36; md.n1 = 18; md.n2 = 18; md.sfmax = [15*ones(18,1); 7*ones(18,1)];
else
    md.grp = cfg.BAND; md.ng = 22; md.nsf = 21; md.n1 = 11; md.n2 = 10; md.sfmax = [15*ones(11,1); 7*ones(10,1)];
end
end

function [ix, xh] = quantize(xr, gg, sf, md)
% cuantificacion no uniforme: is = floor((|xr|/step)^(3/4) + 0.4054), step = 2^((gg-210)/4) 2^(-sf/2)
sfx = [sf(:); zeros(md.ng - md.nsf, 1)];
step = 2.^((gg-210)/4) .* 2.^(-0.5*sfx(md.grp));
a = min(abs(xr)./step, 1e7).^0.75;
q = min(floor(a + 0.4054), 8206);
xh = q.^(4/3) .* step;
ix = sign(xr).*q; xh = sign(xr).*xh;
end

function [b, idx] = choose_sfc(sf, md)
m1 = max(sf(1:md.n1)); m2 = max(sf(md.n1+1:end)); cfg = mp3_config(); b = Inf; idx = 0;
for i = 1:16
    s1 = cfg.SLEN(i,1); s2 = cfg.SLEN(i,2);
    if 2^s1 > m1 && 2^s2 > m2
        bb = s1*md.n1 + s2*md.n2;
        if bb < b, b = bb; idx = i-1; end
    end
end
end
