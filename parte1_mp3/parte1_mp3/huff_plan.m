function plan = huff_plan(ix, regions, ws)
% HUFF_PLAN  Region big_values / count1 / ceros, tres regiones de big_values, tablas de Huffman de minimo costo.
%   regions=[r0 r1] fija las regiones (se usa en la busqueda de ganancia); [] busca las 16x8 combinaciones.
%   ws=true: bloques 1,2,3 (region 0 = 36 lineas, region 1 = resto).
cfg = mp3_config();
a = abs(ix(:)).';
last = find(a, 1, 'last'); if isempty(last), last = 0; end
g1 = find(a > 1, 1, 'last'); if isempty(g1), bv = 0; else, bv = floor((g1-1)/2) + 1; end
while true
    nq = max(0, ceil((last - 2*bv)/4));
    if 2*bv + 4*nq <= 576, break; end
    bv = bv + 1;
end
a0 = a(1:2:2*bv); a1 = a(2:2:2*bv);
cum = zeros(32, bv+1);
for t = cfg.USEDNZ
    if bv > 0, cum(t+1, 2:end) = cumsum(pair_cost(cfg, t, a0, a1)); end
end
if ws
    rng = [0 0];
elseif ~isempty(regions)
    rng = regions(:).';
else
    rng = zeros(0, 2);
    for r0 = 0:15, for r1 = 0:7, if r0 + r1 + 2 <= 22, rng(end+1, :) = [r0 r1]; end, end, end %#ok<AGROW>
end
best = [];
for k = 1:size(rng, 1)
    r0 = rng(k,1); r1 = rng(k,2);
    if ws, p0 = min(18, bv); p1 = bv;
    else, p0 = min(floor(cfg.SFB_L(r0+2)/2), bv); p1 = min(floor(cfg.SFB_L(r0+r1+3)/2), bv); end
    [t0, b0] = best_tbl(cfg, cum, a0, a1, 0, p0);
    [t1, b1] = best_tbl(cfg, cum, a0, a1, p0, p1);
    [t2, b2] = best_tbl(cfg, cum, a0, a1, p1, bv);
    tot = b0 + b1 + b2;
    if isempty(best) || tot < best.tot, best = struct('tot', tot, 'r0', r0, 'r1', r1, 'ts', [t0 t1 t2]); end
end
if nq > 0
    Q = reshape(a(2*bv+1 : 2*bv+4*nq), 4, nq).';
    qi = Q(:,1)*8 + Q(:,2)*4 + Q(:,3)*2 + Q(:,4); nzq = sum(sum(Q > 0));
    bA = sum(cfg.QHL{1}(qi+1)) + nzq; bB = sum(cfg.QHL{2}(qi+1)) + nzq;
else
    bA = 0; bB = 0;
end
plan.big_values = bv; plan.count1 = nq; plan.c1sel = double(bA > bB);
plan.table_select = best.ts; plan.r0 = best.r0; plan.r1 = best.r1; plan.ws = ws;
plan.bits = best.tot + min(bA, bB);
end

function c = pair_cost(cfg, t, a, b)
lin = cfg.LIN(t+1); hl = cfg.HL{t+1}; d = size(hl, 1); xm = cfg.XMAX(t+1);
ok = (a <= xm) & (b <= xm);
if lin == 0
    ac = min(a, d-1); bc = min(b, d-1);
    c = hl(sub2ind([d d], ac+1, bc+1)) + (a > 0) + (b > 0);
else
    ac = min(a, 15); bc = min(b, 15);
    c = hl(sub2ind([d d], ac+1, bc+1)) + (a > 0) + (b > 0) + lin*(a >= 15) + lin*(b >= 15);
end
c(~ok) = 1e9;
end

function [bt, bb] = best_tbl(cfg, cum, a0, a1, p, q)
if p >= q, bt = 0; bb = 0; return; end
m = max(max(a0(p+1:q)), max(a1(p+1:q)));
if m == 0, bt = 0; bb = 0; return; end
bt = 0; bb = 1e9;
for t = cfg.USEDNZ
    if cfg.XMAX(t+1) >= m
        c = cum(t+1, q+1) - cum(t+1, p+1);
        if c < bb, bb = c; bt = t; end
    end
end
end
