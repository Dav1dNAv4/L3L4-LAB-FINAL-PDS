function bits = huff_write(ix, plan)
% HUFF_WRITE  Escribe la parte 3 (pares big_values con linbits y signos, luego cuadruplas count1).
cfg = mp3_config(); ix = ix(:).';
buf = zeros(1, 16384, 'uint8'); n = 0;
bv = plan.big_values; ts = plan.table_select;
if plan.ws, p0 = min(18, bv); p1 = bv;
else, p0 = min(floor(cfg.SFB_L(plan.r0+2)/2), bv); p1 = min(floor(cfg.SFB_L(plan.r0+plan.r1+3)/2), bv); end
ranges = [0 p0 ts(1); p0 p1 ts(2); p1 bv ts(3)];
for r = 1:3
    p = ranges(r,1); q = ranges(r,2); t = ranges(r,3); lin = cfg.LIN(t+1);
    if t == 0, continue; end
    hl = cfg.HL{t+1}; hc = cfg.HC{t+1};
    for i = p:q-1
        x = ix(2*i+1); y = ix(2*i+2); ax = abs(x); ay = abs(y);
        if lin > 0, cx = min(ax, 15); cy = min(ay, 15); else, cx = ax; cy = ay; end
        [buf, n] = put(buf, n, hc(cx+1, cy+1), hl(cx+1, cy+1));
        if lin > 0 && ax >= 15, [buf, n] = put(buf, n, ax-15, lin); end
        if ax > 0, [buf, n] = put(buf, n, x < 0, 1); end
        if lin > 0 && ay >= 15, [buf, n] = put(buf, n, ay-15, lin); end
        if ay > 0, [buf, n] = put(buf, n, y < 0, 1); end
    end
end
c = plan.c1sel; base = 2*bv;
for k = 0:plan.count1-1
    v = ix(base+4*k+1 : base+4*k+4); idx = 8*abs(v(1)) + 4*abs(v(2)) + 2*abs(v(3)) + abs(v(4));
    [buf, n] = put(buf, n, cfg.QHC{c+1}(idx+1), cfg.QHL{c+1}(idx+1));
    for j = 1:4, if v(j) ~= 0, [buf, n] = put(buf, n, v(j) < 0, 1); end, end
end
bits = buf(1:n);
end

function [buf, n] = put(buf, n, val, nb)
if nb > 0
    buf(n+1:n+nb) = bitget(uint32(val), nb:-1:1);
    n = n + nb;
end
end
