function [ix, pos] = huff_read(bits, pos, side, endpos)
% HUFF_READ  Decodifica la parte 3 de un granulo. pos = numero de bits ya consumidos de 'bits'.
cfg = mp3_config(); ix = zeros(1, 576); bv = side.big_values; ts = side.table_select;
if side.ws, p0 = min(18, bv); p1 = bv;
else, p0 = min(floor(cfg.SFB_L(side.r0+2)/2), bv); p1 = min(floor(cfg.SFB_L(side.r0+side.r1+3)/2), bv); end
ranges = [0 p0 ts(1); p0 p1 ts(2); p1 bv ts(3)];
for r = 1:3
    p = ranges(r,1); q = ranges(r,2); t = ranges(r,3); lin = cfg.LIN(t+1);
    if t == 0, continue; end
    mp = cfg.DEC{t+1}; maxl = max(cfg.HL{t+1}(:));
    for i = p:q-1
        code = 0; ln = 0;
        while true
            pos = pos + 1; code = code*2 + double(bits(pos)); ln = ln + 1;
            key = ln*2^21 + code;
            if isKey(mp, key), v = mp(key); break; end
            if ln > maxl, error('codigo Huffman invalido'); end
        end
        x = floor(v/1000); y = mod(v, 1000);
        if lin > 0 && x == 15, [lv, pos] = rd(bits, pos, lin); x = x + lv; end
        if x > 0, pos = pos + 1; if bits(pos) == 1, x = -x; end, end
        if lin > 0 && y == 15, [lv, pos] = rd(bits, pos, lin); y = y + lv; end
        if y > 0, pos = pos + 1; if bits(pos) == 1, y = -y; end, end
        ix(2*i+1) = x; ix(2*i+2) = y;
    end
end
dq = cfg.QDEC{side.c1sel+1}; p = 2*bv;
while pos < endpos && p + 4 <= 576
    code = 0; ln = 0;
    while true
        pos = pos + 1; code = code*2 + double(bits(pos)); ln = ln + 1;
        key = ln*64 + code;
        if isKey(dq, key), idx = dq(key); break; end
        if ln > 6, error('codigo count1 invalido'); end
    end
    for j = 1:4
        bit = bitget(idx, 5-j);
        if bit, pos = pos + 1; if bits(pos) == 1, bit = -1; end, end
        ix(p+j) = bit;
    end
    p = p + 4;
end
end

function [v, pos] = rd(bits, pos, n)
v = 0;
for k = 1:n, v = v*2 + double(bits(pos+k)); end
pos = pos + n;
end
