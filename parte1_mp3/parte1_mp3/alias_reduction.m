function XR = alias_reduction(XR, types, dir)
% ALIAS_REDUCTION  Ocho mariposas por frontera (ec. 9). dir=+1 codificador, dir=-1 decodificador (transpuesta).
%   Solo se aplica a los granulos de bloque no corto (types ~= 2).
cfg = mp3_config(); types = types(:);
idx = find(types(1:size(XR,1)) ~= 2);
if isempty(idx), return; end
for sb = 1:31
    for i = 0:7
        lo = 18*sb - 1 - i + 1; up = 18*sb + i + 1;
        a = XR(idx, lo); b = XR(idx, up);
        XR(idx, lo) = a*cfg.CS(i+1) + dir*b*cfg.CA(i+1);
        XR(idx, up) = b*cfg.CS(i+1) - dir*a*cfg.CA(i+1);
    end
end
end
