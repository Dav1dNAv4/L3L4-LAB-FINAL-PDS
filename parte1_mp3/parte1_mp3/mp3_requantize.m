function xr = mp3_requantize(ix, sf, gg, bt)
% MP3_REQUANTIZE  Recuantificacion del decodificador, ec. (10):
%   xr = sgn(is) |is|^(4/3) 2^((gg-210)/4) 2^(-sf/2)   (scalefac_scale = 0, preflag = 0)
%   Para bloques cortos reordena de (banda, ventana, frecuencia) al diseno sb*18+w*6+i. Devuelve fila 1x576.
cfg = mp3_config();
v = sign(ix(:)).*abs(ix(:)).^(4/3) * 2^((gg-210)/4);
if bt == 2
    sfx = [sf(:); zeros(3,1)]; v = v .* 2.^(-0.5*sfx(cfg.SN_G));
    xr = zeros(1, 576); xr(cfg.IDXS) = v;
else
    sfx = [sf(:); 0]; xr = (v .* 2.^(-0.5*sfx(cfg.BAND))).';
end
end
