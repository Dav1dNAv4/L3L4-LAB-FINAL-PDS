function [smr, pe, dbg] = psymodel2(x)
% PSYMODEL2  Modelo psicoacustico propio de tipo II simplificado (no normativo).
%   FFT de 1024 puntos (Hann) centrada en cada granulo, impredictibilidad c por linea, particiones de ~1/3 de Bark,
%   dispersion, indice de tonalidad, SNR requerida, umbral con piso absoluto y paso a bandas sfb.
%   smr(g,22): relacion senal a mascara por banda; pe(g): entropia perceptual aproximada.
cfg = mp3_config(); x = x(:); ng = floor(numel(x)/576);
xp = [zeros(2048,1); x; zeros(2048,1)];
starts = 576*(0:ng-1) - 240 - 512 + 2048;
F = zeros(513, ng);
for g = 1:ng
    fr = xp(starts(g)+1 : starts(g)+1024) .* cfg.HANN;
    Y = fft(fr); F(:, g) = Y(1:513);
end
e = abs(F).^2 + 1e-9; r = abs(F); ph = angle(F);
smr = zeros(ng, 22); pe = zeros(ng, 1);
dbg.e = e; dbg.c = zeros(513, ng); dbg.tb = zeros(cfg.NP, ng); dbg.nb = zeros(cfg.NP, ng); dbg.eb = zeros(cfg.NP, ng); dbg.nbl = zeros(513, ng); dbg.pe_std = zeros(ng,1);
for g = 1:ng
    if g >= 3
        rp = 2*r(:,g-1) - r(:,g-2); pp = 2*ph(:,g-1) - ph(:,g-2);
        num = hypot(r(:,g).*cos(ph(:,g)) - rp.*cos(pp), r(:,g).*sin(ph(:,g)) - rp.*sin(pp));
        c = num ./ (r(:,g) + abs(rp) + 1e-9);
    else
        c = 0.5*ones(513, 1);
    end
    eb = accumarray(cfg.PART, e(:,g)); cw = accumarray(cfg.PART, c.*e(:,g));
    ecb = (cfg.SPREAD*eb).*cfg.RNORM; ctb = (cfg.SPREAD*cw).*cfg.RNORM;
    tb = min(max(-0.299 - 0.43*log(max(ctb,1e-12)./max(ecb,1e-12)), 0), 1);
    snr = tb*18.0 + (1-tb)*6.0;
    nb = max(ecb.*10.^(-snr/10), cfg.ATH_P);
    nbl = (nb./cfg.PLEN); nbl = nbl(cfg.PART);
    dbg.c(:,g) = c; dbg.tb(:,g) = tb; dbg.nb(:,g) = nb; dbg.eb(:,g) = eb; dbg.nbl(:,g) = nbl;
    dbg.pe_std(g) = -sum(cfg.PLEN .* min(0, log((nb+1)./(eb+1))));
    cum_e = [0; cumsum(e(:,g))]; cum_n = [0; cumsum(nbl)];
    E = cum_e(cfg.KHI+1) - cum_e(cfg.KLO+1); N = cum_n(cfg.KHI+1) - cum_n(cfg.KLO+1);
    smr(g, :) = max(E./N, 1e-3).';
    pe(g) = sum(cfg.WIDTH .* log2(1 + sqrt(smr(g,:).')));
end
end
