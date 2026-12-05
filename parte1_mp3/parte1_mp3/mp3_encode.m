function [mp3, stats, gdat, resv] = mp3_encode(x, bitrate, switching, usescfsi)
% MP3_ENCODE  Codificador MPEG-1 Layer III propio (mono, 44.1 kHz, CBR).
%   x: PCM en coma flotante, plena escala 1.0. bitrate en kbit/s. switching=false fuerza bloques largos.
%   usescfsi=true reutiliza factores de escala del granulo 0 en el granulo 1 (scfsi).
%   mp3: bytes del archivo (uint8 fila); stats: una fila por granulo (struct array);
%   gdat: ix, sf, ganancia y tablas por granulo; resv: reserva de bits (bytes) tras cada trama.
cfg = mp3_config(); if nargin < 3, switching = true; end
if nargin < 4, usescfsi = true; end
x = x(:); Cw = cfg.D/32;
xp = [x; zeros(1152+576, 1)];
Ssub = polyphase_analysis(xp, Cw);                                  % Problema 1
ng0 = floor(size(Ssub,1)/18);
if switching
    t = block_switch('types', block_switch('detect', xp)); types = t(1:ng0);
else
    types = zeros(ng0, 1);
end
XR = hybrid_mdct(Ssub, types);                                      % Problema 3
[smr, pe] = psymodel2(xp);                                          % Problema 2
ng = min(size(XR,1), size(smr,1)); st = mp3_stream('init', bitrate);
nf = floor(ng/2); gdat = cell(nf, 2); resv = zeros(nf, 1); stats = struct('f', {}, 'g', {}, 'bt', {}, 'bits', {}, 'target', {}, 'gg', {}, 'big_values', {}, 'nmr_over', {}, 'pe', {}, 'sf_max', {}, 'scfsi_saved', {});
for f = 0:nf-1
    [payload, avail] = mp3_stream('budget', st); meanb = 8*payload; R = 8*(avail - payload);
    gb = cell(1,2); gs = cell(1,2); used = 0;
    for g = 0:1
        gi = 2*f + g + 1; bt = types(gi);
        if bt == 2
            xr = XR(gi, cfg.IDXS).';                                % orden de trama: banda, ventana, frecuencia
            Eg = accumarray(cfg.SN_G, xr.^2, [39 1]);
            ss = block_switch('smr_short', smr(gi,:)); xmin = max(Eg./repelem(ss, 3), 1e-9);
        else
            xr = XR(gi, :).'; Eb = accumarray(cfg.BAND, xr.^2, [22 1]); xmin = max(Eb./smr(gi,:).', 1e-9);
        end
        remaining = 8*avail - used;
        if bt == 2, boost = 1.6; else, boost = 1.0; end
        wanted = min(max(pe(gi)*1.1*boost, 0.75*meanb/2), meanb/2 + 0.6*R/2);
        cap = remaining; if g == 0, cap = remaining - 0.5*meanb/2; end
        tgt = floor(max(200, min([wanted, 4095, cap])));
        [ix, sf, gg, sfc, noise] = quant_loops(xr, xmin, tgt, bt);  % Problema 4
        [bw, side] = granule_bits(ix, sf, gg, sfc, bt, false(21,1));
        gdat{f+1, g+1} = struct('ix', ix, 'sf', sf, 'gg', gg, 'sfc', sfc, 'bt', bt, 'table_select', side.table_select, 'r0', side.r0, 'r1', side.r1, 'big_values', side.big_values, 'c1sel', side.c1sel, 'p23', numel(bw));
        if numel(bw) > remaining, error('granulo excede bits disponibles'); end
        used = used + numel(bw); gb{g+1} = bw; gs{g+1} = side;
        stats(end+1) = struct('f', f, 'g', g, 'bt', bt, 'bits', numel(bw), 'target', tgt, 'gg', gg, 'big_values', side.big_values, ...
            'nmr_over', sum(noise > xmin), 'pe', pe(gi), 'sf_max', max(sf), 'scfsi_saved', 0); %#ok<AGROW>
    end
    if usescfsi && gdat{f+1,1}.bt ~= 2 && gdat{f+1,2}.bt ~= 2                % Problema 4e: scfsi
        GRP = {1:6, 7:11, 12:16, 17:21}; sf0 = gdat{f+1,1}.sf; sf1 = gdat{f+1,2}.sf; sc = zeros(1,4);
        for k = 1:4, sc(k) = all(sf0(GRP{k}) == sf1(GRP{k})); end
        if any(sc)
            skip = false(21,1); for k = find(sc), skip(GRP{k}) = true; end
            sfc2 = choose_masked(sf1, skip); old = numel(gb{2});
            [bw2, side2] = granule_bits(gdat{f+1,2}.ix, sf1, gdat{f+1,2}.gg, sfc2, gdat{f+1,2}.bt, skip);
            side2.scfsi = sc; gb{2} = bw2; gs{2} = side2; stats(end).bits = numel(bw2); stats(end).scfsi_saved = old - numel(bw2);
            gdat{f+1,2}.sfc = sfc2; gdat{f+1,2}.p23 = numel(bw2);
        end
    end
    st = mp3_stream('add', st, gb, gs);                             % Problema 5
    resv(f+1) = min(st.start - st.p_end, 511);
end
mp3 = mp3_stream('final', st);
end

function [bits, side] = granule_bits(ix, sf, gg, sfc, btype, skip)
cfg = mp3_config(); s1 = cfg.SLEN(sfc+1, 1); s2 = cfg.SLEN(sfc+1, 2);
sb = zeros(1, 0, 'uint8');
if btype == 2
    for b = 1:18, sb = [sb bitget(uint32(sf(b)), s1:-1:1)]; end %#ok<AGROW>
    for b = 19:36, sb = [sb bitget(uint32(sf(b)), s2:-1:1)]; end %#ok<AGROW>
else
    for b = 1:21
        if skip(b), continue; end
        if b <= 11, nb = s1; else, nb = s2; end
        sb = [sb bitget(uint32(sf(b)), nb:-1:1)]; %#ok<AGROW>
    end
end
ws = btype ~= 0;
plan = huff_plan(ix, [], ws); sp = huff_write(ix, plan);
bits = [sb sp];
side = struct('part2_3_length', numel(bits), 'big_values', plan.big_values, 'global_gain', gg, 'scalefac_compress', sfc, ...
    'table_select', plan.table_select, 'r0', plan.r0, 'r1', plan.r1, 'c1sel', plan.c1sel, 'block_type', btype);
end

function sfc = choose_masked(sf, skip)
% menor slen que codifica solo las bandas no compartidas (scfsi)
cfg = mp3_config();
a1 = sf(1:11); k1 = ~skip(1:11); a2 = sf(12:21); k2 = ~skip(12:21);
m1 = max([0; a1(k1)]); m2 = max([0; a2(k2)]); best = Inf; sfc = 0;
for i = 1:16
    s1 = cfg.SLEN(i,1); s2 = cfg.SLEN(i,2);
    if 2^s1 > m1 && 2^s2 > m2
        b = s1*sum(k1) + s2*sum(k2);
        if b < best, best = b; sfc = i-1; end
    end
end
end
