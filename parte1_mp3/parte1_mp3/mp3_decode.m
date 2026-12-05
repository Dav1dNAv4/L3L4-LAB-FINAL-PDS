function [y, info] = mp3_decode(data, tolerant)
% MP3_DECODE  Decodificador propio (mono, 44.1 kHz): sincronia, info lateral, factores de escala (con scfsi), Huffman,
%   recuantificacion (10), reordenamiento de bloques cortos, alias, IMDCT, inversion de frecuencia y sintesis.
%   tolerant=true: un granulo con codigo invalido se silencia y se cuenta en info.errores (para el Problema 5d).
cfg = mp3_config(); data = mp3_strip_id3(data); if nargin < 2, tolerant = false; end
[XR, types, info] = decode_spectra(data, cfg, tolerant);
S = hybrid_imdct(XR, types);
y = polyphase_synthesis(S, cfg.D);
end

function [XR, types, info] = decode_spectra(data, cfg, tolerant)
pos = 1; n = numel(data); main = zeros(1, 0, 'uint8'); XR = zeros(0, 576); types = zeros(0, 1);
info = struct('tramas', 0, 'errores', 0);
GRP = [1*ones(1,6) 2*ones(1,5) 3*ones(1,5) 4*ones(1,5)];        % grupos de scfsi sobre las 21 bandas
while pos + 3 <= n
    if data(pos) ~= 255 || bitand(data(pos+1), 240) ~= 240
        if size(XR,1) > 0, warning('bytes sobrantes tras la ultima trama (%d)', n-pos+1); break; end
        error('sincronia perdida en %d', pos-1);
    end
    bi = bitshift(data(pos+2), -4); pad = bitand(bitshift(data(pos+2), -1), 1);
    br = cfg.BRS(bi); fb = floor(144000*br/44100) + double(pad);
    if pos + fb - 1 > n, break; end                                % trama incompleta al final
    sb = bytes2bits(data(pos+4:pos+20)); q = 0;
    [mdb, q] = rdb(sb, q, 9); q = q + 5;                           % main_data_begin, private(5)
    scfsi = double(sb(q+1:q+4)); q = q + 4;
    sides = cell(1, 2);
    for g = 1:2
        s = struct(); [s.p23, q] = rdb(sb, q, 12); [s.big_values, q] = rdb(sb, q, 9); [s.gg, q] = rdb(sb, q, 8); [s.sfc, q] = rdb(sb, q, 4);
        [ws, q] = rdb(sb, q, 1); s.bt = 0; s.ws = ws == 1;
        if ws
            [s.bt, q] = rdb(sb, q, 2); [mixed, q] = rdb(sb, q, 1); if mixed, error('bloques mixtos no soportados'); end
            [t1, q] = rdb(sb, q, 5); [t2, q] = rdb(sb, q, 5); s.table_select = [t1 t2 0]; s.r0 = 0; s.r1 = 0; q = q + 9;
        else
            [t1, q] = rdb(sb, q, 5); [t2, q] = rdb(sb, q, 5); [t3, q] = rdb(sb, q, 5); s.table_select = [t1 t2 t3];
            [s.r0, q] = rdb(sb, q, 4); [s.r1, q] = rdb(sb, q, 3);
        end
        q = q + 2; [s.c1sel, q] = rdb(sb, q, 1);                    % preflag, scalefac_scale, count1table
        sides{g} = s;
    end
    payload = data(pos+21:pos+fb-1);
    if mdb > numel(main), error('main_data_begin mayor que la reserva disponible'); end
    buf = [main(numel(main)-mdb+1:end) payload];
    bits = bytes2bits(buf); p = 0; sfprev = zeros(21, 1);
    for g = 1:2
        s = sides{g}; start = p; s1 = cfg.SLEN(s.sfc+1, 1); s2 = cfg.SLEN(s.sfc+1, 2);
        try
            if s.bt == 2
                sf = zeros(36, 1);
                for b = 1:18, [sf(b), p] = rdb(bits, p, s1); end
                for b = 19:36, [sf(b), p] = rdb(bits, p, s2); end
            else
                sf = zeros(21, 1);
                for b = 1:21
                    if g == 2 && scfsi(GRP(b)), sf(b) = sfprev(b);
                    elseif b <= 11, [sf(b), p] = rdb(bits, p, s1);
                    else, [sf(b), p] = rdb(bits, p, s2); end
                end
                sfprev = sf;
            end
            [ix, p] = huff_read(bits, p, s, start + s.p23);
            xr = mp3_requantize(ix, sf, s.gg, s.bt);
        catch err
            if ~tolerant, rethrow(err); end
            xr = zeros(1, 576); info.errores = info.errores + 1;
        end
        p = start + s.p23;
        XR(end+1, :) = xr; types(end+1, 1) = s.bt; %#ok<AGROW>
    end
    main = [main payload]; if numel(main) > 4096, main = main(end-4095:end); end
    pos = pos + fb; info.tramas = info.tramas + 1;
end
end

function [v, p] = rdb(bits, p, nb)
v = 0; for k = 1:nb, v = v*2 + double(bits(p+k)); end
p = p + nb;
end

function bits = bytes2bits(b)
b = uint8(b(:)); bits = reshape(bitget(repmat(b, 1, 8), repmat(8:-1:1, numel(b), 1)).', 1, []);
end
