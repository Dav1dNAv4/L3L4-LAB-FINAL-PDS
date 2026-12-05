function varargout = mp3_stream(op, st, varargin)
% MP3_STREAM  Formateo del flujo: cabecera, informacion lateral, tramas y reserva de bits (main_data_begin).
%   st = mp3_stream('init', bitrate); [payload, avail] = mp3_stream('budget', st);
%   st = mp3_stream('add', st, {bits1, bits2}, {side1, side2}); bytes = mp3_stream('final', st).
cfg = mp3_config();
switch op
    case 'init'
        s.br = st; s.base = 144000*st/44100; s.f = 0; s.start = 0; s.p_end = 0;
        s.main = zeros(1, 0, 'uint8'); s.frames = {};
        varargout{1} = s;
    case 'budget'
        payload = frame_bytes(st) - 21; p0 = max(st.p_end, st.start - 511);
        varargout{1} = payload; varargout{2} = st.start + payload - p0;
    case 'add'
        grbits = varargin{1}; grsides = varargin{2};
        fb = frame_bytes(st); payload = fb - 21;
        data = bits2bytes([grbits{1} grbits{2}]); L = numel(data);
        p = max(st.p_end, st.start - 511);
        if p + L > st.start + payload, error('trama excede el espacio (reserva insuficiente)'); end
        if numel(st.main) < st.start + payload, st.main(st.start + payload) = 0; end
        st.main(p+1:p+L) = data;
        pad = double(fb > floor(st.base));
        hdr = bits2bytes(header_bits(cfg, st.br, pad));
        sideb = bits2bytes(side_info_bits(st.start - p, grsides));
        st.frames{end+1} = struct('hs', [hdr sideb], 'start', st.start, 'payload', payload);
        st.p_end = p + L; st.start = st.start + payload; st.f = st.f + 1;
        varargout{1} = st;
    case 'final'
        out = zeros(1, 0, 'uint8');
        for k = 1:numel(st.frames)
            fr = st.frames{k};
            out = [out fr.hs st.main(fr.start+1 : fr.start+fr.payload)]; %#ok<AGROW>
        end
        varargout{1} = out;
end
end

function fb = frame_bytes(st)
fb = floor(st.base*(st.f+1)) - floor(st.base*st.f);
end

function b = bits2bytes(bits)
bits = bits(:).'; pad = mod(-numel(bits), 8); bits = [bits zeros(1, pad)];
b = uint8(reshape(double(bits), 8, []).' * 2.^(7:-1:0).');
b = b(:).';
end

function bits = header_bits(cfg, br, pad)
idx = find(cfg.BRS == br, 1);
bits = [dec2vec(4095,12) 1 dec2vec(1,2) 1 dec2vec(idx,4) dec2vec(0,2) pad 0 dec2vec(3,2) dec2vec(0,2) 0 1 dec2vec(0,2)];
end

function bits = side_info_bits(mdb, grs)
scf = zeros(1,4); if isfield(grs{2}, 'scfsi'), scf = grs{2}.scfsi; end
bits = [dec2vec(mdb,9) dec2vec(0,5) scf];
for k = 1:2
    g = grs{k};
    bits = [bits dec2vec(g.part2_3_length,12) dec2vec(g.big_values,9) dec2vec(g.global_gain,8) dec2vec(g.scalefac_compress,4)]; %#ok<AGROW>
    if g.block_type == 0
        bits = [bits 0 dec2vec(g.table_select(1),5) dec2vec(g.table_select(2),5) dec2vec(g.table_select(3),5) dec2vec(g.r0,4) dec2vec(g.r1,3)]; %#ok<AGROW>
    else
        bits = [bits 1 dec2vec(g.block_type,2) 0 dec2vec(g.table_select(1),5) dec2vec(g.table_select(2),5) zeros(1,9)]; %#ok<AGROW>
    end
    bits = [bits 0 0 g.c1sel]; %#ok<AGROW>
end
end

function v = dec2vec(val, nb)
v = double(bitget(uint32(val), nb:-1:1));
end
