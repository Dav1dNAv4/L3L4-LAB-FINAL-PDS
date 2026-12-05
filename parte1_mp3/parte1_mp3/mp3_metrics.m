function varargout = mp3_metrics(op, varargin)
% MP3_METRICS  SNR global, SNR segmentada, NMR media y alineacion temporal.
%   d = mp3_metrics('align', x, y)   retardo (muestras) por correlacion
%   s = mp3_metrics('snr', a, b)     SNR en dB;  s = mp3_metrics('segsnr', a, b)
%   [nmr, frac] = mp3_metrics('nmr', x, y, d)  NMR media por granulo y banda sfb (dB) y fraccion de granulos sobre la mascara
switch op
    case 'align'
        x = varargin{1}(:); y = varargin{2}(:); best = Inf; bd = 0;
        for d = 900:1299
            n = numel(x) - d - 3000; if n < 2000, break; end
            a = x(1501:1500+n); b = y(1501+d:1500+d+n);
            g = (a.'*b)/(a.'*a + 1e-30); e = norm(b - g*a)/(norm(b) + 1e-30);
            if e < best, best = e; bd = d; end
        end
        varargout{1} = bd;
    case 'snr'
        a = varargin{1}(:); b = varargin{2}(:);
        varargout{1} = 10*log10(sum(a.^2)/(sum((a-b).^2) + 1e-30));
    case 'segsnr'
        a = varargin{1}(:); b = varargin{2}(:); L = 1152; n = floor(numel(a)/L); s = [];
        for i = 0:n-1
            aa = a(i*L+1:(i+1)*L); bb = b(i*L+1:(i+1)*L); pa = sum(aa.^2);
            if pa < 1e-9, continue; end
            s(end+1) = min(max(10*log10(pa/max(sum((aa-bb).^2), 1e-20)), -10), 60); %#ok<AGROW>
        end
        varargout{1} = mean(s);
    case 'nmr'
        x = varargin{1}(:); y = varargin{2}(:); d = varargin{3}; cfg = mp3_config();
        n = numel(x) - d - 2000; xa = x(1001:1000+n); ya = y(1001+d:1000+d+n); Cw = cfg.D/32;
        X = spec(xa, Cw); N = spec(xa - ya, Cw);
        smr = psymodel2([xa; zeros(1152,1)]);
        g = min([size(X,1), size(N,1), size(smr,1)]); vals = [];
        for i = 3:g-2
            Ex = accumarray(cfg.BAND, X(i,:).'.^2, [22 1]); En = accumarray(cfg.BAND, N(i,:).'.^2, [22 1]);
            mask = max(Ex./smr(i,:).', 1e-14); v = 10*log10(max(En, 1e-14)./mask);
            if max(Ex) > 0, sel = Ex > 1e-8*max(Ex); else, sel = true(22,1); end
            if any(Ex > 1e-8*max(max(Ex), 1e-30)), vals(end+1) = mean(v(sel)); else, vals(end+1) = 0; end %#ok<AGROW>
        end
        varargout{1} = mean(vals); varargout{2} = mean(vals > 0);
end
end

function X = spec(sig, Cw)
sig = [sig(:); zeros(1152,1)];
S = polyphase_analysis(sig, Cw);
X = hybrid_mdct(S, zeros(ceil(numel(sig)/576)+2, 1));
end
