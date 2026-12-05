function varargout = block_switch(op, varargin)
% BLOCK_SWITCH  Decision de conmutacion de ventanas.
%   short = block_switch('detect', x)      granulos que contienen un ataque (detector de energia por subbloques de 96)
%   types = block_switch('types', short)   secuencia legal 0 normal, 1 inicio, 2 corto, 3 parada
%   s13   = block_switch('smr_short', smr22) mapea la SMR de 22 bandas largas a 13 bandas cortas
cfg = mp3_config();
switch op
    case 'detect'
        x = varargin{1}(:); thr = 10.0; fl = 1e-7; L = 96; nb = floor(numel(x)/L);
        hp = [x(1); diff(x)];
        e = sum(reshape(hp(1:nb*L), L, nb).^2, 1);
        att = false(1, nb);
        for j = 3:nb-1
            base = max(mean(e(j-2:j)), fl);
            att(j+1) = e(j+1) > thr*base && e(j+1) > 50*fl;
        end
        ng = floor(numel(x)/576) + 2; short = false(ng, 1);
        for g = 1:ng-1
            lo = max(0, floor((576*g - 608)/L)); hi = min(nb, floor((576*g + 160)/L) + 1);
            short(g+1) = any(att(lo+1:hi));
        end
        varargout{1} = short;
    case 'types'
        sh = varargin{1}(:); ng = numel(sh);
        for g = 2:ng-1
            if ~sh(g) && sh(g-1) && sh(g+1), sh(g) = true; end
        end
        t = zeros(ng, 1);
        for g = 1:ng
            if sh(g), t(g) = 2;
            elseif g < ng && sh(g+1), t(g) = 1;
            elseif g > 1 && sh(g-1), t(g) = 3; end
        end
        t(1) = 0;
        varargout{1} = t;
    case 'smr_short'
        smr = varargin{1}(:); out = zeros(13, 1);
        sfs = cfg.SFB_S*22050/192; sfl = cfg.SFB_L*22050/576;
        for s = 1:13
            lo = sfs(s); hi = sfs(s+1);
            idx = find(sfl(2:23) > lo & sfl(1:22) < hi);
            out(s) = exp(mean(log(smr(idx))));
        end
        varargout{1} = out;
end
end
