function tau = controller_core(q,qd,ref,p)
% MATLAB Function block implementation of A2 RUN-mode CT control.
% Numeric parameters FROM FILE; dimensions/arithmetic constants COMPUTED.
% q,qd,ref sampled externally at the A2 period; nominal RUN-mode guard.
tau=zeros(4,1);
lo=p(28:31); hi=p(32:35);
if any(~isfinite([q;qd;ref])) || any(q<lo) || any(q>hi) || ...
        any(abs(qd)>p(36:39)) || any(ref(1:4)<lo) || ...
        any(ref(1:4)>hi) || any(abs(ref(5:8))>p(36:39)) || ...
        any(abs(ref(9:12))>p(40:43))
    return
end
[M,b]=arm4_terms(q,qd,p);
v=ref(9:12)+p(22)*(ref(1:4)-q)+p(23)*(ref(5:8)-qd);
raw=M*v+b;
tau=min(max(raw,-p(24:27)),p(24:27));
end
