function p = interleaver(n)
%INTERLEAVER  Position in the air of coded bit i (1-based): steps of about 0.618 n, so neighbouring
% coded bits travel far apart.
q = round(.618*n); while gcd(q,n)~=1, q = q+1; end
p = mod((0:n-1)*q,n)+1;
end
