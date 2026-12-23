function c = conv_encode(b)
%CONV_ENCODE  Rate 1/2, constraint length 7 (generators 171, 133 octal), six zero bits appended. b and
% c: column vectors of 0/1.
b = [b(:); zeros(6,1)]; g = [1 1 1 1 0 0 1; 1 0 1 1 0 1 1]; s = zeros(1,6); c = zeros(2*numel(b),1);
for k = 1:numel(b), r = [b(k) s]; c(2*k-1:2*k) = mod(g*r.',2); s = r(1:6); end
end
