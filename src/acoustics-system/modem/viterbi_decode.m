function b = viterbi_decode(L)
%VITERBI_DECODE  Soft-decision decoder for conv_encode. L: one value per coded bit, positive means 0.
% Returns the data bits.
persistent prev out
if isempty(prev)                % trellis: state = last six bits, newest in the most significant place
    prev = zeros(64,2); out = zeros(64,2,2); g = [1 1 1 1 0 0 1; 1 0 1 1 0 1 1];
    for s = 0:63, for old = 0:1
            ps = bitand(bitshift(s,1),63)+old; r = [bitget(s,6) bitget(ps,6:-1:1)];
            prev(s+1,old+1) = ps+1; out(s+1,old+1,:) = 1-2*mod(g*r.',2);
        end, end
end
L = reshape(L,2,[]).'; n = size(L,1); M = -inf(64,1); M(1) = 0; D = zeros(64,n,'uint8');
for k = 1:n
    m = M(prev)+out(:,:,1)*L(k,1)+out(:,:,2)*L(k,2); [M,D(:,k)] = max(m,[],2);
end
b = zeros(n,1); s = 1;
for k = n:-1:1, b(k) = bitget(s-1,6); s = prev(s,D(s,k)); end
b = b(1:n-6);
end
