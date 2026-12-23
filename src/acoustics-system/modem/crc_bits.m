function c = crc_bits(b,n)
%CRC_BITS  CRC-8 (polynomial 07) or CRC-16-CCITT (polynomial 1021, start value FFFF) of the bits b,
% most significant first.
if n==8
    poly = [0 0 0 0 0 1 1 1]; r = zeros(1,8);
else
    poly = [0 0 0 1 0 0 0 0 0 0 1 0 0 0 0 1]; r = ones(1,16);
end
for k = 1:numel(b), f = xor(r(1),b(k)); r = [r(2:end) 0]; if f, r = double(xor(r,poly)); end, end
c = r(:);
end
