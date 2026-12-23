function s = hop_order(bands,n)
%HOP_ORDER  Sub-band of each of n symbols: the allowed sub-bands in turn, every other one first, so
% consecutive symbols are seldom in neighbouring sub-bands.
bands = sort(bands(:).'); o = [bands(1:2:end) bands(2:2:end)]; s = o(mod(0:n-1,numel(o))+1);
end
