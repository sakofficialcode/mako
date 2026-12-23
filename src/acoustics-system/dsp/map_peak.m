function [az,el] = map_peak(A,c)
%MAP_PEAK  7. Highest point of a (summed, sharpened) direction map, refined with a parabola along each
% axis. Degrees; el is below the horizontal.
[~,j] = max(A(:)); [m,n] = ind2sub(size(A),j); u = [0 0]; ix = [m n];
for d = 1:2
    a = ix; b = ix; a(d) = a(d)-1; b(d) = b(d)+1; l = val(A,a,c); r = val(A,b,c);
    if l<0, l = r; end
    if r<0, r = l; end
    den = 2*(2*A(m,n)-l-r); g = 0; if den>0, g = min(.5,max(-.5,(r-l)/den)); end
    u(d) = (ix(d)-21+g)*.05;
end
az = atan2d(u(2),u(1)); el = acosd(min(1,hypot(u(1),u(2))));
end

function v = val(A,i,c)
if all(i>=1 & i<=41) && c.ok(i(1),i(2)), v = A(i(1),i(2)); else, v = -1; end
end
