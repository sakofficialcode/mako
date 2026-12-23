function g = cylinder_scatter(P,f,u,a,c)
%CYLINDER_SCATTER  What each hydrophone hears divided by what it would hear alone (complex, e^{+jwt}).
% Exact multiple scattering between solid upright cylinders of radius a: a 2-D multipole method that
% uses the horizontal
% part of each wave, k cos(elevation). P: N x 2 or N x 3 hydrophone positions, u: n x 3 (or n x 2)
% unit vectors towards
% the source, f: frequency in Hz. Returns n x N.
MM = 5; m = -MM:MM; K = numel(m); P = P(:,1:2) - mean(P(:,1:2),1); N = size(P,1); n = size(u,1);
s = max(hypot(u(:,1),u(:,2)),.02); k = 2*pi*f/c*s; th = atan2(u(:,2),u(:,1));
t = -djm(m,k*a)./dhm(m,k*a);                              % n x K, solid cylinder
g = zeros(n,N);
[mr,mc] = ndgrid(m,m); d = mc-mr;                          % order difference, column minus row
for i = 1:n
    A = eye(N*K); b = zeros(N*K,1);
    for j = 1:N
        J = (j-1)*K+(1:K);
        b(J) = exp(-1j*k(i)*([cos(th(i)) sin(th(i))]*P(j,:).')) .* (-1j).^m .* exp(-1j*m*th(i));
        for l = [1:j-1 j+1:N]
            v = P(j,:)-P(l,:); R = hypot(v(1),v(2)); al = atan2(v(2),v(1));
            A(J,(l-1)*K+(1:K)) = -besselh(d,1,k(i)*R).*exp(1j*d*al).*t(i,:);
        end
    end
    x = A\b; g(i,:) = conj(x(MM+1:K:end)./b(MM+1:K:end)).';
end
end

% derivatives of the Bessel and Hankel functions; m: 1 x K orders, x: n x 1 arguments, result: n x K
function y = djm(m,x), [M,X] = meshgrid(m,x); y = (besselj(M-1,X)-besselj(M+1,X))/2; end

function y = dhm(m,x), [M,X] = meshgrid(m,x); y = (besselh(M-1,1,X)-besselh(M+1,1,X))/2; end
