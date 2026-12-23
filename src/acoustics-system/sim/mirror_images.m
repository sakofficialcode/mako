function [I,R] = mirror_images(src, pool, cs, cf, cw)
%MIRROR_IMAGES  Echoes of a box-shaped pool as mirror images of the source: two bounces up and down,
% one off each wall.
% src: position, pool: Lx, Ly, D (m), cs, cf, cw: reflection factors of the surface, the floor and the
% four walls.
% I: positions of the images, R: their reflection factors; the source itself is one of them, with
% factor 1.
I = zeros(0,3); R = zeros(0,1);
for mz = -2:2
    for sz = [1 -1]
        if sz>0
            ns = abs(mz); nf = abs(mz);
        elseif mz>=0
            ns = mz+1; nf = mz;
        else
            ns = -mz-1; nf = -mz;
        end
        x = [src(1); -src(1); 2*pool.Lx-src(1); src(1); src(1)];
        y = [src(2); src(2); src(2); -src(2); 2*pool.Ly-src(2)];
        z = sz*src(3)+2*mz*pool.D;
        I = [I; x y z*ones(5,1)]; R = [R; cs^ns*cf^nf*[1; cw(:)]]; %#ok<AGROW>
    end
end
end
