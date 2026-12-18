function d=segmentField(sk,h)
% Distance [m] from grid centres to 8-neighbour skeleton links. h is m/cell.
% For integer query, projection onto an unscaled neighbour segment can only
% be at a vertex or at a diagonal midpoint. Use the double lattice for both.
arguments
    sk (:,:) logical
    h (1,1) double {mustBePositive,mustBeFinite}
end
[n,m]=size(sk);
if ~any(sk,'all'), d=inf(n,m);return;end
sites=false(2*n-1,2*m-1);sites(1:2:end,1:2:end)=sk;
sites(2:2:end,2:2:end)=(sk(1:end-1,1:end-1) & sk(2:end,2:end)) | ...
                         (sk(2:end,1:end-1) & sk(1:end-1,2:end));
[~,lab]=bwdist(sites);
[r,c]=ind2sub(size(sites),lab(1:2:end,1:2:end));
d=hypot(double(r)-(1:2:2*n-1)',double(c)-(1:2:2*m-1))*h/2;
end
