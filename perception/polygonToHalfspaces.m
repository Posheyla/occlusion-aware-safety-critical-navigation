function [A,b] = polygonToHalfspaces(vertices)

    %% Vertices: N x 2
    assert(size(vertices,2)==2, ...
        'Vertices must be N x 2.');

    n = size(vertices,1);

    assert(n >= 3, ...
        'At least three vertices required.');

    center = mean(vertices,1)';

    A = zeros(n,2);
    b = zeros(n,1);

    for i = 1:n

        j = mod(i,n)+1;

        p1 = vertices(i,:)';
        p2 = vertices(j,:)';

        %% Edge direction
        edge = p2-p1;

        %% Candidate outward normal
        normal = [edge(2);-edge(1)];

        normalNorm = norm(normal);

        assert(normalNorm > 1e-10, ...
            'Degenerate polygon edge.');

        normal = normal/normalNorm;

        %% Orient normal outward
        if normal'*(center-p1) > 0
            normal = -normal;
        end

        A(i,:) = normal';
        b(i) = normal'*p1;

    end

end