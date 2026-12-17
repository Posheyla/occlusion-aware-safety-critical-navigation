function dx = doubleIntegrator(x,u)

    x = x(:);
    u = u(:);

    dx = [
        x(3:4);
        u
    ];

end