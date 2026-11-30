function [Gz_lin] = etapa2_linear(Gz_apx)
% ETAPA2_LINEAR - Linearizacao da altitude do Parrot Mambo em voo pairado.
% Pessoa 2.
% Entrada da planta: variacao da forca total em z (N), eixo do corpo.
% Saida da planta: variacao da posicao z no referencial NED (m).
% Como a forca em z do corpo e o z do NED sao ambos negativos para cima,
% o ganho G = z/Fz e positivo e igual a 1/m.
% Requer Simulink Control Design e o projeto Parrot aberto
% (o projeto carrega as variaveis do modelo, como Vehicle e Estimator).
%
% Entrada: Gz_apx (etapa 1), usada so na comparacao.
% Saida: Gz_lin (transferencia linearizada, elemento (3,3)).

    %% 1. Modelo e pontos de linearizacao
    % Linearizamos so o airframe (a planta). O modelo completo inclui a
    % camera e estoura o limite de memoria da Jacobiana.
    mdl = 'nonlinearAirframe';
    load_system(mdl);

    io = getlinio(mdl);   % pontos gravados no modelo
    if isempty(io)        % se nao estiverem, recria
        % Monta o vetor de uma vez. Indexar (io(1) = ...) falha quando
        % getlinio devolve [] do tipo double: nao se atribui um objeto
        % linearize.IOPoint dentro de um array de double.
        io = [ linio([mdl '/Nonlinear/AC model/Motor Forces and Torques'], ...
                   1, 'input'), ...                       % Motor Forces
               linio([mdl '/Nonlinear/6DOF (Quaternion)'], ...
                   2, 'output') ];                        % X_e (posicao NED)
    end

    %% 2. Ponto de equilibrio (voo pairado)
    % Velocidades, angulos e taxas de giro nulos (init.vb, init.euler,
    % init.angRates = 0), massa 0.063 kg e empuxo total = m*g.
    m = 0.063;  g = 9.81;
    t_snap = 0;   % instante do snapshot: condicoes iniciais = hover
    fprintf('\n========== ETAPA 2 - LINEARIZACAO ==========\n');
    fprintf('Ponto de equilibrio: voo pairado\n');
    fprintf('  velocidades, angulos e taxas de giro = 0\n');
    fprintf('  empuxo total = m*g = %.4f N (%.4f N por motor)\n', m*g, m*g/4);
    fprintf('Linearizacao em t = %.3f s\n', t_snap);

    %% 3. Linearizacao e escolha do elemento (z, Fz)
    sys = linearize(mdl, io, t_snap);
    fprintf('Sistema linearizado: %d saidas, %d entradas, %d estados\n', ...
        size(sys, 1), size(sys, 2), order(sys));

    Gz_lin = minreal(tf(sys(3, 3)), 1e-6);   % Fz -> z
    Gz_lin.InputName  = 'Fz (N)';
    Gz_lin.OutputName = 'z (m)';

    %% 4. Verificacoes de ganho e sinal
    s = tf('s');
    Kz_lin = dcgain(minreal(Gz_lin * s^2, 1e-6));   % lim s^2*G
    fprintf('Ganho equivalente (lim s^2*G): %.4f kg^-1 (esperado 1/m = %.4f)\n', ...
        Kz_lin, 1/m);
    if Kz_lin <= 0
        warning('etapa2_linear:Sinal', ...
            'Ganho nao positivo: verifique o sinal da entrada e da saida.');
    elseif abs(Kz_lin - 1/m) / (1/m) > 1e-3
        warning('etapa2_linear:Ganho', ...
            'Ganho linearizado difere de 1/m em mais de 0.1%%.');
    end

    %% 5. Polos, zeros e ganho DC
    p = pole(Gz_lin);
    z = zero(Gz_lin);
    fprintf('Polos de Gz_lin:\n');
    for k = 1:numel(p)
        fprintf('  p%d = %.4f %+.4fj\n', k, real(p(k)), imag(p(k)));
    end
    if isempty(z)
        fprintf('Zeros de Gz_lin: nenhum\n');
    else
        fprintf('Zeros de Gz_lin:\n');
        for k = 1:numel(z)
            fprintf('  z%d = %.4f %+.4fj\n', k, real(z(k)), imag(z(k)));
        end
    end
    fprintf('Ganho DC de Gz_lin: %g (dois integradores: infinito)\n', ...
        dcgain(Gz_lin));
    disp('Gz_lin ='); disp(Gz_lin);

    %% 6. Comparacao grafica com Gz_apx
    t = (0:0.001:0.5)';
    y_lin = step(Gz_lin, t);
    y_apx = step(Gz_apx, t);

    figure('Name', 'Etapa 2 - Degrau');
    plot(t, y_lin, 'LineWidth', 1.5); hold on;
    plot(t, y_apx, '--', 'LineWidth', 1.5); hold off;
    grid on;
    title('Etapa 2 - Degrau de empuxo: linearizado x aproximado');
    xlabel('Tempo (s)');
    ylabel('Variacao de altitude (m)');
    legend('Gz\_lin (linearizado)', 'Gz\_apx (aproximado)', 'Location', 'best');

    figure('Name', 'Etapa 2 - Bode');
    w = logspace(-1, 4, 600);
    [mag_l, ph_l] = bode(Gz_lin, w);
    [mag_a, ph_a] = bode(Gz_apx, w);
    subplot(2, 1, 1);
    semilogx(w, 20*log10(squeeze(mag_l)), 'LineWidth', 1.5); hold on;
    semilogx(w, 20*log10(squeeze(mag_a)), '--', 'LineWidth', 1.5); hold off;
    grid on;
    title('Etapa 2 - Bode: linearizado x aproximado');
    ylabel('Magnitude (dB)');
    legend('Gz\_lin (linearizado)', 'Gz\_apx (aproximado)', 'Location', 'best');
    subplot(2, 1, 2);
    semilogx(w, squeeze(ph_l), 'LineWidth', 1.5); hold on;
    semilogx(w, squeeze(ph_a), '--', 'LineWidth', 1.5); hold off;
    grid on;
    xlabel('Frequencia (rad/s)');
    ylabel('Fase (graus)');
    legend('Gz\_lin (linearizado)', 'Gz\_apx (aproximado)', 'Location', 'best');
end
