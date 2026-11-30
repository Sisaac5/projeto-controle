function [zeta, sigma] = etapa3_planta(G)
% ETAPA3_PLANTA - Analise da planta e regiao de projeto (lugar das raizes).
% Pessoa 3 - Sistemas e Controle de Automacao.
%
% Mostra por que o controle proporcional nao atende as especificacoes,
% converte os requisitos de desempenho na regiao do plano s onde os polos
% de malha fechada devem ficar, e analisa como a defasagem do atuador
% (tau_m) e o atraso do sensor (Td) limitam o ganho utilizavel.
%
% Uso:
%   [zeta, sigma] = etapa3_planta(G)   % G = planta escolhida pelo grupo
%   [zeta, sigma] = etapa3_planta()    % usa a planta provisoria do PDF
%
% Entrada:
%   G - planta de malha aberta (tf ou ss). Se tiver atraso interno
%       (IODelay), e aproximado por Pade de ordem 2 para permitir rlocus.
%
% Saidas:
%   zeta  - amortecimento minimo exigido por Mp <= 10%
%   sigma - parte real maxima (|Re(s)| minimo) exigida por ts <= 2 s
%
% Especificacoes (enunciado, degrau unitario):
%   Mp <= 10%, ts <= 2 s, ess ~ 0.
%
% Requer Control System Toolbox.

    %% 0. Entrada
    if nargin < 1 || isempty(G)
        % Planta provisoria da secao 9 do PDF do grupo.
        s = tf('s');
        Kz_p = 1/0.063; tau_m_p = 0.072; Td_p = 0.005;
        G = Kz_p/(s^2*(tau_m_p*s+1)) * pade(tf(1, 1, 'IODelay', Td_p), 2);
        warning('etapa3_planta:PlantaProvisoria', ...
            ['Nenhuma planta fornecida: usando a planta provisoria ' ...
             '(Kz=15.873, tau_m=0.072, Td=0.005). Trocar pela planta ' ...
             'definitiva do grupo (Gz_lin ou Gz_apx).']);
    end
    G = tf(G);
    if any(G.IODelay(:) ~= 0) || any(G.InputDelay(:) ~= 0) ...
            || any(G.OutputDelay(:) ~= 0)
        G = pade(G, 2);   % rlocus exige modelo racional
    end

    %% 1. Especificacoes -> regiao de projeto
    % Mp = exp(-zeta*pi/sqrt(1-zeta^2))  =>  zeta = |ln Mp|/sqrt(pi^2+ln^2 Mp)
    % ts (criterio de 2%) = 4/(zeta*wn)  =>  sigma = zeta*wn = 4/ts
    Mp_max = 0.10;   % sobressinal maximo
    ts_max = 2.0;    % tempo de acomodacao maximo (s)

    zeta  = abs(log(Mp_max)) / sqrt(pi^2 + log(Mp_max)^2);
    sigma = 4 / ts_max;
    wn    = sigma / zeta;                  % frequencia natural minima
    beta  = acos(zeta);                    % abertura do cone (do eixo real negativo)
    s_d   = -sigma + 1j*sigma*tan(beta);   % polo dominante no vertice da regiao

    %% 2. Diagnostico da planta recebida
    p = pole(G);
    z = zero(G);
    n_int = sum(abs(p) < 1e-8);            % polos na origem (integradores)

    fprintf('\n========== ETAPA 3 - ANALISE DA PLANTA E REGIAO DE PROJETO ==========\n');
    fprintf('\n-- Planta de malha aberta --\n');
    fprintf('Ordem: %d | Integradores (polos na origem): %d | Tipo: %d\n', ...
        order(G), n_int, n_int);
    fprintf('Polos:\n');
    for k = 1:numel(p)
        fprintf('  p%d = %10.4f %+10.4fj\n', k, real(p(k)), imag(p(k)));
    end
    if isempty(z)
        fprintf('Zeros: nenhum\n');
    else
        fprintf('Zeros:\n');
        for k = 1:numel(z)
            if real(z(k)) > 0
                marca = '   <- fase nao-minima (Pade)';
            else
                marca = '';
            end
            fprintf('  z%d = %10.4f %+10.4fj%s\n', ...
                k, real(z(k)), imag(z(k)), marca);
        end
    end

    if n_int < 2
        warning('etapa3_planta:SemDuploIntegrador', ...
            'A planta tem %d integrador(es); a analise supoe duplo integrador.', ...
            n_int);
    end
    if order(G) == n_int
        warning('etapa3_planta:PlantaIdeal', ...
            ['A planta e um duplo integrador puro: nao contem o polo do motor ' ...
             'nem o atraso do sensor. A analise do limite de ganho fica sem ' ...
             'efeito. Considere usar Gz_apx como planta de projeto.']);
    end

    %% 3. Por que so ganho proporcional nao atende
    % Varredura de K: onde ficam os polos de malha fechada para cada ganho.
    % A classificacao usa o amortecimento (adimensional), e nao a parte real:
    % a parte real escala com K e com a frequencia dos polos do Pade (~600
    % rad/s), o que tornaria qualquer tolerancia absoluta arbitraria.
    Kv     = logspace(-4, 6, 600);
    maxre  = zeros(size(Kv));
    minzet = zeros(size(Kv));
    for k = 1:numel(Kv)
        cl        = pole(feedback(Kv(k)*G, 1));
        maxre(k)  = max(real(cl));
        minzet(k) = min(-real(cl) ./ abs(cl));   % menor amortecimento
    end
    tol_zet = 1e-8;                 % so o zero numerico conta como marginal
    idx_est = minzet > tol_zet;     % K com malha fechada estavel

    fprintf('\n-- Controle proporcional puro (C = K) --\n');
    if any(idx_est)
        Kmin_est = Kv(find(idx_est, 1, 'first'));
        Kmax_est = Kv(find(idx_est, 1, 'last'));
        fprintf('Existe faixa estavel: K entre %.4g e %.4g.\n', Kmin_est, Kmax_est);
        fprintf('Verificar se algum K dessa faixa cai na regiao de projeto.\n');
    elseif all(abs(minzet) <= tol_zet)
        fprintf('Nenhum K estabiliza: a malha fechada e MARGINALMENTE estavel.\n');
        fprintf('Os polos ficam sobre o eixo imaginario (zeta = 0) para todo K > 0.\n');
        fprintf('Oscilacao sustentada => Mp ~ 100%%, muito acima dos 10%% exigidos.\n');
    else
        fprintf('Nenhum K > 0 estabiliza a malha fechada: ela e INSTAVEL.\n');
        fprintf('Amortecimento do par dominante (negativo em toda a faixa):\n');
        for Ka = [0.01 1 100]
            ia = find(Kv >= Ka, 1, 'first');
            fprintf('  K = %-8.4g  zeta = %+8.4f   max Re(polo) = %+.4g\n', ...
                Kv(ia), minzet(ia), maxre(ia));
        end
        fprintf('Os ramos que partem dos polos na origem entram no semiplano\n');
        fprintf('direito, empurrados pelo polo do motor e pelos zeros do Pade.\n');
    end
    fprintf(['Motivo estrutural: o duplo integrador contribui -180 graus de fase\n' ...
             'em toda a faixa de frequencia. O ganho so desloca a magnitude, nao\n' ...
             'altera a fase, entao nao existe K que produza margem de fase\n' ...
             'positiva. E preciso acrescentar zeros (avanco de fase) - modulo 4.\n']);

    %% 4. Regiao de projeto
    fprintf('\n-- Regiao de projeto --\n');
    fprintf('Especificacoes: Mp <= %.0f%%, ts <= %.1f s (criterio de 2%%)\n', ...
        100*Mp_max, ts_max);
    fprintf('zeta  >= %.4f   (amortecimento minimo)\n', zeta);
    fprintf('sigma >= %.4f rad/s   (|Re(s)| minimo = 4/ts)\n', sigma);
    fprintf('wn    >= %.4f rad/s   (= sigma/zeta)\n', wn);
    fprintf('Abertura do cone: %.2f graus a partir do eixo real negativo\n', ...
        rad2deg(beta));
    fprintf('Polo dominante alvo (vertice): s_d = %.4f %+.4fj\n', ...
        real(s_d), imag(s_d));
    fprintf('Regiao: Re(s) <= -%.4f  E  |Im(s)| <= |Re(s)|*tan(%.2f graus)\n', ...
        sigma, rad2deg(beta));

    %% 5. Deficiencia angular em s_d (insumo para o modulo 4)
    % Condicao de angulo: para s_d pertencer ao LGR, e preciso que
    % ang(C(s_d)) + ang(G(s_d)) = -180 graus (modulo 360).
    Gsd     = evalfr(G, s_d);
    ang_G   = rad2deg(angle(Gsd));
    phi_nec = mod(-180 - ang_G + 180, 360) - 180;   % normaliza para (-180, 180]
    fprintf('\n-- Deficiencia angular em s_d (entrada para o modulo 4) --\n');
    fprintf('ang G(s_d) = %+.2f graus\n', ang_G);
    fprintf('|G(s_d)|   = %.4g\n', abs(Gsd));
    fprintf('Fase que o compensador precisa fornecer em s_d: %+.2f graus\n', phi_nec);
    if phi_nec > 0
        fprintf('Fase positiva => compensador por AVANCO de fase (zero antes do polo).\n');
    else
        fprintf('Fase negativa => atraso de fase basta para a condicao de angulo.\n');
    end

    %% 6. Limite de ganho imposto por tau_m e Td
    % A fase da malha aberta parte de -180 graus (duplo integrador) e so
    % decresce: -atan(w*tau_m) do motor e -w*Td do atraso.
    fprintf('\n-- Limite de ganho: defasagem do atuador e atraso do sensor --\n');
    w_est = logspace(-2, 4, 2000);
    [mag_G, ph_G] = bode(G, w_est);
    mag_G = squeeze(mag_G);
    ph_G  = squeeze(ph_G);
    i180  = find(ph_G <= -180, 1, 'first');
    if isempty(i180) || i180 == 1
        fprintf('A fase ja parte de -180 graus ou abaixo: nao existe frequencia\n');
        fprintf('com fase acima de -180. Logo nao ha margem de fase positiva para\n');
        fprintf('nenhum ganho, e o ganho utilizavel com controle proporcional e nulo.\n');
    else
        w180  = w_est(i180);
        Kcrit = 1/mag_G(i180);
        fprintf('Cruzamento de fase em w = %.4f rad/s => K critico = %.4g\n', ...
            w180, Kcrit);
    end
    fprintf(['Efeito de cada termo, em funcao de w (rad/s):\n' ...
             '  duplo integrador : -180 graus, constante\n' ...
             '  polo do motor    : -atan(w*tau_m), ate -90 graus\n' ...
             '  atraso do sensor : -w*Td (em rad), sem limite inferior\n' ...
             'Aumentar K empurra a frequencia de cruzamento de ganho para cima,\n' ...
             'justamente onde ha menos fase disponivel. Por isso tau_m e Td\n' ...
             'estabelecem um teto para o ganho da malha ja compensada.\n']);

    %% 7. Figura 1 - LGR da planta nao compensada
    % Duas vistas: a completa mostra os polos e zeros de Pade (~600 rad/s),
    % que forcam a escala; o zoom mostra a dinamica dominante, que de outro
    % modo ficaria comprimida num ponto sobre a origem.
    f1 = figure('Name', 'Etapa 3 - LGR da planta nao compensada');

    subplot(1, 2, 1);
    rlocus(G);
    grid on;
    title({'Etapa 3 - LGR da planta nao compensada', ...
           'vista completa (inclui o Pade)'});
    xlabel('Eixo real (1/s)');
    ylabel('Eixo imaginario (1/s)');
    legend('LGR de G(s)', 'Location', 'best');

    subplot(1, 2, 2);
    rlocus(G);
    grid on;
    p_dom = p(abs(p) < 100);                       % ignora o par de Pade
    r_dom = max([abs(p_dom(:)); sigma]);
    xlim([-1.6*r_dom, 0.4*r_dom]);
    ylim([-1.2*r_dom, 1.2*r_dom]);
    title({'Etapa 3 - LGR da planta nao compensada', ...
           'zoom na dinamica dominante'});
    xlabel('Eixo real (1/s)');
    ylabel('Eixo imaginario (1/s)');
    legend('LGR de G(s)', 'Location', 'best');

    %% 8. Figura 2 - LGR com a regiao de projeto
    f2 = figure('Name', 'Etapa 3 - Regiao de projeto');
    rlocus(G);
    grid on; hold on;

    % Limites de visualizacao centrados na regiao de interesse
    lim = max(4*sigma, 2*abs(real(s_d)) + 2);
    xlim([-2.5*lim, 0.5*lim]);
    ylim([-1.5*lim, 1.5*lim]);
    xl = xlim;

    % Regiao de projeto: Re(s) <= -sigma  E  dentro do cone de amortecimento
    tb = tan(beta);
    xv = [-sigma,    xl(1),      xl(1),     -sigma];
    yv = [ sigma*tb, -xl(1)*tb,  xl(1)*tb,  -sigma*tb];
    patch(xv, yv, [0.2 0.6 0.3], 'FaceAlpha', 0.12, 'EdgeColor', 'none', ...
        'DisplayName', 'Regiao de projeto');

    sgrid(zeta, wn);                       % raios de zeta e circulo de wn
    xline(-sigma, '--', 'LineWidth', 1.2, 'DisplayName', ...
        sprintf('Re(s) = -%.2f (ts = %.0f s)', sigma, ts_max));
    cor_sd = [0.85 0.33 0.10];
    plot(real(s_d), imag(s_d), 'p', 'MarkerSize', 12, 'LineWidth', 1.5, ...
        'Color', cor_sd, 'MarkerFaceColor', cor_sd, 'DisplayName', 's_d alvo');
    plot(real(s_d), -imag(s_d), 'p', 'MarkerSize', 12, 'LineWidth', 1.5, ...
        'Color', cor_sd, 'MarkerFaceColor', cor_sd, 'HandleVisibility', 'off');
    hold off;
    title(sprintf('Etapa 3 - Regiao de projeto: zeta >= %.3f, Re(s) <= -%.2f', ...
        zeta, sigma));
    xlabel('Eixo real (1/s)');
    ylabel('Eixo imaginario (1/s)');
    legend('Location', 'best');

    %% 9. Figura 3 - Por que o ganho e limitado
    f3 = figure('Name', 'Etapa 3 - Limite de ganho');

    subplot(2, 1, 1);
    semilogx(w_est, ph_G, 'LineWidth', 1.5); hold on;
    yline(-180, '--', 'LineWidth', 1.2);
    hold off; grid on;
    title('Etapa 3 - Fase da malha aberta: nunca acima de -180 graus');
    xlabel('Frequencia (rad/s)');
    ylabel('Fase (graus)');
    legend('Fase de G(jw)', '-180 graus', 'Location', 'best');

    subplot(2, 1, 2);
    semilogx(Kv, minzet, 'LineWidth', 1.5); hold on;
    yline(0, '--', 'LineWidth', 1.2);
    yline(zeta, ':', 'LineWidth', 1.5);
    hold off; grid on;
    ylim([min(-0.1, 1.2*min(minzet)), max(0.8, 1.2*zeta)]);
    title('Amortecimento obtido com C = K, contra o exigido');
    xlabel('Ganho proporcional K');
    ylabel('menor zeta de malha fechada');
    legend('zeta de feedback(K G, 1)', 'limite de estabilidade (zeta = 0)', ...
        sprintf('exigido (zeta = %.3f)', zeta), 'Location', 'southwest');

    fprintf('\nFiguras geradas: %d, %d, %d\n', f1.Number, f2.Number, f3.Number);
    fprintf('========== FIM DA ETAPA 3 ==========\n\n');
end
