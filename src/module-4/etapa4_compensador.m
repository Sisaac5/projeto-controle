function [C, F] = etapa4_compensador(G, zeta, sigma, modo)
% ETAPA4_COMPENSADOR - Projeto do compensador de avanco de fase por LGR.
% Pessoa 4.
% Entradas: G (planta de projeto), zeta e sigma (etapa 3) e, opcional,
%           modo: 'vertice' (padrao) ou 'robusto'.
% Saidas:   C (compensador no ramo direto) e F (prefiltro da referencia).
%
% Estrutura: r -> F -> (+) -> C -> G -> y, com realimentacao unitaria.
% O avanco C0 = (s+zc)/(s+pc) leva o LGR ao polo dominante alvo.
% O prefiltro F = zc/(s+zc) cancela o zero do avanco na funcao de
% transferencia da referencia. Sem ele, o zero em -zc, proximo dos polos
% dominantes, eleva o sobressinal muito acima do previsto pelos polos.
%
% Modos:
%  'vertice': polo dominante exatamente no vertice da regiao de projeto
%             (zeta e sigma minimos). Cumpre as especificacoes, mas sem
%             margem: depende do tau_m adotado na etapa 1.
%  'robusto': zero em -sigma, polo do avanco longe (-35*sigma) e ganho
%             escolhido sobre o LGR para zeta ~ 0.70, dentro da regiao
%             e com margem. Menos sensivel a tau_m, Td e massa.
%             Custo: maior esforco de controle (checar saturacao na
%             etapa 5).
% Requer Control System Toolbox.

    if nargin < 4, modo = 'vertice'; end
    s  = tf('s');
    wn = sigma/zeta;
    sd = -sigma + 1j*sigma*tan(acos(zeta));   % vertice da regiao de projeto
    fprintf('\n========== ETAPA 4 - COMPENSADOR (modo: %s) ==========\n', modo);

    switch modo
        case 'vertice'
            G_sd = evalfr(G, sd);
            % Condicao de angulo do LGR: ang(C(sd)) + ang(G(sd)) = -180 graus.
            fase_C = mod(-pi - angle(G_sd) + pi, 2*pi) - pi;   % em (-pi, pi]
            fprintf('Polo dominante alvo: s_d = %.4f %+.4fj\n', real(sd), imag(sd));
            fprintf('ang G(s_d) = %+.2f graus | |G(s_d)| = %.4f\n', ...
                rad2deg(angle(G_sd)), abs(G_sd));
            fprintf('Fase exigida do compensador: %+.2f graus\n', rad2deg(fase_C));
            % Zero em -sigma: na vertical de s_d, fornece cerca de 90 graus.
            % A fase exigida e alta, entao o polo fica longe.
            zc  = sigma;
            phz = angle(sd + zc);
            pc  = sigma + imag(sd)/tan(phz - fase_C);
            if ~(isfinite(pc) && pc > zc)
                error('etapa4_compensador:Avanco', ...
                    'Nao foi possivel posicionar o polo do avanco (pc = %g).', pc);
            end
            C0 = (s + zc)/(s + pc);
            K  = 1/(abs(G_sd)*abs(evalfr(C0, sd)));   % |C*G| = 1 em s_d

        case 'robusto'
            zc = sigma;
            pc = 35*sigma;
            C0 = (s + zc)/(s + pc);
            zeta_alvo = max(0.70, zeta + 0.10);
            [K, pdom] = ganho_por_amortecimento(C0*G, zeta_alvo);
            fprintf('Amortecimento alvo: zeta = %.2f (minimo da regiao: %.4f)\n', ...
                zeta_alvo, zeta);
            fprintf('Polo dominante obtido: %.4f %+.4fj (zeta = %.3f)\n', ...
                real(pdom), imag(pdom), -real(pdom)/abs(pdom));
            if -real(pdom) < sigma
                warning('etapa4_compensador:Sigma', ...
                    'Polo dominante com |Re| < sigma: ts pode nao atender.');
            end

        otherwise
            error('etapa4_compensador:Modo', ...
                'Modo desconhecido: use ''vertice'' ou ''robusto''.');
    end

    C = K*C0;
    F = tf(zc, [1 zc]);                         % prefiltro

    fprintf('Zero do avanco:  z = -%.4f\n', zc);
    fprintf('Polo do avanco:  p = -%.4f\n', pc);
    fprintf('Ganho K = %.4f\n', K);
    disp('C(s) ='); disp(C);
    disp('Prefiltro F(s) ='); disp(F);

    %% Verificacao em malha fechada
    T   = feedback(C*G, 1);      % referencia -> saida, sem prefiltro
    Tpf = F*T;                   % com prefiltro
    p   = pole(T);
    fprintf('Polos de malha fechada:\n');
    for k = 1:numel(p)
        fprintf('  p%d = %.4f %+.4fj\n', k, real(p(k)), imag(p(k)));
    end
    info_sem = stepinfo(T);
    info_com = stepinfo(Tpf);
    ess_com  = abs(1 - dcgain(Tpf));

    fprintf('\n%-18s %10s %10s %12s\n', 'Especificacao', 'Medido', 'Limite', 'Atende');
    fprintf('%-18s %9.2f%% %9.1f%% %12s\n', 'Mp (com prefiltro)', ...
        info_com.Overshoot, 10, atende(info_com.Overshoot <= 10));
    fprintf('%-18s %9.3fs %9.1fs %12s\n', 'ts 2% (c/ prefilt)', ...
        info_com.SettlingTime, 2, atende(info_com.SettlingTime <= 2));
    fprintf('%-18s %10.2e %10s %12s\n', 'ess (c/ prefiltro)', ...
        ess_com, '~0', atende(ess_com < 1e-3));
    fprintf('Sem prefiltro: Mp = %.2f%%, ts = %.3f s\n', ...
        info_sem.Overshoot, info_sem.SettlingTime);

    %% Figuras
    figure('Name', 'Etapa 4 - LGR compensado');
    rlocus(C*G); hold on;
    sgrid(zeta, wn);
    h = plot(real(p), imag(p), 'ms', 'MarkerSize', 8, 'LineWidth', 1.5);
    hold off;
    xlim([-60 5]); ylim([-30 30]);
    title('Etapa 4 - LGR de C*G com regiao de projeto');
    xlabel('Eixo real (s^{-1})'); ylabel('Eixo imaginario (s^{-1})');
    legend(h, 'Polos de malha fechada (K projetado)', 'Location', 'best');

    figure('Name', 'Etapa 4 - Degrau');
    step(T, Tpf, 3);
    grid on;
    title('Etapa 4 - Resposta ao degrau unitario');
    xlabel('Tempo'); ylabel('Altitude (m)');
    legend('Sem prefiltro', 'Com prefiltro', 'Location', 'best');
end

function [K, pdom] = ganho_por_amortecimento(L0, zeta_alvo)
% Percorre o ganho sobre o LGR de L0 e devolve o maior K em que o par
% complexo dominante ainda tem amortecimento >= zeta_alvo (malha estavel).
    Ks = logspace(0, log10(200), 2000);
    K = NaN; pdom = NaN; visto = false;
    for kk = Ks
        p = pole(feedback(kk*L0, 1));
        if any(real(p) >= 0), break; end
        c = p(imag(p) > 1e-6 & abs(p) < 100);
        if isempty(c), continue; end
        [~, ix] = min(abs(c));
        zk = -real(c(ix))/abs(c(ix));
        if zk >= zeta_alvo
            K = kk; pdom = c(ix); visto = true;
        elseif visto
            break;
        end
    end
    if isnan(K)
        error('etapa4_compensador:Ganho', ...
            'Nenhum ganho entre 1 e 200 atinge zeta = %.2f.', zeta_alvo);
    end
end

function t = atende(cond)
    if cond, t = 'sim'; else, t = 'NAO'; end
end