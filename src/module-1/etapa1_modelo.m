function [Gz_apx, Kz, tau_m, Td] = etapa1_modelo()
% ETAPA1_MODELO - Modelo aproximado da altitude do Parrot Minidrone.
% Pessoa 1 - Sistemas e Controle de Automacao.
% Versao 0.5 - Atraso de aquisicao identificado em simulacao.
% Entrada da planta: variacao do empuxo total comandado (N).
% Saida: variacao da altitude medida (m), positiva para cima.
% Modelo considerado: Mambo (identificado no diagrama do projeto).
% Saida medida pelo sonar; nao inclui a dinamica do estimador de altitude.
% Requer Control System Toolbox.

    %% 1. Parametros fisicos
    % Fonte: tasks/vehicleVars.m, caso 'Mambo'.
    m = 0.063;  % Massa (kg)
    g = 9.81;   % Gravidade adotada (m/s^2)

    %% 2. Condicao de equilibrio (voo pairado)
    % F - m*g = m*z''; no equilibrio, F = m*g.
    F_hover = m*g;
    F_motor_hover = F_hover/4;

    %% 3. Ganho da planta
    % Para pequenas perturbacoes: m*Delta_z'' = Delta_F.
    % Laplace com condicoes iniciais nulas: G_fuselagem = 1/(m*s^2).
    Kz = 1/m;

    %% 4. Constante de tempo do motor
    % Modelo Simulink: nonlinearAirframe/Nonlinear/AC model/
    % Motor Forces and Torques.
    % MotorsToW: ganhos, saturacao e raiz quadrada com sinal.
    % Rotor Dynamics: calculo de forcas e momentos por rotor.
    % Nao foi identificado estado proprio da velocidade do motor.
    % Testes preliminares: salto de velocidade em MotorsToW e salto
    % de forca individual antes do somatorio (aprox. -0.0675 a -0.0743 N),
    % sem transitorio gradual visivel. O teste de empuxo total e pendente.
    tau_m_simulink = 0; % s - idealizacao estrutural, nao medicao fisica

    % Modelo aproximado com dinamica fisica adicional:
    % Eschmann, J.; Albani, D.; Loianno, G. (2024).
    % Data-Driven System Identification of Quadrotors Subject to Motor Delays.
    % arXiv:2404.07837v2, secao IV-A (Crazyflie 2.1).
    % https://arxiv.org/html/2404.07837v2
    % Tm = 0.072 s, estimado por identificacao com dados de voo.
    % Adotado como referencia para o Parrot Mambo, nao medido nele.
    % Perto do voo pairado, a linearizacao do empuxo em funcao da
    % velocidade permite usar a mesma constante de tempo local.
    tau_m = 0.072; % s - estimativa bibliografica de outro minidrone

    %% 5. Atraso de aquisicao do sensor
    % Fonte: parrotMinidroneCompetition/Sensors Model/Sensors (Dynamics).
    % Analise estrutural:
    % - Solver ode3, passo fixo Ts = 0.005 s.
    % - Memory1: tempo compilado [0.005 0], atraso de uma amostra.
    % - IMU_Pressure: tempos compilados [0.005 0] e [Inf 0] (constantes).
    % - Sonar: selecao de Z_NED, ganho -1, saturacao e conversao de tipo.
    % - HAL: empacotamento do sinal altitude, sem atraso proprio visivel.
    % - Rate Transition2: tempo compilado [0.005 0], sem atraso adicional
    %   observado no teste do sonar.
    % Experimento de 27/11/2026 (copia de teste):
    % - Step discreto com Ts = 0.005 s, antes de Memory1 via Bus Assignment.
    % - X_ned: [0;0;-0.5] -> [0;0;-0.6] m em t = 0.100 s.
    % - Scope 1: degrau em 0.100 s (altitude h = -Z_NED).
    % - Scope 2: HAL_ultrasound_SI.altitude, apos Rate Transition2,
    %   degrau de 0.5 para 0.6 m em aproximadamente 0.105 s.
    % - StopTime = 0.2 s. Visualizacoes desativadas, camera substituida
    %   por constantes e Unit Delay temporario no caminho dos atuadores
    %   para eliminar o loop algebrico. Nenhum novo atraso no caminho
    %   entre o Step e o sonar.
    % - Evidencia: leitura visual dos Scopes, resolucao de uma amostra;
    %   nao houve confirmacao numerica por exportacao dos sinais.
    % O atraso identificado representa a aquisicao simulada, nao o
    % sensor fisico do Mambo nem a defasagem dos filtros do estimador.
    t_degrau = 0.100;  % s
    t_sonar = 0.105;   % s - leitura aproximada do Scope 2
    Td = 0.005;       % s - t_sonar - t_degrau (uma amostra)
    warning('etapa1_modelo:HipotesesModelo', ...
        ['tau_m = 0.072 s e referencia do Crazyflie 2.1; ' ...
         'Td = 0.005 s foi identificado em simulacao, sem o estimador. ' ...
         'Nenhum dos dois foi medido fisicamente no Mambo.']);

    %% 6. Modelos individuais
    s = tf('s');
    G_fuselagem = Kz/s^2;
    G_motor = 1/(tau_m*s + 1);
    G_sensor = tf(1, 1, 'IODelay', Td);

    %% 7. Aproximacao de Pade
    % Ordem 2, conforme a planta aproximada definida pelo grupo.
    ordem_pade = 2;
    G_sensor_pade = pade(G_sensor, ordem_pade);

    %% 8. Modelo aproximado completo
    Gz_apx = G_fuselagem * G_motor * G_sensor_pade;
    % Modelo de referencia sem dinamica propria do motor, mesmo Td.
    G_motor_simulink = 1/(tau_m_simulink*s + 1);
    Gz_motor_ideal = G_fuselagem * G_motor_simulink * G_sensor_pade;

    %% 9. Resultados quantitativos
    fprintf('\n========== ETAPA 1 - MODELO APROXIMADO ==========\n');
    fprintf('Modelo considerado: Parrot Mambo\n');
    fprintf('Massa: %.4f kg\n', m);
    fprintf('Empuxo total no equilibrio: %.4f N\n', F_hover);
    fprintf('Empuxo por motor: %.4f N\n', F_motor_hover);
    fprintf('Kz: %.4f kg^-1\n', Kz);
    fprintf('tau_m (referencia Crazyflie 2.1): %.4f s\n', tau_m);
    fprintf('tau_m (idealizacao Simulink): %.4f s\n', tau_m_simulink);
    fprintf('Polo do motor no modelo aproximado: %.4f 1/s\n', -1/tau_m);
    fprintf('Degrau de entrada (Scope 1): %.3f s\n', t_degrau);
    fprintf('Resposta do sonar (Scope 2, aprox.): %.3f s\n', t_sonar);
    fprintf('Td (aquisicao simulada): %.4f s (%.1f ms)\n', Td, 1000*Td);
    fprintf('Ordem de Pade: %d\n', ordem_pade);
    disp('Modelo ideal da fuselagem:');
    disp(G_fuselagem);
    disp('Modelo aproximado completo (Pade de ordem 2):');
    disp(Gz_apx);

    %% 10. Resultados graficos
    % Degrau unitario de empuxo comandado, em malha aberta.
    % A resposta e teorica: nao contempla saturacao nem limites de voo.
    t = (0:0.001:2)';
    y_ideal = step(G_fuselagem, t);
    y_apx = step(Gz_apx, t);
    y_motor_ideal = step(Gz_motor_ideal, t);

    figure('Name', 'Etapa 1 - Modelo aproximado');
    plot(t, y_ideal, '--', 'LineWidth', 1.5);
    hold on;
    plot(t, y_motor_ideal, ':', 'LineWidth', 1.5);
    plot(t, y_apx, 'LineWidth', 1.5);
    hold off;
    grid on;
    title('Etapa 1 - Resposta ao degrau (modelo aproximado)');
    xlabel('Tempo (s)');
    ylabel('Variacao de altitude (m)');
    legend('Fuselagem ideal', 'Motor ideal e Pade', ...
        'Motor 72 ms e Pade', ...
        'Location', 'best');
end
