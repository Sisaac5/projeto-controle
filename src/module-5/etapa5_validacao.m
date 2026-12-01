function [metricas, Kmax] = etapa5_validacao(Gapx, Glin, C, F, Kz, Td, pasta)
% Ensaio vertical em hover, com quatro rotores simetricos e ar parado.
    topo = 'parrotMinidroneCompetition';
    planta = 'nonlinearAirframe';
    load_system(topo);
    load_system(planta);
    [~, mdl] = fileparts(tempname);
    mdl = matlab.lang.makeValidName(mdl);
    new_system(mdl);
    fechar = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>
    set_param(mdl, 'SolverType','Fixed-step','Solver','ode3', ...
        'FixedStep',num2str(Td,17),'ReturnWorkspaceOutputs','on');
    bloco = @(lib,nome,varargin) add_block(lib,[mdl '/' nome],varargin{:});
    ligar = @(de,para) add_line(mdl,de,para,'autorouting','on');

    % Reutiliza o ambiente do projeto e referencia o mesmo airframe da etapa 2.
    ambiente = find_system(topo,'SearchDepth',1,'RegExp','on','Name','(?i)environment');
    assert(isscalar(ambiente),'Esperado um bloco Environment na raiz de %s.',topo);
    bloco(ambiente{1},'Ambiente');
    bloco('simulink/Ports & Subsystems/Model','Mambo','ModelName',planta);
    motores = porta(planta,'Inport','motor|actuator');
    meio = porta(planta,'Inport','environment');
    estados = porta(planta,'Outport','states');
    saida = ['Mambo/' get_param(estados,'Port')];
    ligar('Ambiente/1',['Mambo/' get_param(meio,'Port')]);
    portas = get_param([mdl '/Ambiente'],'PortHandles');
    if ~isempty(portas.Inport)
        ligar(saida,'Ambiente/1');
    end
    bloco('simulink/Signal Routing/Bus Selector','Posicao','OutputSignals','X_ned');
    ligar(saida,'Posicao/1');
    bloco('simulink/Signal Routing/Demux','NED','Outputs','3');
    ligar('Posicao/1','NED/1');
    bloco('simulink/Signal Attributes/Data Type Conversion','Metros','OutDataTypeStr','double');
    ligar('NED/3','Metros/1');
    bloco('simulink/Math Operations/Gain','Altitude','Gain','-1');
    ligar('Metros/1','Altitude/1');
    bloco('simulink/Math Operations/Bias','Incremento','Bias','0');
    ligar('Altitude/1','Incremento/1');
    bloco('simulink/Discrete/Unit Delay','Medida','SampleTime',num2str(Td,17), ...
        'InitialCondition','0');
    ligar('Incremento/1','Medida/1');

    inicio = 0.5;
    duracao = 8;
    bloco('simulink/Sources/Step','Referencia','Time',num2str(inicio),'After','1');
    transferencia(mdl,'Prefiltro',F);
    transferencia(mdl,'Compensador',C);
    ligar('Referencia/1','Prefiltro/1');
    bloco('simulink/Math Operations/Sum','Erro','Inputs','+-');
    ligar('Prefiltro/1','Erro/1');
    ligar('Medida/1','Erro/2');
    ligar('Erro/1','Compensador/1');
    bloco('simulink/Math Operations/Bias','Empuxo','Bias',num2str(9.81/Kz,17));
    ligar('Compensador/1','Empuxo/1');
    motor = evalin('base','Vehicle.Motor');
    bloco('simulink/Math Operations/Gain','Comando','Gain', ...
        num2str(double(motor.thrustToMotorCommand)/4,17));
    ligar('Empuxo/1','Comando/1');
    bloco('simulink/Discontinuities/Saturation','Limites','LowerLimit', ...
        num2str(motor.minLimit),'UpperLimit',num2str(motor.maxLimit));
    ligar('Comando/1','Limites/1');
    % A porta de motores do airframe espera um vetor LINHA [1x4]. Um ganho
    % coluna com Matrix(K*u) produz [4x1] e o modelo nao compila; com ganho
    % linha, Matrix(K*u) tambem falha porque a entrada e escalar. O
    % element-wise difunde o escalar sobre a linha e devolve [1x4].
    bloco('simulink/Math Operations/Gain','Sentidos','Gain','[1 -1 1 -1]', ...
        'Multiplication','Element-wise(K.*u)');
    ligar('Limites/1','Sentidos/1');
    tipo = get_param(motores,'OutDataTypeStr');
    if startsWith(tipo,'Inherit')
        tipo = 'single'; % tipo do comando de voo do Mambo
    end
    bloco('simulink/Signal Attributes/Data Type Conversion','Atuadores','OutDataTypeStr',tipo);
    ligar('Sentidos/1','Atuadores/1');
    ligar('Atuadores/1',['Mambo/' get_param(motores,'Port')]);

    registrar(mdl,'Altitude','altura');
    registrar(mdl,'Medida','medida');
    registrar(mdl,'Comando','pedido');
    % Le a altitude inicial no proprio modelo antes de fechar a malha incremental.
    inicial = sim(mdl,'StopTime','0');
    set_param([mdl '/Incremento'],'Bias',num2str(-inicial.altura.Data(1),17));
    simulado = sim(mdl,'StopTime',num2str(inicio+duracao));
    antes = simulado.altura.Time <= inicio;
    desvioHover = max(abs(simulado.altura.Data(antes)-inicial.altura.Data(1)));
    assert(isfinite(desvioHover) && desvioHover < 1e-3, ...
        'Desvio de %.4g m antes do degrau. Confira hover, ambiente e comandos.',desvioHover);
    t = (0:Td:duracao)';
    amostrar = @(s) interp1(s.Time,double(s.Data(:)),inicio+t,'linear');
    y = amostrar(simulado.medida);
    h = amostrar(simulado.altura) - inicial.altura.Data(1);
    u = amostrar(simulado.pedido);
    assert(all(isfinite([y;h;u])),'Ensaio incompleto ou com amostras invalidas.');
    atraso = pade(tf(1,1,'InputDelay',Td),2);
    respostas = [step(F*feedback(C*Gapx,1),t), ...
        step(F*feedback(C*Glin*atraso,1),t), y];
    modelos = ["Aproximado"; "Linearizado com atraso"; "Nao linear"];
    mp = zeros(3,1); ts = NaN(3,1); erro = zeros(3,1);
    for k = 1:3
        v = respostas(:,k);
        mp(k) = 100*max(0,max(v)-1);
        fora = find(abs(v-1)>0.02,1,'last');
        if isempty(fora)
            ts(k) = 0;
        elseif fora < numel(t)
            ts(k) = t(fora+1);
        end
        erro(k) = max(abs(1-v(t>=duracao-1)));
    end
    atende = mp<=10 & ts<=2 & erro<1e-3;
    metricas = table(modelos,mp,ts,erro,atende,'VariableNames', ...
        {'Modelo','Mp_pct','ts_2pct_s','ErroMaxUltimoSegundo_m','Atende'});
    saturado = u<motor.minLimit | u>motor.maxLimit;
    fprintf('Comando por rotor antes dos limites: %.2f a %.2f. Saturacao em %.2f%% das amostras.\n', ...
        min(u),max(u),100*mean(saturado));

    %% Polos de malha fechada e ganho maximo antes da instabilidade
    % Itens exigidos pelo enunciado: "os polos de malha fechada" e "o ganho
    % maximo antes da instabilidade".
    L = C*Gapx;
    p_mf = pole(feedback(L,1));
    fprintf('\nPolos de malha fechada de feedback(C*G, 1):\n');
    for k = 1:numel(p_mf)
        fprintf('  p%d = %12.4f %+12.4fj\n', k, real(p_mf(k)), imag(p_mf(k)));
    end

    % Varredura de um multiplicador sobre o ganho ja projetado. A faixa
    % comeca bem abaixo de 1 para verificar se existe limite inferior, ou
    % seja, se a malha e condicionalmente estavel.
    mult = logspace(-8, 3, 6000);
    est  = false(size(mult));
    for i = 1:numel(mult)
        est(i) = all(real(pole(feedback(mult(i)*L,1))) < 0);
    end
    Kmax   = mult(find(est,1,'last'));
    faixas = nnz(diff([false est false]) == 1);
    K0     = C.Numerator{1}(1);          % ganho embutido no compensador
    fprintf('\nGanho maximo antes da instabilidade:\n');
    fprintf('  multiplicador  : %.4g x o projetado  (%.1f dB de margem)\n', ...
        Kmax, 20*log10(Kmax));
    fprintf('  ganho de C     : projetado %.4f, maximo %.4f\n', K0, K0*Kmax);
    fprintf('  faixas estaveis: %d regiao(oes) continua(s), de %.1e ate %.4g\n', ...
        faixas, mult(find(est,1,'first')), Kmax);
    if faixas == 1 && est(1)
        fprintf(['  a malha e estavel desde o menor ganho varrido: nao ha\n' ...
                 '  limite inferior, logo nao e condicionalmente estavel.\n']);
    end
    fig = figure('Name','Etapa 5 - Validacao nao linear');
    plot(t,respostas,'LineWidth',1.5); grid on; hold on;
    yline(1,'k--'); xlabel('Tempo desde o degrau (s)'); ylabel('Incremento de altitude medida (m)');
    legend([modelos;"Referencia"],'Location','best');
    if ~isfolder(pasta), mkdir(pasta); end
    exportgraphics(fig,fullfile(pasta,'etapa5_altitude.png'));
    writetable(metricas,fullfile(pasta,'etapa5_metricas.csv'));
    writetable(table(t,respostas(:,1),respostas(:,2),y,h,u,saturado,'VariableNames', ...
        {'Tempo_s','Aproximado_m','Linearizado_m','MedidaNL_m','AltitudeNL_m', ...
        'ComandoPedidoPorRotor','Saturado'}),fullfile(pasta,'etapa5_series.csv'));
end

function p = porta(mdl,tipo,padrao)
    lista = find_system(mdl,'SearchDepth',1,'BlockType',tipo);
    nomes = get_param(lista,'Name');
    idx = ~cellfun('isempty',regexpi(nomes,padrao));
    assert(nnz(idx)==1,'Porta %s (%s) ambigua ou ausente em %s.',tipo,padrao,mdl);
    p = lista{idx};
end

function transferencia(mdl,nome,H)
    [n,d] = tfdata(H,'v');
    add_block('simulink/Continuous/Transfer Fcn',[mdl '/' nome], ...
        'Numerator',mat2str(n,17),'Denominator',mat2str(d,17));
end

function registrar(mdl,origem,nome)
    add_block('simulink/Sinks/To Workspace',[mdl '/Log_' nome], ...
        'VariableName',nome,'SaveFormat','Timeseries','MaxDataPoints','inf');
    add_line(mdl,[origem '/1'],['Log_' nome '/1']);
end
