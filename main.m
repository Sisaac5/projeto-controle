% MAIN - Controle de altitude do Parrot Mambo pelo lugar das raizes.
% Executa as cinco etapas do projeto em uma unica execucao.
%
% PLANTA DE PROJETO: Gz_apx (decisao do grupo).
%   Gz_lin, obtida na etapa 2, e um duplo integrador puro: a linearizacao
%   usa a forca como entrada e a posicao real como saida, logo nao contem
%   o polo do motor nem o atraso do sensor. Com ela, a analise de limite
%   de ganho da etapa 3 ficaria sem objeto, e o enunciado pede essa
%   analise. Gz_lin continua sendo calculada e entra na etapa 5 como uma
%   segunda previsao linear, com o atraso reintroduzido por Pade.
%
% ESTRUTURA DE CONTROLE: r -> F -> (+) -> C -> G -> y, realimentacao
%   unitaria. O prefiltro F fica fora da malha e cancela, na transferencia
%   da referencia, o zero que o avanco de fase introduz. Sem ele o
%   sobressinal fica em torno de 36%, como a etapa 4 reporta.
%
% Requer: Simulink, Control System Toolbox, Simulink Control Design e o
% Simulink Support Package for Parrot Minidrones.

clear; close all; clc;

raiz = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(raiz, 'src')));

abrir_projeto_parrot();

%% Etapa 1 - modelo aproximado
[Gz_apx, Kz, tau_m, Td] = etapa1_modelo();

%% Etapa 2 - linearizacao no voo pairado
Gz_lin = etapa2_linear(Gz_apx);

%% Planta de projeto
G = Gz_apx;

%% Etapa 3 - analise da planta e regiao de projeto
[zeta, sigma] = etapa3_planta(G);

%% Etapa 4 - compensador de avanco e prefiltro
[C, F] = etapa4_compensador(G, zeta, sigma, 'robusto');

%% Etapa 5 - validacao nao linear, Kmax e integracao
[metricas, Kmax] = etapa5_validacao(G, Gz_lin, C, F, Kz, Td, ...
    fullfile(raiz, 'results'));

fprintf('\n========== RESUMO DO PROJETO ==========\n');
fprintf('Planta de projeto: Gz_apx (Kz = %.4f, tau_m = %.4f s, Td = %.4f s)\n', ...
    Kz, tau_m, Td);
fprintf('Regiao de projeto: zeta >= %.4f, |Re(s)| >= %.4f rad/s\n', zeta, sigma);
fprintf('Ganho maximo antes da instabilidade: %.4g x o projetado\n', Kmax);
disp(metricas);

%% Verificacao interativa pelo lugar das raizes (rltool)
abrir_rltool(G, C, F);


%% ------------------------- funcoes locais -------------------------

function abrir_projeto_parrot()
% Garante o projeto Parrot aberto REAPROVEITANDO uma copia existente.
% parrotMinidroneCompetitionStart cria uma copia nova do projeto a cada
% chamada, acumulando pastas de centenas de MB. So chamamos esse comando
% quando nenhuma copia e encontrada.

    if isempty(which('load_system'))
        error('projeto:SimulinkAusente', ...
            'Simulink indisponivel nesta instalacao do MATLAB.');
    end
    if ~isempty(which('nonlinearAirframe.slx'))
        fprintf('Projeto Parrot ja carregado.\n');
        return;
    end

    prj = localizar_copia_parrot();
    if ~isempty(prj)
        fprintf('Reaproveitando a copia existente do projeto Parrot:\n  %s\n', prj);
        openProject(prj);
    else
        if isempty(which('parrotMinidroneCompetitionStart'))
            error('projeto:PacoteParrotAusente', ...
                ['Em Add-Ons, instale o Simulink Support Package for ' ...
                 'Parrot Minidrones.']);
        end
        fprintf(['Nenhuma copia do projeto encontrada. Criando a primeira ' ...
                 'com parrotMinidroneCompetitionStart.\n']);
        parrotMinidroneCompetitionStart;
    end

    if isempty(which('nonlinearAirframe.slx'))
        error('projeto:ModeloAusente', ...
            ['O projeto foi aberto mas nonlinearAirframe.slx nao esta no ' ...
             'path. Confira se a copia esta completa e inicializada.']);
    end
end


function prj = localizar_copia_parrot()
% Procura copias ja criadas do projeto nas raizes usuais do MATLAB.
% Devolve o .prj da copia mais recente, ou '' se nao houver nenhuma.

    prj = '';
    raizes = {};
    perfil = getenv('USERPROFILE');
    if isempty(perfil), perfil = getenv('HOME'); end
    if ~isempty(perfil)
        raizes{end+1} = fullfile(perfil, 'MATLAB', 'Projects', 'examples');
    end
    up = userpath;
    if ~isempty(up)
        raizes{end+1} = fullfile(up, 'Projects', 'examples');
        raizes{end+1} = fullfile(up, 'Examples');
    end
    raizes = unique(raizes, 'stable');

    for k = 1:numel(raizes)
        if ~isfolder(raizes{k}), continue; end
        d = dir(fullfile(raizes{k}, 'parrotMinidroneCompetition*', ...
            'MinidroneCompetition.prj'));
        if ~isempty(d)
            [~, recente] = max([d.datenum]);
            prj = fullfile(d(recente).folder, d(recente).name);
            return;
        end
    end
end


function abrir_rltool(G, C, F)
% Abre o Control System Designer (rltool) ja carregado com a planta, o
% compensador projetado e o prefiltro, na vista do lugar das raizes.
% O enunciado pede o projeto "com rltool ou com o Control System
% Designer": o compensador e obtido analiticamente pela condicao de
% angulo nas etapas 3 e 4, e aqui ele e carregado na ferramenta para a
% verificacao e o ajuste interativo sobre o LGR.
%
% Precisa de interface grafica. Em execucao headless (matlab -batch) a
% funcao apenas informa o comando equivalente.

    if ~usejava('desktop')
        fprintf(['\nControl System Designer nao aberto: sessao sem ' ...
                 'interface grafica.\nPara abrir manualmente:\n' ...
                 '    controlSystemDesigner(''rlocus'', G, C, 1, F)\n']);
        return;
    end
    try
        controlSystemDesigner('rlocus', G, C, 1, F);
        fprintf(['\nControl System Designer aberto com a planta, o ' ...
                 'compensador e o prefiltro.\n']);
    catch ME
        warning('projeto:RLTool', ...
            'Nao foi possivel abrir o Control System Designer: %s', ME.message);
    end
end
