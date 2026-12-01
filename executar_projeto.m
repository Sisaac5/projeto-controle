% Controle de altitude do Mambo. Execute com o projeto Parrot inicializado.
raiz = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(raiz, 'src')));
if isempty(which('load_system'))
    error('projeto:SimulinkAusente', ...
        'Simulink indisponivel. Instale o Simulink nesta instalacao do MATLAB.');
end
if isempty(which('nonlinearAirframe.slx'))
    if isempty(which('parrotMinidroneCompetitionStart'))
        error('projeto:PacoteParrotAusente', ...
            'Em Add-Ons, instale o Simulink Support Package for Parrot Minidrones.');
    end
    parrotMinidroneCompetitionStart;
    if isempty(which('nonlinearAirframe.slx'))
        error('projeto:ModeloAusente', ...
            'Confira se a copia aberta do projeto Parrot contem nonlinearAirframe.slx e esta inicializada.');
    end
end

[Gz_apx, Kz, tau_m, Td] = etapa1_modelo();
Gz_lin = etapa2_linear(Gz_apx);
[zeta, sigma] = etapa3_planta(Gz_apx);
[C, F] = etapa4_compensador(Gz_apx, zeta, sigma, 'robusto');
metricas = etapa5_validacao(Gz_apx, Gz_lin, C, F, Kz, Td, ...
    fullfile(raiz, 'results'));
disp(metricas);
